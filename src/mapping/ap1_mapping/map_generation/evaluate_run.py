#!/usr/bin/env python3
"""
evaluate_run.py · How accurate was LIO-SAM? Compare a run's trajectories with CARLA's ground truth.

  Run:        ros2 run ap1_mapping evaluate_run <run folder>/results
  Input:      a map_bag results/ folder with ground_truth_trajectory.tum (CARLA bags
              only). Since #162, map_bag writes LIO-SAM's .tum files as base_link
              poses, the same body as the ground truth, so no conversion.
  Output:     results/eval/: metrics.json, overlay.png (the paths on top of each
              other, placed both ways), error.png (error over time), plus a printed summary
  Called by:  map_bag, after every run with ground truth; you, to redo one
  Needs:      numpy and matplotlib (no ROS), so the tests run anywhere

The metrics are the LIO-SAM paper's (Shan et al. 2020, Section V), in xy:
- RMSE after aligning the paths: best fit (the one rotation + shift that minimises
  it) as the headline, and first pose (paths lined up at the start: raw drift).
  Best fit is also split into forward/back and sideways, seen from the car.
- End-to-end: the gap between the start and the end of a closed loop.
Why these, and the maths: src/mapping/adr/0001-lio-sam-evaluation.md.

A trajectory is an (N, 8) array of TUM rows: t, x, y, z, qx, qy, qz, qw.
"""
import csv
import json
import pathlib
import sys

import matplotlib
import numpy as np

matplotlib.use('Agg')   # draw to files; the containers have no display
import matplotlib.pyplot as plt  # noqa: E402

# Pair a LIO-SAM pose with a ground-truth pose only if their stamps are this close (s):
# half a CARLA tick (10 ms), so each pose gets the ground truth of its own tick.
MAX_DT = 0.005

# Real time: the lidar delivers a scan every 100 ms (10 Hz).
SCAN_BUDGET_MS = 100.0

# map_bag prints this when it moves the results to base_link (#162).
ANCHORED = '== Map origin -> base_link'

GREY, BLUE, ORANGE = '#adb5bd', '#2563eb', '#d9480f'


# ---------- the metrics ----------


def load_tum(path):
    """A TUM file -> (N, 8) array; (0, 8) if the file is empty."""
    if not path.read_text().strip():
        return np.empty((0, 8))
    return np.loadtxt(path, ndmin=2)


def yaw(q):
    """Heading (rad) of a quaternion [qx, qy, qz, qw]."""
    x, y, z, w = q
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def associate(est, gt, max_dt=MAX_DT):
    """Pair each est row with the gt row nearest in time; keep pairs at most max_dt apart.

    Returns (est rows, gt rows) of the pairs, in est's order.
    """
    gt_t = gt[:, 0]
    i = np.clip(np.searchsorted(gt_t, est[:, 0]), 1, len(gt_t) - 1)
    before, after = i - 1, i            # the gt stamps on either side
    nearest = np.where(est[:, 0] - gt_t[before] <= gt_t[after] - est[:, 0], before, after)
    keep = np.abs(gt_t[nearest] - est[:, 0]) <= max_dt
    if keep.sum() < 3:
        raise ValueError(f'only {keep.sum()} of {len(est)} poses have ground truth within '
                         f'max_dt={max_dt} s: wrong bag, or the two clocks differ?')
    return est[keep], gt[nearest[keep]]


def rotation(a):
    """2x2 matrix that turns a point by a (rad) around (0, 0)."""
    return np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])


def align_best_fit(est_xy, gt_xy):
    """(R 2x2, t) minimising sum |R e_i + t - g_i|^2: rotation + shift, no scale.

    Measured from each path's own centre, only the turn is left to find; the
    shift then puts est's centre on gt's.
    """
    ce, cg = est_xy.mean(0), gt_xy.mean(0)
    e, g = est_xy - ce, gt_xy - cg
    same = np.sum(e[:, 0] * g[:, 0] + e[:, 1] * g[:, 1])     # how much the paths point the same way
    turned = np.sum(e[:, 0] * g[:, 1] - e[:, 1] * g[:, 0])   # how much gt is turned left of est
    R = rotation(np.arctan2(turned, same))
    return R, cg - R @ ce


def align_first_pose(est, gt):
    """(R 2x2, t) that puts est's first pose exactly on gt's: same place, same heading."""
    R = rotation(yaw(gt[0, 4:8]) - yaw(est[0, 4:8]))
    return R, gt[0, 1:3] - R @ est[0, 1:3]


def apply(R, t, xy):
    """Rotate then shift xy points (N, 2)."""
    return xy @ R.T + t


def errors_xy(a_xy, g_xy):
    """Distance between each pair of points (N,)."""
    return np.linalg.norm(a_xy - g_xy, axis=1)


def rmse(err):
    return float(np.sqrt(np.mean(err ** 2)))


def split_by_heading(miss_xy, heading):
    """Each miss (N, 2) seen from the car: (forward, sideways), in m; ahead and left are positive."""
    cos, sin = np.cos(heading), np.sin(heading)
    x, y = miss_xy.T
    return x * cos + y * sin, y * cos - x * sin


def end_to_end(aligned_xy, gt_xy):
    """The loop's start-to-end gap, for an estimate already aligned to the ground truth.

    paper:            |end - start| of the estimate (the paper's metric: assumes the
                      car stopped exactly where it started)
    corrected:        how far the estimate's start->end differs from the real one
                      (our CARLA drives stop up to ~1 m from their start)
    ground_truth_gap: how far from its start the car really stopped
    """
    est_gap = aligned_xy[-1] - aligned_xy[0]
    gt_gap = gt_xy[-1] - gt_xy[0]
    return {'paper': float(np.linalg.norm(est_gap)),
            'corrected': float(np.linalg.norm(est_gap - gt_gap)),
            'ground_truth_gap': float(np.linalg.norm(gt_gap))}


# ---------- time per scan and CPU ----------

def read_csv(path):
    """Rows of a CSV as dicts; [] if it's missing (runs made before it was recorded)."""
    if not path.is_file():
        return []
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def runtime_stats(path):
    """runtime_ms.csv (stamp,ms) -> time per scan in ms, or None without data."""
    ms = np.array([float(row['ms']) for row in read_csv(path)])
    if len(ms) == 0:
        return None
    return {'scans': len(ms), 'mean': float(ms.mean()), 'p95': float(np.percentile(ms, 95)),
            'max': float(ms.max()), 'over_budget': int(np.sum(ms > SCAN_BUDGET_MS))}


def cpu_stats(path):
    """cpu.csv (t,node,cpu_percent,rss_mb) -> CPU and memory per node, or None without data."""
    rows = read_csv(path)
    stats = {}
    for node in sorted({row['node'] for row in rows}):
        cpu = [float(row['cpu_percent']) for row in rows if row['node'] == node]
        rss = [float(row['rss_mb']) for row in rows if row['node'] == node]
        stats[node] = {'mean_percent': float(np.mean(cpu)), 'peak_percent': max(cpu), 'peak_rss_mb': max(rss)}
    return stats or None


# ---------- the report ----------

def load(results, name):
    """A trajectory from the results folder; (0, 8) if it's missing or empty."""
    path = results / f'{name}.tum'
    return load_tum(path) if path.is_file() else np.empty((0, 8))


def compare(est, gt):
    """Pair one LIO-SAM path with the ground truth and align it both ways."""
    est, gt = associate(est, gt)
    est_xy, gt_xy = est[:, 1:3], gt[:, 1:3]
    best = apply(*align_best_fit(est_xy, gt_xy), est_xy)
    first = apply(*align_first_pose(est, gt), est_xy)
    forward, sideways = split_by_heading(best - gt_xy, yaw(gt[:, 4:8].T))
    return {'t': est[:, 0], 'gt_xy': gt_xy, 'best_xy': best, 'first_xy': first,
            'best_forward': forward, 'best_sideways': sideways,
            'best_err': errors_xy(best, gt_xy), 'first_err': errors_xy(first, gt_xy)}


def rmse_summary(c):
    return {'best_fit': rmse(c['best_err']), 'first_pose': rmse(c['first_err']),
            'best_fit_max': float(c['best_err'].max()),
            'best_fit_forward': rmse(c['best_forward']), 'best_fit_sideways': rmse(c['best_sideways'])}


def plot_overlay(path, gt, opt, live):
    """The paths from above, placed both ways: pinned at the start, and best fit."""
    fig, axes = plt.subplots(1, 2, figsize=(15, 7), sharex=True, sharey=True)
    for ax, way, title in ((axes[0], 'first', 'First pose: pinned at the start'),
                           (axes[1], 'best', 'Best fit: whole path turned + shifted')):
        ax.plot(gt[:, 1], gt[:, 2], color=GREY, linewidth=5, label='Ground truth (CARLA)')
        for c, color, label in ((live, ORANGE, 'LIO-SAM live'), (opt, BLUE, 'LIO-SAM after loop closure')):
            if c:
                ax.plot(*c[f'{way}_xy'].T, color=color, linewidth=1.5,
                        label=f'{label} (RMSE {rmse(c[f"{way}_err"]):.2f} m)')
        ax.plot(*gt[0, 1:3], 'o', color='black', markersize=8, label='Start')
        ax.set(title=title, xlabel='x (m)', ylabel='y (m)')
        ax.set_aspect('equal')
        ax.grid(alpha=0.3)
        ax.legend(loc='center')
    fig.savefig(path, dpi=150, bbox_inches='tight')
    plt.close(fig)


def plot_error(path, opt):
    """Distance from the ground truth over the drive, for both alignments."""
    t = opt['t'] - opt['t'][0]
    fig, ax = plt.subplots(figsize=(9, 4))
    for key, color, label in (('best_err', BLUE, 'Best fit'), ('first_err', ORANGE, 'First pose')):
        ax.plot(t, opt[key], color=color, linewidth=1.5, label=f'{label} (RMSE {rmse(opt[key]):.2f} m)')
    ax.set(title='LIO-SAM error after loop closure', xlabel='time (s)', ylabel='xy error (m)')
    ax.set_ylim(bottom=0)
    ax.grid(alpha=0.3)
    ax.legend()
    fig.savefig(path, dpi=150, bbox_inches='tight')
    plt.close(fig)


def print_summary(m):
    for name, e in m['rmse_xy_m'].items():
        if e:
            print(f'RMSE xy, {name + ":":10s} {e["best_fit"]:.3f} m best fit (max {e["best_fit_max"]:.3f}), '
                  f'{e["first_pose"]:.3f} m first pose')
            print(f'  best fit, split:   {e["best_fit_forward"]:.3f} m forward/back, '
                  f'{e["best_fit_sideways"]:.3f} m sideways')
    e2e = m['end_to_end_m']
    print(f'End-to-end:          {e2e["corrected"]:.3f} m corrected, {e2e["paper"]:.3f} m as in the paper '
          f'(the car really stopped {e2e["ground_truth_gap"]:.3f} m from its start)')
    if r := m['runtime_ms']:
        print(f'Time per scan:       {r["mean"]:.1f} ms mean, {r["p95"]:.1f} p95, {r["max"]:.1f} max; '
              f'{r["over_budget"]} of {r["scans"]} scans over {SCAN_BUDGET_MS:.0f} ms')
    for node, c in (m['cpu'] or {}).items():
        print(f'{node}: CPU {c["mean_percent"]:.0f}% mean, {c["peak_percent"]:.0f}% peak; '
              f'memory {c["peak_rss_mb"]:.0f} MB peak')


def evaluate(results):
    """Measure a run, write results/eval/, print a summary. Returns the metrics."""
    gt = load(results, 'ground_truth_trajectory')
    if len(gt) == 0:
        sys.exit(f'no ground truth in {results} (only CARLA bags have it)')
    est = load(results, 'lio_sam_optimized_trajectory')
    if len(est) == 0:
        sys.exit(f'no poses in {results}/lio_sam_optimized_trajectory.tum: did LIO-SAM finish?')
    est_live = load(results, 'lio_sam_trajectory')

    opt = compare(est, gt)
    live = compare(est_live, gt) if len(est_live) else None
    metrics = {
        'matched': {'optimized': len(opt['t']), 'live': len(live['t']) if live else None},
        'rmse_xy_m': {'optimized': rmse_summary(opt), 'live': rmse_summary(live) if live else None},
        'end_to_end_m': end_to_end(opt['best_xy'], opt['gt_xy']),
        'runtime_ms': runtime_stats(results / 'runtime_ms.csv'),
        'cpu': cpu_stats(results / 'cpu.csv'),
    }

    out = results / 'eval'
    out.mkdir(exist_ok=True)
    (out / 'metrics.json').write_text(json.dumps(metrics, indent=2) + '\n')
    plot_overlay(out / 'overlay.png', gt, opt, live)
    plot_error(out / 'error.png', opt)
    print_summary(metrics)
    print(f'Plots and metrics.json: {out}')
    return metrics


def main():
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    results = pathlib.Path(sys.argv[1]).resolve()
    log = results.parent / 'run.log'
    if not log.is_file() or ANCHORED not in log.read_text(errors='replace'):
        sys.exit(f"{results}: LIO-SAM's paths aren't base_link poses (mapped before #162, "
                 'or without map_bag). Map the bag again with map_bag.')
    evaluate(results)


if __name__ == '__main__':
    main()
