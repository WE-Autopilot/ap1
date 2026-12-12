#!/usr/bin/env python3
"""
evaluate_run.py · How accurate was LIO-SAM? Compare a run's trajectories with CARLA's ground truth.

  Input:      a results/ folder from run_lio_sam.py with ground_truth_trajectory.tum
              (CARLA bags only). Since #162, map_bag writes LIO-SAM's .tum files as
              base_link poses, the same body as the ground truth, so no conversion.
  Needs:      numpy only (no ROS), so the tests run anywhere

The metrics are the LIO-SAM paper's (Shan et al. 2020, Section V), in xy:
- RMSE after aligning the paths: best fit (the one rotation + shift that minimises
  it) as the headline, and first pose (paths lined up at the start: raw drift).
- End-to-end: the gap between the start and the end of a closed loop.
Why these, and the maths: src/mapping/adr/0001-lio-sam-evaluation.md.

A trajectory is an (N, 8) array of TUM rows: t, x, y, z, qx, qy, qz, qw.
"""
import numpy as np

# Pair a LIO-SAM pose with a ground-truth pose only if their stamps are this close (s):
# half a CARLA tick (10 ms), so each pose gets the ground truth of its own tick.
MAX_DT = 0.005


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
