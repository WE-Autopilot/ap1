#!/usr/bin/env python3
"""
ndt_bag_test · Replay a CARLA bag through localization and score the pose (ML-38).

  Run:      ros2 run ap1_localization ndt_bag_test --bag carla/<name>_filtered --map-run <mapping run>
  Rescore:  ros2 run ap1_localization ndt_bag_test --score-only <test folder>
  Watch:    add --foxglove, then connect Foxglove to ws://127.0.0.1:8765 during the wait
  Input:    --bag       a filtered CARLA bag: a path, or a name inside $AP1_BAGS (/ws/bags)
            --map-run   a map_bag / map_carla run folder: a path, or a name inside $AP1_MAPS
                        (/ws/maps). Its results/map/GlobalMap.pcd is the NDT map and its
                        results/ground_truth_trajectory.tum gives the map frame's origin.
                        Must be the same CARLA town as the bag.
  Output:   $AP1_BAGS/ndt_tests/<date>_<time>_<bag name>/
              run_bag/               results bag (ndt_bag_test.launch.py records it)
              run.log                everything the launch printed
              inputs.json            what this run used (for --score-only)
              estimate_world.tum     /ap1/localization/pose, moved into the CARLA world frame
              ground_truth.tum       /ground_truth/odometry
              summary.txt, .json     the numbers below
              overlay.png            paths and error over time (needs matplotlib)
  Exit:     0 both requirements met, 1 a requirement failed, 2 the test didn't run

What it checks:
  NF-003  horizontal error 95th percentile <= 0.5 m, after the best rigid fit (see below)
  NF-07   /ap1/localization/pose at >= 10 Hz (keep --rate 1.0 when measuring this). Until the
          EKF lands the pose is NDT's, capped by the 10 Hz LiDAR, so this passes at >= 9.5 Hz
          (NDT kept up with the scans) and the summary also reports missed scans.
It also reports RMSE, max, mean offset, yaw error and how long NDT took to start.

Scoring is done here until ML-24's trajectory eval can score a pose topic; then
score() should call it instead. Poses are moved into CARLA's world frame using the
same mapping origin the TF relay seeds from, and the error there is reported as is.

NF-003 is judged after the best rigid fit (rotation + shift) of the estimate onto the
truth, like evo_ape --align and ML-24's evaluate_run. Since #162 the map starts at
base_link at t=0, but LIO-SAM picks up ~0.7 deg of heading error in its first metres
and we keep it: a real kart has no ground truth to correct it with, and on the kart
the map is the world. That turn puts metres of error between the map and CARLA's
world without NDT doing anything wrong, so the unaligned numbers are shown but not
judged. The fit's yaw, tilt and shift are printed. If evo is installed, its evo_ape
numbers with and without --align are added to the summary as a cross-check.
"""
import argparse
import datetime
import json
import math
import os
import pathlib
import shutil
import signal
import subprocess
import sys

import numpy as np

POSE_TOPIC = '/ap1/localization/pose'
GROUND_TRUTH_TOPIC = '/ground_truth/odometry'
# map_bag prints this when it moves the map to base_link at t=0 (#162), same check as evaluate_run.
ANCHORED = '== Map origin -> base_link'

REQUIRED_TOPICS = ['/sensing/lidar/pointcloud', '/sensing/imu/data', '/tf_static', GROUND_TRUTH_TOPIC]
SPEED_TOPIC = '/ap1/actuation/speed'

MAX_P95_XY_M = 0.5      # NF-003
NF003 = 'NF-003 xy p95 <= 0.5 m (after best fit)'
MIN_RATE_HZ = 10.0      # NF-07
# Until the EKF lands, the pose comes straight from NDT, so it can't beat the LiDAR's
# 10 Hz: any dropped scan puts it under. 5% slack means "NDT keeps up with the scans".
RATE_TOLERANCE = 0.95
LATE_GAP_S = 0.15       # a gap longer than this means at least one 10 Hz pose was missed
MAX_GT_GAP_S = 0.1      # don't interpolate ground truth across a longer gap


def die(msg, code=2):
    print(f'error: {msg}', file=sys.stderr)
    sys.exit(code)


def env_dir(name, default):
    return pathlib.Path(os.environ.get(name) or default)


# ---------- inputs ----------

def resolve(arg, root, what):
    for candidate in (pathlib.Path(arg).expanduser(), root / arg):
        if candidate.exists():
            return candidate.resolve()
    die(f'{what} {arg} not found (as a path or in {root})')


def bag_topics(bag):
    """Topic names in a rosbag2 folder's metadata.yaml."""
    import yaml
    meta = bag / 'metadata.yaml'
    if not meta.is_file():
        die(f'{bag} has no metadata.yaml; is it a rosbag2 folder?')
    info = (yaml.safe_load(meta.read_text()) or {}).get('rosbag2_bagfile_information', {})
    return {t['topic_metadata']['name'] for t in info.get('topics_with_message_count', [])}


def map_is_anchored(run):
    """True if map_bag moved this run's map to base_link at t=0 (#162). Checks its run.log."""
    log = run / 'run.log'
    return log.is_file() and ANCHORED in log.read_text(errors='replace')


def read_mapping_origin(path):
    """First pose of the mapping run's ground truth TUM: where the map frame sits in CARLA's world.

    Same parsing as ndt_sim.launch.py, which passes it to the relay as mapping_origin.
    Returns [x, y, z, qx, qy, qz, qw].
    """
    with pathlib.Path(path).open() as trajectory:
        for line in trajectory:
            fields = line.split('#', 1)[0].split()
            if not fields:
                continue
            values = [float(field) for field in fields]
            if len(values) != 8 or not all(map(math.isfinite, values)) or math.hypot(*values[4:]) == 0:
                raise ValueError(f'expected timestamp x y z qx qy qz qw in {path}')
            return values[1:]
    raise ValueError(f'no TUM poses in {path}')


# ---------- running ----------

def run_launch(inputs, run_dir, play_delay_s, foxglove=False):
    cmd = ['ros2', 'launch', 'ap1_localization', 'ndt_bag_test.launch.py',
           f'bag:={inputs["bag"]}', f'pointcloud_map:={inputs["pointcloud_map"]}',
           f'mapping_ground_truth:={inputs["mapping_ground_truth"]}',
           f'output:={run_dir / "run_bag"}', f'rate:={inputs["rate"]}',
           f'play_delay_s:={play_delay_s}', f'foxglove:={str(foxglove).lower()}',
           f'odom_source:={inputs.get("odom_source", "ekf")}']
    for key in ('ndt_params', 'initial_offset_x', 'duration'):
        if key in inputs:
            cmd.append(f'{key}:={inputs[key]}')
    if foxglove:
        print(f'Foxglove: connect to ws://127.0.0.1:8765 in the next {play_delay_s:.0f} s '
              '(fixed frame map, follow base_link)', flush=True)
    print('$ ' + ' '.join(cmd), flush=True)
    with (run_dir / 'run.log').open('w') as log:
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                start_new_session=True)
        try:
            for line in proc.stdout:
                sys.stdout.write(line)
                log.write(line)
            return proc.wait()
        except KeyboardInterrupt:
            # Stop the whole launch the way Ctrl+C would, so the results bag is closed properly.
            print('\nstopping the launch (the results bag keeps what was recorded)...', flush=True)
            os.killpg(proc.pid, signal.SIGINT)
            try:
                return proc.wait(timeout=30)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                return proc.wait()


# ---------- reading the results bag ----------

def read_trajectories(bag):
    """(estimate, ground truth) as arrays of [t, x, y, z, qx, qy, qz, qw], from header stamps."""
    import rosbag2_py
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=''),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[POSE_TOPIC, GROUND_TRUTH_TOPIC]))
    rows = {POSE_TOPIC: [], GROUND_TRUTH_TOPIC: []}
    types = {POSE_TOPIC: PoseWithCovarianceStamped, GROUND_TRUTH_TOPIC: Odometry}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, types[topic])
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        rows[topic].append([stamp, p.x, p.y, p.z, q.x, q.y, q.z, q.w])

    def as_array(topic):
        a = np.array(rows[topic], dtype=float).reshape(-1, 8)
        return a[np.argsort(a[:, 0], kind='stable')]
    return as_array(POSE_TOPIC), as_array(GROUND_TRUTH_TOPIC)


# ---------- maths (no ROS, tested in test/test_ndt_bag_test.py) ----------

def quat_mul(a, b):
    """Hamilton product of [..., (x, y, z, w)] quaternions."""
    ax, ay, az, aw = np.moveaxis(np.asarray(a, dtype=float), -1, 0)
    bx, by, bz, bw = np.moveaxis(np.asarray(b, dtype=float), -1, 0)
    return np.stack([aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw,
                     aw * bw - ax * bx - ay * by - az * bz], axis=-1)


def quat_rotate(q, v):
    """Rotate vectors v [..., 3] by unit quaternions q [..., 4] (x, y, z, w)."""
    q = np.asarray(q, dtype=float)
    u, w = q[..., :3], q[..., 3:4]
    t = 2.0 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def yaw(q):
    x, y, z, w = np.moveaxis(np.asarray(q, dtype=float), -1, 0)
    return np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def to_world(traj, origin):
    """Move [t, x, y, z, qx, qy, qz, qw] poses from the map frame to CARLA's world frame.

    origin is world -> map ([x, y, z, qx, qy, qz, qw]), the mapping run's first ground-truth pose.
    """
    origin = np.asarray(origin, dtype=float)
    q_o = origin[3:] / np.linalg.norm(origin[3:])
    out = traj.copy()
    out[:, 1:4] = quat_rotate(q_o, traj[:, 1:4]) + origin[:3]
    q = quat_mul(np.broadcast_to(q_o, traj[:, 4:].shape), traj[:, 4:])
    out[:, 4:] = q / np.linalg.norm(q, axis=1, keepdims=True)
    return out


def associate(est, gt, max_gap_s=MAX_GT_GAP_S):
    """Ground truth at each estimate's time: position interpolated, orientation from the nearest sample.

    Returns (mask of estimates that have ground truth, gt positions [n, 3], gt quats [n, 4]).
    """
    t_e, t_g = est[:, 0], gt[:, 0]
    i = np.searchsorted(t_g, t_e)
    inside = (i > 0) & (i < len(t_g))
    lo, hi = np.clip(i - 1, 0, len(t_g) - 1), np.clip(i, 0, len(t_g) - 1)
    mask = inside & (t_g[hi] - t_g[lo] <= max_gap_s)
    pos = np.stack([np.interp(t_e[mask], t_g, gt[:, k]) for k in (1, 2, 3)], axis=1)
    nearest = np.where(np.abs(t_g[lo] - t_e) <= np.abs(t_g[hi] - t_e), lo, hi)[mask]
    return mask, pos, gt[nearest, 4:]


def rate_stats(times):
    times = np.asarray(times, dtype=float)
    if len(times) < 2:
        return {'poses': int(len(times)), 'mean_hz': 0.0, 'max_gap_s': None, 'late_gap_pct': None}
    gaps = np.diff(times)
    return {'poses': int(len(times)),
            'mean_hz': float((len(times) - 1) / (times[-1] - times[0])),
            'max_gap_s': float(gaps.max()),
            'late_gap_pct': float(100.0 * np.mean(gaps > LATE_GAP_S))}


def error_stats(est_world, gt):
    mask, gt_pos, gt_q = associate(est_world, gt)
    if not mask.any():
        return {'matched': 0}
    d = est_world[mask, 1:4] - gt_pos
    xy = np.hypot(d[:, 0], d[:, 1])
    err3 = np.linalg.norm(d, axis=1)
    dyaw = np.degrees(np.angle(np.exp(1j * (yaw(est_world[mask, 4:]) - yaw(gt_q)))))
    return {
        'matched': int(mask.sum()),
        'xy_rmse_m': float(np.sqrt(np.mean(xy ** 2))),
        'xy_mean_m': float(xy.mean()),
        'xy_p95_m': float(np.percentile(xy, 95)),
        'xy_max_m': float(xy.max()),
        '3d_rmse_m': float(np.sqrt(np.mean(err3 ** 2))),
        '3d_p95_m': float(np.percentile(err3, 95)),
        'mean_offset_xyz_m': [float(v) for v in d.mean(axis=0)],
        'yaw_p95_deg': float(np.percentile(np.abs(dyaw), 95)),
        'yaw_max_deg': float(np.abs(dyaw).max()),
        '_times': est_world[mask, 0], '_xy': xy,
    }


def rigid_fit(src, dst):
    """Rotation R and shift t that best map points src [n, 3] onto dst [n, 3] (Umeyama, no scale)."""
    mu_s, mu_d = src.mean(axis=0), dst.mean(axis=0)
    u, _, vt = np.linalg.svd((src - mu_s).T @ (dst - mu_d))
    d = np.diag([1.0, 1.0, np.sign(np.linalg.det(vt.T @ u.T))])
    r = vt.T @ d @ u.T
    return r, mu_d - r @ mu_s


def aligned_stats(est_world, gt):
    """Error left after the best rigid fit of the estimate onto the truth, and the fit."""
    mask, gt_pos, _ = associate(est_world, gt)
    if mask.sum() < 3:
        return {'matched': 0}
    est = est_world[mask, 1:4]
    r, t = rigid_fit(est, gt_pos)
    d = est @ r.T + t - gt_pos
    xy = np.hypot(d[:, 0], d[:, 1])
    err3 = np.linalg.norm(d, axis=1)
    return {
        'matched': int(mask.sum()),
        'xy_p95_m': float(np.percentile(xy, 95)),
        'xy_rmse_m': float(np.sqrt(np.mean(xy ** 2))),
        'xy_max_m': float(xy.max()),
        '3d_rmse_m': float(np.sqrt(np.mean(err3 ** 2))),
        'fit_yaw_deg': float(np.degrees(np.arctan2(r[1, 0], r[0, 0]))),
        'fit_tilt_deg': float(np.degrees(np.arccos(np.clip(r[2, 2], -1.0, 1.0)))),
        'fit_shift_at_mean_m': [float(v) for v in (gt_pos.mean(axis=0) - est.mean(axis=0))],
        '_times': est_world[mask, 0], '_xy': xy,
    }


def score_arrays(est_map, gt, origin):
    """Every number in the summary, from the estimate (map frame), ground truth and the mapping origin."""
    summary = {'rate': rate_stats(est_map[:, 0])}
    if len(gt):
        summary['bag_s'] = float(gt[-1, 0] - gt[0, 0])
    if len(est_map) and len(gt):
        summary['first_pose_after_s'] = float(est_map[0, 0] - gt[0, 0])
        summary['covered_s'] = float(est_map[-1, 0] - est_map[0, 0])
    est_world = to_world(est_map, origin) if len(est_map) else est_map
    summary['error'] = error_stats(est_world, gt) if len(est_map) and len(gt) else {'matched': 0}
    summary['aligned'] = aligned_stats(est_world, gt) if len(est_map) and len(gt) else {'matched': 0}
    aligned, rate = summary['aligned'], summary['rate']
    summary['checks'] = {
        NF003: bool(aligned.get('matched') and aligned['xy_p95_m'] <= MAX_P95_XY_M),
        'NF-07 rate >= 10 Hz': bool(rate['mean_hz'] >= MIN_RATE_HZ * RATE_TOLERANCE),
    }
    return summary, est_world


# ---------- outputs ----------

def write_tum(path, traj):
    np.savetxt(path, traj, fmt='%.9f', header='timestamp x y z qx qy qz qw')


def evo_crosscheck(test_dir):
    """evo_ape on the TUM files with and without --align, if evo is installed."""
    # pip install --user puts evo in ~/.local/bin, which often isn't on PATH
    evo = shutil.which('evo_ape') or shutil.which('evo_ape', path=str(pathlib.Path.home() / '.local' / 'bin'))
    if not evo:
        return '(evo not installed: pip install evo for the evo_ape cross-check)'
    out = []
    for extra in ([], ['--align']):
        cmd = [evo, 'tum', str(test_dir / 'ground_truth.tum'), str(test_dir / 'estimate_world.tum'),
               '--t_max_diff', '0.05', *extra]
        result = subprocess.run(cmd, capture_output=True, text=True)
        out.append('$ ' + ' '.join(['evo_ape', 'tum'] + ['ground_truth.tum', 'estimate_world.tum'] + cmd[4:]))
        text = (result.stdout or result.stderr).strip().splitlines()
        out.append('\n'.join(line for line in text if 'Initialized new' not in line))
    return '\n'.join(out)


def break_at_gaps(times, *columns, gap_s=0.5):
    """Insert NaNs where consecutive samples are more than gap_s apart, so plots don't bridge stalls."""
    cut = np.flatnonzero(np.diff(times) > gap_s) + 1
    return [np.insert(np.asarray(c, dtype=float), cut, np.nan) for c in (times, *columns)]


def plot(test_dir, est_world, gt, err, aligned):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return None
    fig, (top, bottom) = plt.subplots(2, 1, figsize=(9, 10), gridspec_kw={'height_ratios': [3, 1]})
    top.plot(gt[:, 1], gt[:, 2], label='CARLA ground truth', linewidth=2, color='0.6')
    _, ex, ey = break_at_gaps(est_world[:, 0], est_world[:, 1], est_world[:, 2])
    top.plot(ex, ey, label=POSE_TOPIC, linewidth=1)
    top.set_aspect('equal', adjustable='datalim')
    top.set_xlabel('x (m, CARLA world)')
    top.set_ylabel('y (m)')
    top.legend()
    if err.get('matched'):
        t, xy = break_at_gaps(err['_times'] - gt[0, 0], err['_xy'])
        bottom.plot(t, xy, color='0.6', linewidth=1, label='in CARLA world')
        if aligned.get('matched'):
            t, xy = break_at_gaps(aligned['_times'] - gt[0, 0], aligned['_xy'])
            bottom.plot(t, xy, label='after best fit (NF-003)')
        bottom.axhline(MAX_P95_XY_M, linestyle='--', color='0.5', label='0.5 m (NF-003, 95th pct)')
        bottom.set_xlabel('bag time (s)')
        bottom.set_ylabel('horizontal error (m)')
        bottom.legend()
    fig.tight_layout()
    path = test_dir / 'overlay.png'
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return path


def format_summary(summary, inputs):
    r, e = summary['rate'], summary['error']
    lines = [f'NDT bag test: {pathlib.Path(inputs["bag"]).name}',
             f'  map:   {inputs["pointcloud_map"]}',
             f'  odom:  {inputs.get("odom_source", "dead_reckoning")}',
             f'  rate:  {inputs["rate"]}x', '']
    lines.append(f'Pose rate:      {r["mean_hz"]:.1f} Hz over {r["poses"]} poses'
                 + (f', longest gap {r["max_gap_s"]:.2f} s, {r["late_gap_pct"]:.1f}% of gaps > '
                    f'{LATE_GAP_S} s' if r['max_gap_s'] is not None else ''))
    if 'first_pose_after_s' in summary:
        lines.append(f'Coverage:       first pose {summary["first_pose_after_s"]:.1f} s into the bag, '
                     f'{summary["covered_s"]:.0f} s of {summary["bag_s"]:.0f} s')
    if e.get('matched'):
        ox, oy, oz = e['mean_offset_xyz_m']
        lines += ['In CARLA world (map placement included, not judged):',
                  f'Horizontal err: p95 {e["xy_p95_m"]:.3f} m, RMSE {e["xy_rmse_m"]:.3f} m, '
                  f'mean {e["xy_mean_m"]:.3f} m, max {e["xy_max_m"]:.3f} m  ({e["matched"]} poses)',
                  f'3D err:         p95 {e["3d_p95_m"]:.3f} m, RMSE {e["3d_rmse_m"]:.3f} m',
                  f'Mean offset:    x {ox:+.3f}  y {oy:+.3f}  z {oz:+.3f} m (estimate - truth)',
                  f'Yaw err:        p95 {e["yaw_p95_deg"]:.2f} deg, max {e["yaw_max_deg"]:.2f} deg']
        a = summary.get('aligned', {})
        if a.get('matched', 0) >= 3:
            sx, sy, sz = a['fit_shift_at_mean_m']
            lines += ['',
                      'After best fit (judged for NF-003):',
                      f'Horizontal err: p95 {a["xy_p95_m"]:.3f} m, RMSE {a["xy_rmse_m"]:.3f} m, '
                      f'max {a["xy_max_m"]:.3f} m; 3D RMSE {a["3d_rmse_m"]:.3f} m',
                      f'  fit: yaw {a["fit_yaw_deg"]:+.2f} deg, tilt {a["fit_tilt_deg"]:.2f} deg, '
                      f'shift x {sx:+.2f}  y {sy:+.2f}  z {sz:+.2f} m',
                      '  (big above but small here = the map is turned or shifted vs CARLA, not NDT error)']
        if e['xy_mean_m'] > 20.0:
            lines.append('  !! error is tens of metres: check the map and the bag are from the same CARLA town')
    else:
        lines.append('No estimate matched ground truth in time: did NDT publish anything? See run.log.')
    lines.append('')
    lines += [f'[{"PASS" if ok else "FAIL"}] {name}' for name, ok in summary['checks'].items()]
    return '\n'.join(lines)


def score(test_dir, inputs):
    """Read the results bag, write the TUM files, summary and plot, print the summary."""
    est_map, gt = read_trajectories(test_dir / 'run_bag')
    summary, est_world = score_arrays(est_map, gt, inputs['mapping_origin'])
    write_tum(test_dir / 'estimate_world.tum', est_world)
    write_tum(test_dir / 'ground_truth.tum', gt)
    text = format_summary(summary, inputs)
    if len(est_world) and len(gt):
        text += '\n\n' + evo_crosscheck(test_dir)
        png = plot(test_dir, est_world, gt, summary['error'], summary['aligned'])
        text += f'\n\nPlot: {png}' if png else '\n\n(no matplotlib: no plot)'
    (test_dir / 'summary.txt').write_text(text + '\n')
    public = {k: v for k, v in summary.items() if k not in ('error', 'aligned')}
    for key in ('error', 'aligned'):
        public[key] = {k: v for k, v in summary[key].items() if not k.startswith('_')}
    (test_dir / 'summary.json').write_text(json.dumps(public, indent=2) + '\n')
    print('\n' + text)
    print(f'\nResults: {test_dir}')
    return 0 if all(summary['checks'].values()) else 1


# ---------- main ----------

def parse_args(argv=None):
    bags, maps = env_dir('AP1_BAGS', '/ws/bags'), env_dir('AP1_MAPS', '/ws/maps')
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--bag', help=f'filtered CARLA bag: a path or a name in {bags}')
    p.add_argument('--map-run', help=f'mapping run folder: a path or a name in {maps}')
    p.add_argument('--pointcloud-map', type=pathlib.Path, help='override the map (.pcd)')
    p.add_argument('--mapping-ground-truth', type=pathlib.Path,
                   help='override the mapping ground truth (.tum) that sets the map origin')
    p.add_argument('--rate', type=float, default=1.0, help='playback rate (default 1.0; keep it for NF-07)')
    p.add_argument('--odom-source', choices=('ekf', 'dead_reckoning'), default='ekf',
                   help='odometry source for odom -> base_link (default ekf)')
    p.add_argument('--ndt-params', type=pathlib.Path, help='NDT parameter YAML override')
    p.add_argument('--initial-offset-x', type=float, default=0.0, help='initial map-to-odom x error (m)')
    p.add_argument('--duration', type=float, default=-1.0, help='playback duration in seconds (-1 for full bag)')
    p.add_argument('--play-delay', type=float, default=25.0,
                   help='seconds to wait for the map to load before playing (default 25; the Town07 map takes ~19 s)')
    p.add_argument('--foxglove', action='store_true',
                   help='also start the Foxglove bridge on ws://127.0.0.1:8765 to watch the run')
    p.add_argument('--out', type=pathlib.Path, default=bags / 'ndt_tests',
                   help=f'parent folder for test runs (default {bags / "ndt_tests"})')
    p.add_argument('--score-only', type=pathlib.Path, metavar='TEST_DIR',
                   help='rescore an earlier test folder without replaying')
    args = p.parse_args(argv)
    args.bags, args.maps = bags, maps
    if not args.score_only and not args.bag:
        p.error('--bag is required (or use --score-only)')
    return args


def main(argv=None):
    args = parse_args(argv)
    if not os.environ.get('ROS_DISTRO') or shutil.which('ros2') is None:
        die('ROS 2 isn\'t sourced: source /ws/install/setup.bash (the dev container does this for new shells)')

    if args.score_only:
        test_dir = args.score_only.expanduser().resolve()
        inputs_file = test_dir / 'inputs.json'
        if not inputs_file.is_file():
            die(f'{test_dir} has no inputs.json; is it an ndt_bag_test folder?')
        return score(test_dir, json.loads(inputs_file.read_text()))

    bag = resolve(args.bag, args.bags, 'bag')
    run = resolve(args.map_run, args.maps, 'mapping run') if args.map_run else None
    pcd = args.pointcloud_map or (run / 'results' / 'map' / 'GlobalMap.pcd' if run else None)
    gt_tum = args.mapping_ground_truth or (run / 'results' / 'ground_truth_trajectory.tum' if run else None)
    if pcd is None or gt_tum is None:
        die('give --map-run, or both --pointcloud-map and --mapping-ground-truth')
    for path, what in ((pcd, 'map'), (gt_tum, 'mapping ground truth')):
        if not pathlib.Path(path).is_file():
            die(f'{what} {path} not found')
    if run and not args.pointcloud_map and not map_is_anchored(run):
        die(f'{run.name} was mapped before #162, so its map starts at the LiDAR, not base_link. '
            'Map the bag again with map_bag.')

    topics = bag_topics(bag)
    missing = [t for t in REQUIRED_TOPICS if t not in topics]
    if missing:
        die(f'{bag.name} is missing {", ".join(missing)}: use a filtered CARLA bag (record_bag --filter)')
    if SPEED_TOPIC not in topics:
        print(f'warning: {bag.name} has no {SPEED_TOPIC}, so {args.odom_source} odometry will not move '
              'between NDT matches. Record with record_bag --wheel-speed.', file=sys.stderr)

    try:
        origin = read_mapping_origin(gt_tum)
    except (OSError, ValueError) as error:
        die(str(error))

    test_dir = args.out.expanduser() / f'{datetime.datetime.now():%Y-%m-%d_%H%M%S}_{bag.name}'
    test_dir.mkdir(parents=True)
    inputs = {'bag': str(bag), 'pointcloud_map': str(pathlib.Path(pcd).resolve()),
              'mapping_ground_truth': str(pathlib.Path(gt_tum).resolve()), 'mapping_origin': origin,
              'rate': args.rate, 'odom_source': args.odom_source,
              'initial_offset_x': args.initial_offset_x, 'duration': args.duration}
    if args.ndt_params:
        inputs['ndt_params'] = str(args.ndt_params.expanduser().resolve())
    (test_dir / 'inputs.json').write_text(json.dumps(inputs, indent=2) + '\n')

    if args.foxglove and subprocess.run(['ros2', 'pkg', 'prefix', 'foxglove_bridge'],
                                        capture_output=True).returncode != 0:
        die('--foxglove needs foxglove_bridge (apt install ros-jazzy-foxglove-bridge, or use the dev image)')
    code = run_launch(inputs, test_dir, args.play_delay, args.foxglove)
    if not (test_dir / 'run_bag' / 'metadata.yaml').is_file():
        die(f'no results bag was written (launch exited with {code}); see {test_dir / "run.log"}')
    if code != 0:
        print(f'warning: the launch exited with {code}; scoring what was recorded', file=sys.stderr)
    return score(test_dir, inputs)


if __name__ == '__main__':
    sys.exit(main())
