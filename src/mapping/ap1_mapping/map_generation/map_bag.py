#!/usr/bin/env python3
"""
map_bag.py · Map ANY recorded bag (CARLA or kart) with LIO-SAM.

  Run:        ros2 run ap1_mapping map_bag --bag <name or path> [options]
  Examples:   ros2 run ap1_mapping map_bag --bag carla/2026-12-01_1430_town01_short_filtered
              ros2 run ap1_mapping map_bag --bag kart/2026-12-05_campus \
                  --params <kart LIO-SAM params> \
                  --mounts $(ros2 pkg prefix ap1_mapping)/share/ap1_mapping/config/mounts_kart.yaml
  Input:      a rosbag2 folder: a path, or a name inside $AP1_BAGS (/ws/bags = the repo's bags/)
  Output:     $AP1_MAPS/<date>_<time>_<bag name>/ (/ws/maps = the repo's maps/)
                lio_sam_params.yaml, mounts.yaml   what this run used
                run.log                            everything printed
                results/                           map (.pcd), trajectories (.tum), lio_sam.log
  Calls:      ap1_mapping.map_generation.run_lio_sam (LIO-SAM on the bag, via python -m),
              summarize_run.summarize() (the summary)
  Called by:  you; map_carla imports setup_run() and map_run()
  Needs:      ROS 2 + the workspace sourced (checked, not done for you)
  More:       map_generation/README.md (recordings folder, kart bag contract)

How it works:
- Sensor mounts come from --mounts: the launch file publishes them on
  /tf_static and the bag's own /tf_static isn't played.
- LIO-SAM starts its map at the lidar, levelled by the IMU; anchor_map() then
  moves the .pcd files and LIO-SAM's .tum trajectories so their frame is
  base_link at t=0 (its tilt and heading included). The trajectories become
  base_link poses, like the ground truth's.
- Ground truth is compared only if the bag has /ground_truth/odometry
  (CARLA bags do, kart bags don't).
"""
import argparse
import datetime
import os
import pathlib
import re
import shutil
import subprocess
import sys

import numpy as np
import yaml

from ap1_mapping.map_generation.preflight import die, env_dir, require_ros, require_pkg, stop_leftovers, wait_for_exit
from ap1_mapping.map_generation.summarize_run import summarize
from ap1_mapping.simulation.common.carla_frames import quat_from_rpy, rot_matrix
from ap1_mapping.simulation.common.sensor_config import CONFIG_DIR

BAGS_ROOT = env_dir('AP1_BAGS')
MAPS_ROOT = env_dir('AP1_MAPS')
# The CARLA car's mounts: package data next to the simulation code (works from source and installed).
DEFAULT_MOUNTS = pathlib.Path(CONFIG_DIR) / 'mounts.yaml'
GROUND_TRUTH_TOPIC = '/ground_truth/odometry'
LIDAR_FRAME = 'lidar_link'   # lidarFrame in the LIO-SAM params; its entry in mounts.yaml
MAP_PCDS = ('GlobalMap.pcd', 'CornerMap.pcd', 'SurfMap.pcd', 'trajectory.pcd')
PCD_XYZI = b'FIELDS x y z intensity\n'
LIO_SAM_TUMS = ('lio_sam_optimized_trajectory.tum', 'lio_sam_trajectory.tum')

# LIO-SAM's 4 node processes, as a pgrep pattern (to clean up before and after a run).
LIO_SAM_PROCS = 'lio_sam_(imuPreintegration|imageProjection|featureExtraction|mapOptimization)'

# --paper-imu: the LIO-SAM paper's IMU noise values, swapped into the run's params copy.
PAPER_IMU = {'imuAccNoise': '3.99e-3', 'imuGyrNoise': '1.56e-3',
             'imuAccBiasN': '6.44e-5', 'imuGyrBiasN': '3.56e-5'}


# ---------- inputs ----------

def share_dir():
    """ap1_mapping's installed share/ folder (launch files, LIO-SAM params)."""
    try:
        from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
        return pathlib.Path(get_package_share_directory('ap1_mapping'))
    except (ImportError, PackageNotFoundError):
        die("can't find the installed ap1_mapping package: build it (colcon build --packages-select "
            "ap1_mapping) and source install/setup.bash")


def resolve_bag(arg, root=BAGS_ROOT):
    """A bag folder from a path, or from a name inside the recordings folder."""
    for candidate in (pathlib.Path(arg).expanduser(), root / arg):
        if candidate.is_dir():
            return candidate.resolve()
    die(f'bag not found: {arg} (looked for it as a path and in {root})')


def bag_topics(bag):
    """Topic names listed in a rosbag2 folder's metadata.yaml."""
    meta = bag / 'metadata.yaml'
    if not meta.is_file():
        die(f'{bag} has no metadata.yaml; is it a rosbag2 folder?')
    info = (yaml.safe_load(meta.read_text()) or {}).get('rosbag2_bagfile_information', {})
    return {t['topic_metadata']['name'] for t in info.get('topics_with_message_count', [])}


def check_inputs(params, mounts):
    if not params.is_file():
        die(f'params file not found: {params}')
    if not mounts.is_file():
        die(f'mounts file not found: {mounts}')
    data = yaml.safe_load(mounts.read_text())
    if not isinstance(data, dict) or not data:
        die(f'{mounts}: expected one entry per sensor frame (see src/mapping/ap1_mapping/simulation/config/mounts.yaml)')


def add_map_args(p):
    """Options shared by map_bag.py and map_carla.py."""
    p.add_argument('--params', type=pathlib.Path, default=share_dir() / 'config/lio_sam_carla.yaml',
                   help='LIO-SAM params (default: ap1_mapping\'s config/lio_sam_carla.yaml)')
    p.add_argument('--mounts', type=pathlib.Path, default=DEFAULT_MOUNTS,
                   help='sensor mounts, published on /tf_static (default: the CARLA car\'s, '
                        'simulation/config/mounts.yaml)')
    p.add_argument('--rate', type=float, default=0.5, help='LIO-SAM playback rate (default: 0.5)')
    p.add_argument('--paper-imu', action='store_true',
                   help='use the LIO-SAM paper IMU noise values instead of the params file\'s')
    p.add_argument('--out', type=pathlib.Path, default=MAPS_ROOT,
                   help=f'parent folder for runs (default: {MAPS_ROOT}, from $AP1_MAPS)')
    p.add_argument('--dry-run', action='store_true', help='print what would run and stop')


def lio_command(bag, run_dir, rate, ground_truth):
    cmd = [sys.executable, '-m', 'ap1_mapping.map_generation.run_lio_sam', '--bag', str(bag),
           '--params', str(run_dir / 'lio_sam_params.yaml'), '--mounts', str(run_dir / 'mounts.yaml'),
           '--launch-pkg', 'ap1_mapping', '--launch-file', 'lio_sam_carla.launch.py',
           '--rate', str(rate), '--output', str(run_dir / 'results')]
    return cmd + ['--ground-truth'] if ground_truth else cmd


def new_run_dir(out, name):
    run_dir = out.expanduser() / f'{datetime.datetime.now():%Y-%m-%d_%H%M}_{name}'
    if run_dir.exists():
        die(f'{run_dir} already exists; wait a minute or use --out')
    return run_dir


# ---------- running ----------

def tum_pose(fields):
    """TUM 'x y z qx qy qz qw' (strings) -> 4x4 pose."""
    v = [float(f) for f in fields]
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = rot_matrix(v[3:]), v[:3]
    return T


def tum_fields(T):
    """4x4 pose -> TUM 'x y z qx qy qz qw' text."""
    R = T[:3, :3]
    i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2], np.trace(R)]))
    if i == 3:
        q = [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1], 1 + np.trace(R)]
    else:
        j, k = (i + 1) % 3, (i + 2) % 3
        q = [0.0, 0.0, 0.0, R[k, j] - R[j, k]]
        q[i], q[j], q[k] = 1 + R[i, i] - R[j, j] - R[k, k], R[j, i] + R[i, j], R[k, i] + R[i, k]
    q = np.array(q) / np.linalg.norm(q)
    return ' '.join(f'{v:.9f}' for v in [*T[:3, 3], *(q if q[3] >= 0 else -q)])


def anchor_map(run_dir):
    """Move the saved map and LIO-SAM trajectories so their frame is base_link at t=0.

    LIO-SAM's frame is its first keyframe's lidar pose, levelled by the IMU.
    T_map_base0 = T_map_lidar0 * T_base_lidar^-1 (mount); every point goes through
    its inverse, and each trajectory pose (a lidar pose) becomes a base_link pose.
    Returns T_map_base0 (4x4).
    """
    results = run_dir / 'results'
    mount = yaml.safe_load((run_dir / 'mounts.yaml').read_text())[LIDAR_FRAME]
    base_lidar = np.eye(4)
    base_lidar[:3, :3] = rot_matrix(quat_from_rpy(*np.radians(mount['rpy'])))
    base_lidar[:3, 3] = mount['xyz']
    lidar_base = np.linalg.inv(base_lidar)
    first = (results / 'lio_sam_optimized_trajectory.tum').read_text().split()[1:8]
    map_base0 = tum_pose(first) @ lidar_base
    T = np.linalg.inv(map_base0)

    for pcd in (results / 'map' / name for name in MAP_PCDS):
        if not pcd.exists():
            continue
        raw = pcd.read_bytes()
        start = raw.find(b'DATA binary\n') + len(b'DATA binary\n')
        if PCD_XYZI not in raw[:start] or start < len(b'DATA binary\n'):
            die(f'{pcd}: expected a binary x y z intensity PCD (what LIO-SAM saves)')
        pts = np.frombuffer(raw, '<f4', offset=start).reshape(-1, 4).copy()
        pts[:, :3] = pts[:, :3] @ T[:3, :3].T + T[:3, 3]
        pcd.write_bytes(raw[:start] + pts.tobytes())

    for tum in (results / name for name in LIO_SAM_TUMS):
        if tum.exists():
            rows = [line.split() for line in tum.read_text().splitlines() if line.strip()]
            tum.write_text(''.join(f'{r[0]} {tum_fields(T @ tum_pose(r[1:8]) @ lidar_base)}\n' for r in rows))
    return map_base0


class Tee:
    """Write to the terminal and to run.log at once."""
    def __init__(self, stream, log):
        self.stream, self.log = stream, log

    def write(self, text):
        self.stream.write(text)
        self.log.write(text)

    def flush(self):
        self.stream.flush()
        self.log.flush()


def run(cmd):
    """Run cmd, copying its output to our stdout (and so to run.log). Returns its exit code."""
    env = dict(os.environ, PYTHONUNBUFFERED='1')   # so child Python prints show up live
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env)
    try:
        while chunk := os.read(proc.stdout.fileno(), 4096):
            sys.stdout.write(chunk.decode(errors='replace'))
            sys.stdout.flush()
        return proc.wait()
    except KeyboardInterrupt:   # Ctrl+C reaches the child too; let it clean up
        proc.wait()
        raise


def ros_checks():
    """Before anything slow: ROS sourced, packages built, no leftovers from an earlier run."""
    require_ros()
    require_pkg('lio_sam', "lio_sam isn't installed (it's prebuilt in the mapping and all-dev images)")
    require_pkg('ap1_mapping', "ap1_mapping isn't built: colcon build --packages-select ap1_mapping")
    stop_leftovers(f'{LIO_SAM_PROCS}|ros2 bag play', 'LIO-SAM / bag playback')


def setup_run(run_dir, params, mounts, paper_imu):
    """Make the run folder, copy in the params and mounts used, and start run.log."""
    run_dir.mkdir(parents=True)
    # Kept with the results, so every map records what made it. --paper-imu swaps
    # the 4 IMU noise values in the copy; the original is never touched.
    text = params.read_text()
    if paper_imu:
        for key, value in PAPER_IMU.items():
            text = re.sub(rf'^(\s*{key}:).*$', rf'\g<1> {value}   # paper value (--paper-imu)',
                          text, flags=re.MULTILINE)
    (run_dir / 'lio_sam_params.yaml').write_text(text)
    shutil.copy(mounts, run_dir / 'mounts.yaml')

    log_path = run_dir / 'run.log'
    print(f'Run folder: {run_dir} (log: {log_path})')
    log = open(log_path, 'a')
    sys.stdout = Tee(sys.__stdout__, log)
    sys.stderr = Tee(sys.__stderr__, log)


def map_run(run_dir, bag, rate, ground_truth, step=''):
    """LIO-SAM on the bag, then the summary. Exits 1 if LIO-SAM fails."""
    results = run_dir / 'results'
    print(f'\n== {step}LIO-SAM at {rate}x on {bag.name} ==')
    if not ground_truth:
        print(f'(no {GROUND_TRUTH_TOPIC} in the bag: no ground-truth comparison)')
    lio_ok = run(lio_command(bag, run_dir, rate, ground_truth)) == 0
    # run_lio_sam.py doesn't wait for the launch to exit; let LIO-SAM finish its shutdown save.
    wait_for_exit('lio_sam_mapOptimization', 30)

    if not lio_ok:
        print(f'\nLIO-SAM run FAILED. Look in {results}/lio_sam.log:')
        lio_log = results / 'lio_sam.log'
        if lio_log.exists():
            hits = [f'{n}:{line}' for n, line in enumerate(lio_log.read_text(errors='replace').splitlines(), 1)
                    if re.search(r'died|error|large velocity|segment|exit', line, re.IGNORECASE)]
            print('\n'.join(hits[-15:]))
        print(f'If imuPreintegration died or the path flew off, retry with --paper-imu --bag {bag}')
        sys.exit(1)

    print('\n== Map origin -> base_link at t=0 ==')
    map_base0 = anchor_map(run_dir)
    R, (x, y, z) = map_base0[:3, :3], map_base0[:3, 3]
    roll, pitch, yaw = np.degrees([np.arctan2(R[2, 1], R[2, 2]), -np.arcsin(R[2, 0]), np.arctan2(R[1, 0], R[0, 0])])
    print(f'Moved the map by base_link\'s start in LIO-SAM\'s frame: ({x:.3f}, {y:.3f}, {z:.3f}) m, '
          f'roll {roll:.3f} pitch {pitch:.3f} yaw {yaw:.3f} deg')

    print('\n== Summary ==')
    summarize(results)

    # Optional: RMSE against ground truth, only with ground truth and evo installed.
    if ground_truth and shutil.which('evo_ape'):
        ape = subprocess.run(['evo_ape', 'tum', str(results / 'ground_truth_trajectory.tum'),
                              str(results / 'lio_sam_optimized_trajectory.tum'),
                              '--align', '--t_max_diff', '0.05'], capture_output=True, text=True)
        (results / 'ape.txt').write_text(ape.stdout)
        print('\n'.join(l for l in ape.stdout.splitlines() if re.search('rmse|max|mean', l)))
    elif ground_truth:
        print('(pip install evo for RMSE against ground truth)')

    print(f'\nMap:     {results}/map/GlobalMap.pcd')
    print(f'Results: {results}')


# ---------- main ----------

def main(argv=None):
    """Entry point (ros2 run calls this directly): Ctrl+C exits quietly with 130."""
    try:
        _main(argv)
    except KeyboardInterrupt:
        sys.exit(130)


def _main(argv=None):
    p = argparse.ArgumentParser(description='Run LIO-SAM on a recorded bag (sim or real) and save the map.')
    p.add_argument('--bag', required=True,
                   help=f'bag folder: a path, or a name inside {BAGS_ROOT} (e.g. kart/<name>)')
    add_map_args(p)
    args = p.parse_args(argv)
    if args.rate <= 0:
        p.error('--rate must be above 0')

    bag = resolve_bag(args.bag)
    ground_truth = GROUND_TRUTH_TOPIC in bag_topics(bag)
    params, mounts = args.params.expanduser().resolve(), args.mounts.expanduser().resolve()
    check_inputs(params, mounts)
    run_dir = new_run_dir(args.out, bag.name)

    if args.dry_run:
        print(f'Run folder: {run_dir}')
        print(' '.join(lio_command(bag, run_dir, args.rate, ground_truth)))
        print(f'   params: {params}' + (' (paper IMU noise)' if args.paper_imu else ''))
        print(f'   mounts: {mounts}')
        print(f'   ground truth: {"yes" if ground_truth else "no"}')
        return

    ros_checks()
    setup_run(run_dir, params, mounts, args.paper_imu)
    map_run(run_dir, bag, args.rate, ground_truth)


if __name__ == '__main__':
    main()
