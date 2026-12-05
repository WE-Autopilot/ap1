#!/usr/bin/env python3
"""
map_carla.py · One command for a CARLA map: record → filter → map.

  Run:        ros2 run ap1_mapping map_carla --map <Town> [--short] [--name <text>] [options]
  Example:    ros2 run ap1_mapping map_carla --map Town01 --short --name imu_test
  Input:      a running CARLA (0.9.16) at --host
  Output:     bags  ~/WEAP/bags/carla/<date>_<time>_<name>_raw and _filtered
              map   ~/WEAP/maps/<date>_<time>_<name>/   (same layout as map_bag.py)
              <name> is --name, or the town (e.g. town01_short)
  Calls:      ap1_mapping.simulation.record_bag --filter (record + filter, via python -m),
              then map_bag.py's setup_run() and map_run() (LIO-SAM + summary)
  Called by:  you
  Needs:      ROS 2 + the workspace sourced, the carla Python client
              (x86 only: run it in mapping-dev-amd64)
  More:       src/mapping/README.md ("Run it", options, when it goes wrong)

Re-map a bag it recorded later, without CARLA:
    ros2 run ap1_mapping map_bag --bag carla/<date>_<time>_<name>_filtered
"""
import argparse
import datetime
import os
import pathlib
import re
import sys

from ap1_mapping.map_generation.preflight import die, require_python_module, warn_low_disk
from ap1_mapping.map_generation.map_bag import (BAGS_ROOT, GROUND_TRUTH_TOPIC, add_map_args, bag_topics,
                     check_inputs, lio_command, map_run, new_run_dir, ros_checks, run, setup_run)

MIN_DISK_GB = 20


def main(argv=None):
    """Entry point (ros2 run calls this directly): Ctrl+C exits quietly with 130."""
    try:
        _main(argv)
    except KeyboardInterrupt:
        sys.exit(130)


def _main(argv=None):
    p = argparse.ArgumentParser(description='Record a CARLA drive, filter it, and map it with LIO-SAM.')
    p.add_argument('--map', required=True, help='CARLA map to drive, e.g. Town01 (CARLA must be running)')
    p.add_argument('--short', action='store_true', help='smallest closed loop through the spawn point (much faster)')
    p.add_argument('--spawn-point', type=int, help='where the loop starts and ends (try another if the route fails)')
    p.add_argument('--host', default=os.environ.get('CARLA_HOST', 'localhost'),
                   help='CARLA host (default: $CARLA_HOST or localhost)')
    p.add_argument('--name', help='name for the bags and the map folder, after the date and time '
                                  '(default: the town, e.g. town01_short)')
    p.add_argument('--bag-dir', type=pathlib.Path, default=BAGS_ROOT / 'carla',
                   help=f'where the raw and filtered bags go (default: {BAGS_ROOT}/carla)')
    add_map_args(p)
    args = p.parse_args(argv)
    if args.rate <= 0:
        p.error('--rate must be above 0')
    if args.name is not None and not re.fullmatch(r'[A-Za-z0-9._-]+', args.name):
        p.error('--name can only use letters, digits, ".", "_" and "-"')

    params, mounts = args.params.expanduser().resolve(), args.mounts.expanduser().resolve()
    check_inputs(params, mounts)

    # ---------- names ----------
    name = args.name or args.map.lower() + ('_short' if args.short else '')   # e.g. town01_short
    stamp = f'{datetime.datetime.now():%Y-%m-%d_%H%M}'
    bag_dir = args.bag_dir.expanduser().resolve()
    raw = bag_dir / f'{stamp}_{name}_raw'
    filtered = bag_dir / f'{stamp}_{name}_filtered'   # record_bag.py --filter: <raw minus _raw>_filtered
    run_dir = new_run_dir(args.out, name)
    for path in (raw, filtered):
        if path.exists():
            die(f'{path} already exists; wait a minute or use --bag-dir')

    # The same mounts file places the sensors in CARLA and is published during mapping.
    record = [sys.executable, '-m', 'ap1_mapping.simulation.record_bag', '--map', args.map,
              '--host', args.host, '--out', str(raw), '--mounts', str(mounts), '--filter']
    if args.short:
        record.append('--short')
    if args.spawn_point is not None:
        record += ['--spawn-point', str(args.spawn_point)]

    if args.dry_run:
        print(f'Bags:       {bag_dir}')
        print(f'Run folder: {run_dir}')
        print('1. ' + ' '.join(record))
        print('2. ' + ' '.join(lio_command(filtered, run_dir, args.rate, True)))
        print(f'   params: {params}' + (' (paper IMU noise)' if args.paper_imu else ''))
        print(f'   mounts: {mounts}')
        return

    # ---------- checks, before anything slow ----------
    ros_checks()
    require_python_module('carla', 'CARLA client missing: python3 -m pip install '
                          '-r src/mapping/ap1_mapping/simulation/requirements.txt --break-system-packages')
    bag_dir.mkdir(parents=True, exist_ok=True)
    warn_low_disk(bag_dir, MIN_DISK_GB)

    setup_run(run_dir, params, mounts, args.paper_imu)

    # ---------- 1. record + filter ----------
    print(f'\n== 1/2 Recording {args.map} in CARLA ({args.host}), then filtering ==')
    if run(record) != 0:
        die('recording failed (see above)')
    if not filtered.is_dir():
        die(f'filtered bag not found at {filtered}')

    # ---------- 2. LIO-SAM ----------
    map_run(run_dir, filtered, args.rate, GROUND_TRUTH_TOPIC in bag_topics(filtered), step='2/2 ')


if __name__ == '__main__':
    main()
