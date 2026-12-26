#!/usr/bin/env python3
"""Run the Sprint 8 NDT grid, collecting full-route and 2 m offset results."""

import argparse
import csv
import json
import os
from pathlib import Path
import statistics
import subprocess
import sys
import time

import numpy as np
import psutil
import yaml

from ndt_bag_test import associate, map_is_anchored


RESOLUTIONS = (1.0, 2.0, 3.0)
ITERATIONS = (15, 30)
OFFSET_DURATION = 60.0


def run_test(bag, map_args, params, directory, offset=0.0):
    directory.mkdir(parents=True, exist_ok=False)
    command = [sys.executable, str(Path(__file__).with_name('ndt_bag_test.py')),
               '--bag', str(bag), *map_args, '--ndt-params', str(params),
               '--rate', '1.0', '--play-delay', '60', '--out', str(directory),
               '--initial-offset-x', str(offset)]
    if offset:
        command += ['--duration', str(OFFSET_DURATION)]
    print(f'Running {directory}', flush=True)
    samples = []
    with (directory / 'console.log').open('w') as log, (directory / 'cpu.csv').open('w') as cpu:
        writer = csv.writer(cpu)
        writer.writerow(['wall_time_s', 'pid', 'cpu_percent'])
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        root = psutil.Process(process.pid)
        matcher = None
        start = time.monotonic()
        was_playing = False
        while process.poll() is None:
            playing = False
            try:
                children = root.children(recursive=True)
            except psutil.NoSuchProcess:
                break
            for child in children:
                try:
                    args = child.cmdline()
                    if any(Path(arg).name == 'autoware_ndt_scan_matcher_node' for arg in args[:2]):
                        if matcher is None or matcher.pid != child.pid:
                            matcher = child
                            matcher.cpu_percent()
                    if 'bag' in args and 'play' in args:
                        playing = True
                except (psutil.NoSuchProcess, psutil.AccessDenied):
                    continue
            if matcher is not None and playing:
                try:
                    value = matcher.cpu_percent()
                    if was_playing:
                        samples.append(value)
                        writer.writerow([round(time.monotonic() - start, 3), matcher.pid, value])
                        cpu.flush()
                except psutil.NoSuchProcess:
                    matcher = None
            was_playing = playing
            time.sleep(1)
        code = process.wait()
    runs = list(directory.glob('*/summary.json'))
    if code not in (0, 1) or len(runs) != 1:
        raise RuntimeError(f'bag test exited {code}; see {directory}/console.log')
    return runs[0].parent, samples


def scan_stats(bag, out):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    fields = ('iteration_num', 'exe_time_ms')
    topics = {t.name: (t.name.rsplit('/', 1)[-1], get_message(t.type))
              for t in reader.get_all_topics_and_types()
              if t.name.rsplit('/', 1)[-1] in fields}
    if {field for field, _ in topics.values()} != set(fields):
        raise RuntimeError(f'missing NDT debug topics in {bag}: {list(topics)}')
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    rows = {}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        field, msg_type = topics[topic]
        msg = deserialize_message(data, msg_type)
        stamp = msg.header.stamp if hasattr(msg, 'header') else msg.stamp
        key = stamp.sec * 1_000_000_000 + stamp.nanosec
        rows.setdefault(key, {})[field] = msg.data
    with out.open('w') as file:
        writer = csv.DictWriter(file, fieldnames=['stamp_ns', *fields])
        writer.writeheader()
        for key, values in sorted(rows.items()):
            writer.writerow({'stamp_ns': key, **values})
    iterations = [r['iteration_num'] for r in rows.values() if 'iteration_num' in r]
    times = [r['exe_time_ms'] for r in rows.values() if 'exe_time_ms' in r]
    return statistics.mean(iterations), max(iterations), statistics.mean(times)


def recovery_seconds(baseline, offset):
    """Time from bag start to 1 continuous second within 0.5 m of unoffset tracking."""
    if not (baseline / 'estimate_world.tum').stat().st_size or not (offset / 'estimate_world.tum').stat().st_size:
        return None
    normal = np.loadtxt(baseline / 'estimate_world.tum', ndmin=2)
    shifted = np.loadtxt(offset / 'estimate_world.tum', ndmin=2)
    truth = np.loadtxt(offset / 'ground_truth.tum', ndmin=2)
    if min(len(normal), len(shifted), len(truth)) < 2:
        return None
    mask, positions, _ = associate(shifted, normal, max_gap_s=0.15)
    errors = np.linalg.norm(shifted[mask, 1:3] - positions[:, :2], axis=1)
    stamps = shifted[mask, 0]
    first = previous = None
    for stamp, error in zip(stamps, errors):
        if error > 0.5:
            first = previous = None
            continue
        if first is None or stamp - previous > 0.15:
            first = stamp
        previous = stamp
        if stamp - first >= 1.0 - 1e-6:
            return float(first - truth[0, 0])
    return None


def settling_seconds(scan_csv, bag_start):
    """Match #163: time to the first of twenty consecutive scans under five iterations."""
    with scan_csv.open() as file:
        scans = [row for row in csv.DictReader(file) if row['iteration_num']]
    consecutive = 0
    for index, scan in enumerate(scans):
        consecutive = consecutive + 1 if int(scan['iteration_num']) < 5 else 0
        if consecutive == 20:
            return int(scans[index - 19]['stamp_ns']) / 1e9 - bag_start
    return None


def write_results(out, rows):
    fields = ['resolution_m', 'max_iterations', 'p95_m', 'pose_hz', 'mean_iterations',
              'max_observed_iterations', 'mean_exe_time_ms', 'cpu_mean_pct', 'cpu_peak_pct',
              'offset_recovery_s', 'offset_pose_recovery_s', 'offset_published_poses',
              'coverage_pct', 'nf07_pass', 'status']
    with (out / 'results.csv').open('w') as file:
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    lines = ['# Sprint 8 NDT parameter sweep', '',
             'Spawn5 on the remapped spawn0 map, 1.0x playback, step_size 0.1, trans_epsilon 0.01.',
             (f'Container CPU: {len(os.sched_getaffinity(0))} logical CPUs available, '
              f'{psutil.cpu_count(logical=False)} physical cores reported.'),
             'CPU % uses one logical CPU as 100%; sampled once per second during playback.',
             'The 60 s offset test uses the #163 settling criterion (20 consecutive scans under 5 '
             'iterations, with accepted poses). Pose recovery additionally compares against the '
             'unoffset trajectory within 0.5 m for 1 continuous second.',
             'NF-07 scorer passes at 9.5 Hz; the actual measured rate is shown separately.', '',
             '| ' + ' | '.join(fields) + ' |', '| ' + ' | '.join(['---'] * len(fields)) + ' |']
    for row in rows:
        lines.append('| ' + ' | '.join(f'{row[f]:.4f}' if isinstance(row.get(f), float)
                                       else str(row.get(f, 'pending')) for f in fields) + ' |')
    (out / 'results.md').write_text('\n'.join(lines) + '\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag', required=True, type=Path)
    map_input = parser.add_mutually_exclusive_group(required=True)
    map_input.add_argument('--map-run', type=Path)
    map_input.add_argument('--pointcloud-map', type=Path)
    parser.add_argument('--mapping-ground-truth', type=Path)
    parser.add_argument('--base-params', required=True, type=Path)
    parser.add_argument('--out', required=True, type=Path)
    args = parser.parse_args()
    if args.map_run:
        if not map_is_anchored(args.map_run):
            parser.error('map is missing the post-#162 anchoring confirmation')
        map_args = ['--map-run', str(args.map_run)]
    else:
        if (not args.mapping_ground_truth or not args.pointcloud_map.is_file()
                or not args.mapping_ground_truth.is_file()):
            parser.error('explicit map input requires both the point cloud and mapping ground truth files')
        map_args = ['--pointcloud-map', str(args.pointcloud_map),
                    '--mapping-ground-truth', str(args.mapping_ground_truth)]
    metadata = yaml.safe_load((args.bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    bag_seconds = metadata['duration']['nanoseconds'] / 1e9
    bag_start = metadata['starting_time']['nanoseconds_since_epoch'] / 1e9
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / 'cpu_info.txt').write_text(subprocess.check_output(['lscpu'], text=True))
    rows = [{'resolution_m': resolution, 'max_iterations': limit, 'status': 'pending'}
            for resolution in RESOLUTIONS for limit in ITERATIONS]
    write_results(args.out, rows)
    for row in rows:
        resolution, limit = row['resolution_m'], row['max_iterations']
        name = f'r{resolution:.1f}_i{limit}'
        folder = args.out / name
        folder.mkdir(exist_ok=False)
        params = folder / 'ndt.param.yaml'
        document = yaml.safe_load(args.base_params.read_text())
        document['/**']['ros__parameters']['ndt'].update(
            resolution=resolution, max_iterations=limit, step_size=0.1, trans_epsilon=0.01)
        params.write_text(yaml.safe_dump(document, sort_keys=False))
        row['status'] = 'running'
        write_results(args.out, rows)
        shifted = None
        try:
            shifted, _ = run_test(args.bag, map_args, params, folder / 'offset', offset=2.0)
            offset_summary = json.loads((shifted / 'summary.json').read_text())
            if offset_summary.get('bag_s', 0) < 0.98 * OFFSET_DURATION:
                raise RuntimeError('offset recording ended before the requested duration')
            row['offset_published_poses'] = offset_summary['rate']['poses']
            offset_stats = folder / 'offset_scan_stats.csv'
            scan_stats(shifted / 'run_bag', offset_stats)
            settled = settling_seconds(offset_stats, bag_start)
            row['offset_recovery_s'] = (settled if settled is not None and row['offset_published_poses']
                                        else 'not recovered (60 s)')
        except Exception as error:
            row['offset_recovery_s'] = f'offset test error: {error}'
            print(row['offset_recovery_s'], flush=True)
            shifted = None
        try:
            baseline, samples = run_test(args.bag, map_args, params, folder / 'baseline')
            summary = json.loads((baseline / 'summary.json').read_text())
            row.update(p95_m=summary['aligned'].get('xy_p95_m'), pose_hz=summary['rate']['mean_hz'],
                       coverage_pct=100 * summary.get('covered_s', 0) / bag_seconds,
                       nf07_pass=summary['checks']['NF-07 rate >= 10 Hz'])
            if shifted is not None:
                recovery = recovery_seconds(baseline, shifted)
                row['offset_pose_recovery_s'] = recovery if recovery is not None else 'not recovered (60 s)'
            mean_iter, max_iter, mean_ms = scan_stats(baseline / 'run_bag', folder / 'scan_stats.csv')
            row.update(mean_iterations=mean_iter, max_observed_iterations=max_iter,
                       mean_exe_time_ms=mean_ms, cpu_mean_pct=statistics.mean(samples),
                       cpu_peak_pct=max(samples))
            write_results(args.out, rows)
            full_bag = summary.get('bag_s', 0) >= 0.99 * bag_seconds
            row['status'] = 'complete' if full_bag and shifted is not None else 'incomplete recording'
        except Exception as error:
            row['status'] = f'error: {error}'
            print(row['status'], flush=True)
        write_results(args.out, rows)
    eligible = [r for r in rows if r['status'] == 'complete' and r.get('p95_m') is not None
                and r['coverage_pct'] >= 99
                and r['nf07_pass']]
    if eligible and all(r['status'] == 'complete' for r in rows):
        best = min(eligible, key=lambda r: r['p95_m'])
        name = f"r{best['resolution_m']:.1f}_i{best['max_iterations']}"
        (args.out / 'chosen.param.yaml').write_text((args.out / name / 'ndt.param.yaml').read_text())
        recommendation = {'selected': best, 'reason': 'lowest p95 among full-coverage runs passing NF-07'}
    else:
        reason = ('Some grid runs are incomplete' if any(r['status'] != 'complete' for r in rows)
                  else 'No complete, full-coverage run passed NF-07')
        recommendation = {'selected': None, 'reason': reason}
    (args.out / 'recommendation.json').write_text(json.dumps(recommendation, indent=2) + '\n')
    print(json.dumps(recommendation, indent=2), flush=True)


if __name__ == '__main__':
    main()
