#!/usr/bin/env python3
"""Per-scan NDT convergence stats from a recording of ndt_sim.launch.py.

Record while the localization bag plays:

    ros2 bag record -o ndt_run /localization/ndt/pose /localization/ndt/iteration_num \
      /localization/ndt/transform_probability \
      /localization/ndt/nearest_voxel_transformation_likelihood /ground_truth/odometry

Then:

    ros2 run ap1_localization ndt_stats.py ndt_run \
      --mapping-ground-truth /path/to/results/ground_truth_trajectory.tum --out ndt_stats.csv

One row per scan NDT ran on, keyed by the scan stamp (seconds, like the TUM files):
iterations, transform_probability, nvtl, the NDT pose in map (x y z qx qy qz qw, TUM
order; empty if NDT published none), and its xy/yaw error against CARLA ground truth.
"""

import argparse
import bisect
import csv
import math
import statistics

from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message

NDT = '/localization/ndt/'
STAT_TOPICS = {
    NDT + 'iteration_num': 'iterations',
    NDT + 'transform_probability': 'transform_probability',
    NDT + 'nearest_voxel_transformation_likelihood': 'nvtl',
}
POSE_TOPIC = NDT + 'pose'
GT_TOPIC = '/ground_truth/odometry'
POSE_FIELDS = ['x', 'y', 'z', 'qx', 'qy', 'qz', 'qw']


def stamp_ns(msg):
    # Autoware debug messages carry a bare stamp, ROS messages a header.
    stamp = msg.header.stamp if hasattr(msg, 'header') else msg.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def yaw(qx, qy, qz, qw):
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def mapping_origin(path):
    """First TUM pose of the mapping run: x y z yaw of the map origin in CARLA's world."""
    with open(path) as trajectory:
        for line in trajectory:
            values = line.split()
            if values and not values[0].startswith('#'):
                x, y, z, qx, qy, qz, qw = map(float, values[1:8])
                return x, y, z, yaw(qx, qy, qz, qw)
    raise ValueError(f'No TUM poses in {path}')


def world_to_map(origin, x, y, heading):
    """CARLA ground truth (carla_map) -> NDT map frame, in 2D (CARLA roads are near flat).

    The map origin is base_link at t=0 (map_bag moves LIO-SAM's map there), which is the
    mapping run's first ground-truth pose.
    """
    ox, oy, _, oyaw = origin
    dx, dy = x - ox, y - oy
    c, s = math.cos(-oyaw), math.sin(-oyaw)
    return c * dx - s * dy, s * dx + c * dy, heading - oyaw


def read(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    wanted = set(STAT_TOPICS) | {POSE_TOPIC, GT_TOPIC}
    missing = wanted - set(types)
    if missing - {GT_TOPIC}:
        raise SystemExit(f'{bag} is missing {sorted(missing - {GT_TOPIC})}')
    reader.set_filter(rosbag2_py.StorageFilter(topics=sorted(wanted & set(types))))

    rows, truth = {}, []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, types[topic])
        if topic == GT_TOPIC:
            if msg.header.frame_id == 'carla_map':
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                truth.append((stamp_ns(msg), p.x, p.y, yaw(q.x, q.y, q.z, q.w)))
            continue
        row = rows.setdefault(stamp_ns(msg), {})
        if topic == POSE_TOPIC:
            p, q = msg.pose.position, msg.pose.orientation
            row.update(zip(POSE_FIELDS, (p.x, p.y, p.z, q.x, q.y, q.z, q.w)))
        else:
            row[STAT_TOPICS[topic]] = msg.data
    truth.sort()
    return rows, truth


def nearest(truth, stamps, ns, max_gap_ns=50_000_000):
    i = bisect.bisect_left(stamps, ns)
    best = min((j for j in (i - 1, i) if 0 <= j < len(truth)),
               key=lambda j: abs(stamps[j] - ns), default=None)
    if best is None or abs(stamps[best] - ns) > max_gap_ns:
        return None
    return truth[best]


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('bag', help='recording of ndt_sim.launch.py')
    parser.add_argument('--mapping-ground-truth',
                        help='ground_truth_trajectory.tum of the mapping run (adds error columns)')
    parser.add_argument('--out', default='ndt_stats.csv')
    parser.add_argument('--first', type=int, default=10, help='matches to print (offset test)')
    args = parser.parse_args()

    rows, truth = read(args.bag)
    origin = mapping_origin(args.mapping_ground_truth) if args.mapping_ground_truth else None
    truth_stamps = [t[0] for t in truth]
    fields = ['stamp', 'iterations', 'transform_probability', 'nvtl', *POSE_FIELDS,
              'err_xy_m', 'err_yaw_deg']

    with open(args.out, 'w', newline='') as out:
        writer = csv.DictWriter(out, fields, restval='')
        writer.writeheader()
        for ns in sorted(rows):
            row = rows[ns]
            row['stamp'] = f'{ns / 1e9:.9f}'
            gt = nearest(truth, truth_stamps, ns) if origin and 'x' in row else None
            if gt:
                gx, gy, gyaw = world_to_map(origin, *gt[1:])
                row['err_xy_m'] = math.hypot(row['x'] - gx, row['y'] - gy)
                err = yaw(row['qx'], row['qy'], row['qz'], row['qw']) - gyaw
                row['err_yaw_deg'] = math.degrees(math.atan2(math.sin(err), math.cos(err)))
            writer.writerow(row)

    stats = [rows[ns] for ns in sorted(rows) if 'iterations' in rows[ns]]
    iterations = [r['iterations'] for r in stats]
    published = sum('x' in r for r in stats)
    print(f'{len(stats)} scans matched, {published} poses published -> {args.out}')
    if iterations:
        print(f'iterations: median {statistics.median(iterations)}, max {max(iterations)}, '
              f'>= 30 (hit max): {sum(i >= 30 for i in iterations)}')
        nvtl = [r['nvtl'] for r in stats if 'nvtl' in r]
        if nvtl:
            print(f'nvtl: median {statistics.median(nvtl):.2f}, min {min(nvtl):.2f}')
    print(f'first {args.first} matches: stamp, iterations, nvtl, err_xy_m')
    for r in stats[:args.first]:
        err = r.get('err_xy_m')
        print(f"  {r['stamp']}  {r['iterations']:>3}  {r.get('nvtl', float('nan')):.2f}  "
              f"{'' if err is None else f'{err:.3f}'}")


if __name__ == '__main__':
    main()
