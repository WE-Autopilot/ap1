#!/usr/bin/env python3
"""
Print a quick summary of a mapping run's results folder: keyframes and path
length of LIO-SAM's optimized trajectory, a rough start-vs-end gap, the ground
truth's length, and the size of each saved map.

    python3 scripts/summarize_run.py <run folder>/results

Called by scripts/map_carla.sh after LIO-SAM. The start-vs-end gap is only a
rough check (the drive itself ends up to ~1 m from its start); see
src/mapping/README.md, "Is the map good?".
"""
import math
import pathlib
import sys


def load(res, name):
    """Positions (x, y, z) from a TUM file in res, or [] if it's missing."""
    p = res / name
    if not p.exists():
        return []
    return [list(map(float, l.split()[1:4])) for l in p.read_text().splitlines() if l.strip()]


def path_len(t):
    return sum(math.dist(a, b) for a, b in zip(t, t[1:]))


def main():
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    res = pathlib.Path(sys.argv[1])
    opt, gt = load(res, 'lio_sam_optimized_trajectory.tum'), load(res, 'ground_truth_trajectory.tum')
    if opt:
        print(f'LIO-SAM path: {len(opt)} keyframes, {path_len(opt):.1f} m')
        print(f'End-to-end error (start vs end of the loop): {math.dist(opt[0], opt[-1]):.3f} m')
    if gt:
        print(f'Ground truth path: {path_len(gt):.1f} m, '
              f'GT start vs end {math.dist(gt[0], gt[-1]):.3f} m (how closed the drive itself was)')
    for pcd in sorted((res / 'map').glob('*.pcd')):
        print(f'{pcd.name:24s} {pcd.stat().st_size / 1e6:8.1f} MB')


if __name__ == '__main__':
    main()
