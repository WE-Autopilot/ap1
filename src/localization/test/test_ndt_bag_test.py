"""Checks for the ndt_bag_test scoring maths. Needs numpy and pytest, not ROS or a bag:

    cd src/localization && python3 -m pytest test/test_ndt_bag_test.py
"""
import importlib.util
import math
import pathlib

import numpy as np
import pytest

SCRIPT = pathlib.Path(__file__).resolve().parents[1] / 'scripts' / 'ndt_bag_test.py'
spec = importlib.util.spec_from_file_location('ndt_bag_test', SCRIPT)
nbt = importlib.util.module_from_spec(spec)
spec.loader.exec_module(nbt)


def yaw_quat(theta):
    return np.stack([np.zeros_like(theta), np.zeros_like(theta), np.sin(theta / 2), np.cos(theta / 2)], axis=-1)


def from_world(traj, origin):
    """Inverse of to_world: world poses -> map frame poses."""
    origin = np.asarray(origin, dtype=float)
    q_o = origin[3:] / np.linalg.norm(origin[3:])
    q_inv = q_o * np.array([-1, -1, -1, 1])
    out = traj.copy()
    out[:, 1:4] = nbt.quat_rotate(q_inv, traj[:, 1:4] - origin[:3])
    out[:, 4:] = nbt.quat_mul(np.broadcast_to(q_inv, traj[:, 4:].shape), traj[:, 4:])
    return out


def circle_drive(t, radius=40.0, speed=8.0, centre=(120.0, -35.0, 0.2), outward=0.0):
    """World-frame ground truth for a car driving a circle anticlockwise.

    outward moves every pose that far off the path, away from the centre.
    """
    theta = speed * t / radius
    x = centre[0] + (radius + outward) * np.sin(theta)
    y = centre[1] - (radius + outward) * np.cos(theta)
    z = np.full_like(t, centre[2])
    return np.column_stack([t, x, y, z, yaw_quat(theta)])


ORIGIN = [120.0, -75.0, 0.2, *yaw_quat(np.array(0.7)).tolist()]


def test_to_world_identity_keeps_poses():
    traj = circle_drive(np.linspace(0, 5, 11))
    out = nbt.to_world(traj, [0, 0, 0, 0, 0, 0, 1])
    np.testing.assert_allclose(out, traj, atol=1e-12)


def test_to_world_rotates_then_translates():
    traj = np.array([[0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]])
    out = nbt.to_world(traj, [10.0, 20.0, 1.0, *yaw_quat(np.array(math.pi / 2)).tolist()])
    np.testing.assert_allclose(out[0, 1:4], [10.0, 21.0, 1.0], atol=1e-12)
    assert nbt.yaw(out[0, 4:]) == pytest.approx(math.pi / 2)


def test_perfect_estimate_scores_zero_and_passes():
    gt = circle_drive(np.arange(0, 60, 0.01))
    est_map = from_world(circle_drive(np.arange(0.05, 59.9, 0.1)), ORIGIN)
    summary, est_world = nbt.score_arrays(est_map, gt, ORIGIN)
    err = summary['error']
    # Interpolating truth along an arc between 10 ms samples leaves a tiny chord error.
    assert err['xy_p95_m'] < 1e-3 and err['yaw_p95_deg'] < 0.5
    assert summary['rate']['mean_hz'] == pytest.approx(10.0, rel=1e-3)
    assert all(summary['checks'].values())
    assert summary['first_pose_after_s'] == pytest.approx(0.05)


def test_constant_height_offset_shows_in_3d_not_horizontal():
    gt = circle_drive(np.arange(0, 30, 0.01))
    est = circle_drive(np.arange(0.05, 29.9, 0.1))
    est[:, 3] += 2.5        # e.g. a map frame that starts at the LiDAR, not base_link
    summary, _ = nbt.score_arrays(from_world(est, ORIGIN), gt, ORIGIN)
    err = summary['error']
    assert err['xy_p95_m'] < 1e-3
    assert err['3d_p95_m'] == pytest.approx(2.5, abs=1e-3)
    assert err['mean_offset_xyz_m'][2] == pytest.approx(2.5, abs=1e-6)


def test_lateral_offset_fails_nf003():
    gt = circle_drive(np.arange(0, 30, 0.01))
    est = circle_drive(np.arange(0.05, 29.9, 0.1), outward=0.6)   # 0.6 m outside the true path
    summary, _ = nbt.score_arrays(from_world(est, ORIGIN), gt, ORIGIN)
    assert summary['error']['xy_p95_m'] == pytest.approx(0.6, abs=0.01)
    assert summary['aligned']['xy_p95_m'] > 0.5    # a fit can't straighten a path of the wrong shape
    assert not summary['checks'][nbt.NF003]


def test_aligned_error_removes_a_rotated_map():
    gt = circle_drive(np.arange(0, 30, 0.01))
    est = circle_drive(np.arange(0.05, 29.9, 0.1))
    tilted = [ORIGIN[0] + 1.0, ORIGIN[1] - 0.5, ORIGIN[2], *yaw_quat(np.array(0.7 + math.radians(2))).tolist()]
    summary, _ = nbt.score_arrays(from_world(est, tilted), gt, ORIGIN)   # map placed 2 deg and ~1 m off
    assert summary['error']['xy_p95_m'] > 1.0
    assert summary['aligned']['xy_p95_m'] < 0.01
    assert abs(summary['aligned']['fit_yaw_deg']) == pytest.approx(2.0, abs=0.05)
    assert summary['checks'][nbt.NF003]    # judged after the fit, so a turned map still passes


def test_rate_stats_counts_gaps():
    times = np.concatenate([np.arange(0, 5, 0.1), np.arange(5.5, 10, 0.1)])
    stats = nbt.rate_stats(times)
    assert stats['max_gap_s'] == pytest.approx(0.6)
    assert stats['late_gap_pct'] == pytest.approx(100 / (len(times) - 1))
    assert stats['mean_hz'] < 10
    assert nbt.rate_stats([1.0])['mean_hz'] == 0.0


def test_associate_skips_outside_and_across_gaps():
    gt = circle_drive(np.concatenate([np.arange(0, 2, 0.01), np.arange(3, 5, 0.01)]))
    est = circle_drive(np.array([-1.0, 0.5, 2.5, 4.0, 6.0]))
    mask, pos, _ = nbt.associate(est, gt)
    assert mask.tolist() == [False, True, False, True, False]
    np.testing.assert_allclose(pos, est[mask, 1:4], atol=1e-2)


def test_yaw_error_wraps_at_180():
    gt = np.array([[0.00, 0, 0, 0, *yaw_quat(np.array(math.radians(179)))],
                   [0.01, 0, 0, 0, *yaw_quat(np.array(math.radians(179)))]])
    est = np.array([[0.005, 0, 0, 0, *yaw_quat(np.array(math.radians(-179)))]])
    err = nbt.error_stats(est, gt)
    assert err['yaw_max_deg'] == pytest.approx(2.0)


def test_no_estimate_fails_both_checks():
    gt = circle_drive(np.arange(0, 10, 0.01))
    summary, _ = nbt.score_arrays(np.empty((0, 8)), gt, ORIGIN)
    assert summary['error'] == {'matched': 0}
    assert not any(summary['checks'].values())


def test_read_mapping_origin(tmp_path):
    tum = tmp_path / 'gt.tum'
    tum.write_text('# timestamp x y z qx qy qz qw\n\n12.5 1 2 3 0 0 0 1\n13.5 9 9 9 0 0 0 1\n')
    assert nbt.read_mapping_origin(tum) == [1, 2, 3, 0, 0, 0, 1]
    tum.write_text('12.5 1 2 3 0 0 0 0\n')
    with pytest.raises(ValueError):
        nbt.read_mapping_origin(tum)


def test_rate_check_allows_float_jitter_but_not_missed_scans():
    gt = circle_drive(np.arange(0, 30, 0.01))
    every_scan = circle_drive(np.arange(0.05, 29.9, 0.1))
    every_other = every_scan[::2]
    ok, _ = nbt.score_arrays(from_world(every_scan, ORIGIN), gt, ORIGIN)
    slow, _ = nbt.score_arrays(from_world(every_other, ORIGIN), gt, ORIGIN)
    assert ok['checks']['NF-07 rate >= 10 Hz']
    assert not slow['checks']['NF-07 rate >= 10 Hz']
    assert slow['rate']['late_gap_pct'] == pytest.approx(100.0)


def test_map_is_anchored_reads_run_log(tmp_path):
    assert not nbt.map_is_anchored(tmp_path)                       # no run.log
    (tmp_path / 'run.log').write_text('== LIO-SAM at 0.5x ==\n')
    assert not nbt.map_is_anchored(tmp_path)                       # mapped before #162
    (tmp_path / 'run.log').write_text('== LIO-SAM ==\n\n== Map origin -> base_link at t=0 ==\n')
    assert nbt.map_is_anchored(tmp_path)


def test_parse_args_odom_source_defaults_to_ekf():
    args = nbt.parse_args(['--bag', 'foo'])
    assert args.odom_source == 'ekf'
    args_dr = nbt.parse_args(['--bag', 'foo', '--odom-source', 'dead_reckoning'])
    assert args_dr.odom_source == 'dead_reckoning'
    with pytest.raises(SystemExit):
        nbt.parse_args(['--bag', 'foo', '--odom-source', 'invalid'])
