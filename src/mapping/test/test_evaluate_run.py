"""evaluate_run.py: the trajectory metrics (no ROS, no CARLA)."""
import numpy as np
import pytest

from ap1_mapping.map_generation import evaluate_run as ev


def tum(t, x, y, yaw=None):
    """(N, 8) TUM rows [t, x, y, z, qx, qy, qz, qw]: z = 0, rotation only about z (yaw, rad)."""
    t = np.asarray(t, float)
    yaw = np.zeros(len(t)) if yaw is None else np.broadcast_to(yaw, len(t))
    zeros = np.zeros(len(t))
    return np.column_stack([t, x, y, zeros, zeros, zeros, np.sin(yaw / 2), np.cos(yaw / 2)])


def rot2d(a):
    return np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])


def curvy_path(n=200, seed=0):
    """A wandering xy path, like a car's."""
    heading = np.cumsum(np.random.default_rng(seed).normal(0, 0.05, n))
    return np.cumsum(np.column_stack([np.cos(heading), np.sin(heading)]), axis=0)


def test_load_tum_round_trip(tmp_path):
    p = tmp_path / 'a.tum'
    p.write_text('1.5 1 2 3 0 0 0 1\n2.5 4 5 6 0 0 0.7071068 0.7071068\n')
    rows = ev.load_tum(p)
    assert rows.shape == (2, 8)
    assert np.allclose(rows[1], [2.5, 4, 5, 6, 0, 0, 0.7071068, 0.7071068])


def test_load_tum_empty_file(tmp_path):
    p = tmp_path / 'empty.tum'
    p.write_text('')
    assert ev.load_tum(p).shape == (0, 8)


def test_yaw_of_quarter_turn():
    assert ev.yaw(np.array([0, 0, np.sin(np.pi / 4), np.cos(np.pi / 4)])) == pytest.approx(np.pi / 2)


def test_first_pose_worked_example():
    # true y = 50; the estimate drifts sideways from 0 to 2
    x = np.array([0, 25, 50, 75, 100.0])
    est = tum(t=x, x=x, y=x / 50)
    gt = tum(t=x, x=x + 200, y=np.full(5, 50.0))
    R, t = ev.align_first_pose(est, gt)
    aligned = ev.apply(R, t, est[:, 1:3])
    assert ev.rmse(ev.errors_xy(aligned, gt[:, 1:3])) == pytest.approx(np.sqrt(1.5), abs=1e-9)   # 1.2247


def test_best_fit_recovers_known_yaw_and_shift():
    est_xy = curvy_path()
    gt_xy = est_xy @ rot2d(np.radians(30)).T + [200, 50]
    R, t = ev.align_best_fit(est_xy, gt_xy)
    assert np.allclose(R, rot2d(np.radians(30))) and np.allclose(t, [200, 50])
    assert ev.rmse(ev.errors_xy(ev.apply(R, t, est_xy), gt_xy)) == pytest.approx(0, abs=1e-9)


def test_best_fit_is_never_worse_than_first_pose():
    gt_xy = curvy_path()
    est_xy = gt_xy + np.random.default_rng(1).normal(0, 0.3, gt_xy.shape)
    est_xy[0] = gt_xy[0]                                     # noise only after the first pose
    est, gt = tum(range(len(gt_xy)), *est_xy.T), tum(range(len(gt_xy)), *gt_xy.T)
    best = ev.rmse(ev.errors_xy(ev.apply(*ev.align_best_fit(est_xy, gt_xy), est_xy), gt_xy))
    first = ev.rmse(ev.errors_xy(ev.apply(*ev.align_first_pose(est, gt), est_xy), gt_xy))
    assert best <= first


def test_associate_pairs_nearest_and_drops_far():
    gt_t = np.round(np.arange(0, 0.301, 0.01), 2)            # ground truth every 10 ms, 0 .. 0.30 s
    gt = tum(gt_t, gt_t * 10, np.zeros(len(gt_t)))
    est = tum([0.0, 0.1, 0.2, 0.33], [0, 1, 2, 3.3], np.zeros(4))   # 0.33 s: 30 ms past the last gt
    e, g = ev.associate(est, gt)
    assert np.allclose(e[:, 0], [0.0, 0.1, 0.2])
    assert np.allclose(g[:, 0], [0.0, 0.1, 0.2])


def test_associate_picks_the_closer_neighbour():
    gt = tum([0.0, 0.01], [0, 1], [0, 0])
    e, g = ev.associate(tum([0.0, 0.004, 0.008], [0, 0, 0], [0, 0, 0]), gt)
    assert np.allclose(g[:, 0], [0.0, 0.0, 0.01])           # 0.004 -> 0.0, 0.008 -> 0.01


def test_associate_too_few_matches():
    gt_t = np.arange(0, 1, 0.01)
    est = tum(gt_t[::10] + 5.0, gt_t[::10], gt_t[::10])      # every stamp 5 s off: wrong clock
    with pytest.raises(ValueError, match='max_dt'):
        ev.associate(est, tum(gt_t, gt_t, gt_t))


def test_end_to_end_corrected_ignores_ground_truth_gap():
    # the real loop ends 0.8 m from its start; the estimate ends 1.0 m from its start, same direction
    gt_xy = np.array([[0, 0], [50, 0], [50, 50], [0.8, 0]], float)
    est_xy = np.array([[0, 0], [50, 0], [50, 50], [1.0, 0]], float)
    e2e = ev.end_to_end(est_xy, gt_xy)
    assert e2e['paper'] == pytest.approx(1.0)
    assert e2e['corrected'] == pytest.approx(0.2)
    assert e2e['ground_truth_gap'] == pytest.approx(0.8)
