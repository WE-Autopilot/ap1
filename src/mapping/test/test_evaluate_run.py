"""evaluate_run.py: the metrics, the report and the plots (no ROS, no CARLA)."""
import json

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


# ---------- the report ----------

def save_tum(path, rows):
    np.savetxt(path, rows, fmt='%.9f')


def fake_run(tmp_path):
    """A run folder like map_bag's: a 60 s loop, LIO-SAM's paths in their own frame with 1 cm noise.

    Returns its results/ folder.
    """
    results = tmp_path / 'results'
    results.mkdir()
    (tmp_path / 'run.log').write_text('== Map origin -> base_link at t=0 ==\n')
    t = np.arange(0, 60, 0.01)                               # ground truth every 10 ms
    a = 2 * np.pi * t / 60
    x, y = 200 + 30 * np.sin(a), 50 + 30 * (1 - np.cos(a))   # a circle, radius 30 m, starting along x
    gt = tum(t, x, y, yaw=a)
    save_tum(results / 'ground_truth_trajectory.tum', gt)
    rng = np.random.default_rng(0)
    for name, step in (('lio_sam_optimized_trajectory', 100), ('lio_sam_trajectory', 20)):
        rows = gt[::step]
        xy = (rows[:, 1:3] - [200, 50]) @ rot2d(np.radians(30)).T + rng.normal(0, 0.01, (len(rows), 2))
        save_tum(results / f'{name}.tum', tum(rows[:, 0], *xy.T, yaw=a[::step] + np.radians(30)))
    return results


def test_evaluate_writes_metrics_and_plots(tmp_path):
    results = fake_run(tmp_path)
    m = ev.evaluate(results)
    assert json.loads((results / 'eval/metrics.json').read_text()) == m
    for plot in ('overlay.png', 'error.png'):
        assert (results / 'eval' / plot).read_bytes().startswith(b'\x89PNG')
    assert m['matched'] == {'optimized': 60, 'live': 300}
    for path in ('optimized', 'live'):
        e = m['rmse_xy_m'][path]
        assert 0 < e['best_fit'] < 0.03                      # only the 1 cm noise is left
        assert e['best_fit'] <= e['first_pose'] and e['best_fit'] <= e['best_fit_max']
    assert m['end_to_end_m']['corrected'] < 0.1


def test_compare_keeps_both_placements():
    # LIO-SAM's heading is right for the first 10 m, then 5 degrees off: first pose keeps the start exact, best fit doesn't
    x = np.arange(0, 100.0)
    gt = tum(x, x, np.zeros(100))
    est = tum(x, x, np.where(x < 10, 0, (x - 10) * np.tan(np.radians(5))))
    c = ev.compare(est, gt)
    assert np.allclose(c['first_xy'][0], [0, 0]) and c['first_err'][-1] > 7
    assert c['best_err'][0] > 0.1 and c['best_err'].max() < c['first_err'].max()
    assert np.allclose(ev.errors_xy(c['first_xy'], c['gt_xy']), c['first_err'])


def test_split_by_heading():
    # 1 m too far in +x and 2 m in +y, for a car driving along x, then along y (after a left turn)
    miss = np.array([[1.0, 2.0], [1.0, 2.0]])
    forward, sideways = ev.split_by_heading(miss, np.array([0, np.pi / 2]))
    assert np.allclose(forward, [1, 2])
    assert np.allclose(sideways, [2, -1])                    # left is positive


def test_forward_and_sideways_add_up_to_the_rmse(tmp_path):
    e = ev.evaluate(fake_run(tmp_path))['rmse_xy_m']['live']
    assert e['best_fit_forward'] ** 2 + e['best_fit_sideways'] ** 2 == pytest.approx(e['best_fit'] ** 2)


def test_evaluate_without_ground_truth(tmp_path):
    results = fake_run(tmp_path)
    (results / 'ground_truth_trajectory.tum').unlink()
    with pytest.raises(SystemExit, match='no ground truth'):
        ev.evaluate(results)


def test_evaluate_without_lio_sam_path(tmp_path):
    results = fake_run(tmp_path)
    (results / 'lio_sam_optimized_trajectory.tum').write_text('')
    with pytest.raises(SystemExit, match='lio_sam_optimized_trajectory'):
        ev.evaluate(results)


def test_evaluate_without_live_trajectory(tmp_path):
    results = fake_run(tmp_path)
    (results / 'lio_sam_trajectory.tum').write_text('')
    m = ev.evaluate(results)
    assert m['matched']['live'] is None and m['rmse_xy_m']['live'] is None
    assert m['rmse_xy_m']['optimized']['best_fit'] < 0.03


def test_evaluate_run_without_timing_files(tmp_path):
    m = ev.evaluate(fake_run(tmp_path))
    assert m['runtime_ms'] is None and m['cpu'] is None


def test_main_refuses_a_run_mapped_before_base_link_anchoring(tmp_path, monkeypatch):
    results = fake_run(tmp_path)
    (tmp_path / 'run.log').write_text('== Summary ==\n')
    monkeypatch.setattr('sys.argv', ['evaluate_run', str(results)])
    with pytest.raises(SystemExit, match='map_bag'):
        ev.main()
    assert not (results / 'eval').exists()


def test_runtime_stats(tmp_path):
    p = tmp_path / 'runtime_ms.csv'
    assert ev.runtime_stats(p) is None
    p.write_text('stamp,ms\n')
    assert ev.runtime_stats(p) is None
    p.write_text('stamp,ms\n1.0,50\n1.1,60\n1.2,150\n')
    r = ev.runtime_stats(p)
    assert r['scans'] == 3 and r['max'] == 150 and r['over_budget'] == 1
    assert r['mean'] == pytest.approx(260 / 3) and r['p95'] == pytest.approx(141)


def test_cpu_stats(tmp_path):
    p = tmp_path / 'cpu.csv'
    assert ev.cpu_stats(p) is None
    p.write_text('t,node,cpu_percent,rss_mb\n'
                 '0.0,lio_sam_mapOptimization,80,200\n0.0,lio_sam_imageProjection,10,50\n'
                 '0.5,lio_sam_mapOptimization,100,260\n0.5,lio_sam_imageProjection,20,50\n')
    c = ev.cpu_stats(p)
    assert c['lio_sam_mapOptimization'] == {'mean_percent': 90, 'peak_percent': 100, 'peak_rss_mb': 260}
    assert c['lio_sam_imageProjection'] == {'mean_percent': 15, 'peak_percent': 20, 'peak_rss_mb': 50}
