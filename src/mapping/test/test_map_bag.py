"""map_bag.py input handling. Run from src/mapping: python3 -m pytest test"""
import importlib
import os
import pathlib

import numpy as np
import pytest

from ap1_mapping.map_generation import map_bag
from ap1_mapping.simulation.common.carla_frames import quat_from_rpy, rot_matrix
from ap1_mapping.simulation.common import sensor_config

SRC = pathlib.Path(__file__).resolve().parents[1]   # src/mapping, the package source

METADATA = """rosbag2_bagfile_information:
  topics_with_message_count:
    - topic_metadata: {name: /sensing/lidar/pointcloud, type: sensor_msgs/msg/PointCloud2}
      message_count: 10
    - topic_metadata: {name: /ground_truth/odometry, type: nav_msgs/msg/Odometry}
      message_count: 100
"""


def make_bag(path, metadata=METADATA):
    path.mkdir(parents=True)
    (path / 'metadata.yaml').write_text(metadata)
    return path


def test_resolve_bag_by_path(tmp_path):
    bag = make_bag(tmp_path / 'somewhere' / 'x_filtered')
    assert map_bag.resolve_bag(str(bag), root=tmp_path / 'bags') == bag.resolve()


def test_resolve_bag_by_name_in_recordings_folder(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)          # so the name doesn't also resolve as a relative path
    root = tmp_path / 'bags'
    bag = make_bag(root / 'kart' / '2026-12-05_campus')
    assert map_bag.resolve_bag('kart/2026-12-05_campus', root=root) == bag.resolve()


def test_resolve_bag_missing(tmp_path):
    with pytest.raises(SystemExit, match='bag not found'):
        map_bag.resolve_bag('kart/nope', root=tmp_path)


def test_bag_topics_finds_ground_truth(tmp_path):
    topics = map_bag.bag_topics(make_bag(tmp_path / 'b'))
    assert map_bag.GROUND_TRUTH_TOPIC in topics
    assert '/sensing/lidar/pointcloud' in topics


def test_bag_topics_without_ground_truth(tmp_path):
    meta = METADATA.split('    - topic_metadata: {name: /ground_truth')[0]
    assert map_bag.GROUND_TRUTH_TOPIC not in map_bag.bag_topics(make_bag(tmp_path / 'b', meta))


def test_bag_without_metadata(tmp_path):
    (tmp_path / 'b').mkdir()
    with pytest.raises(SystemExit, match='metadata.yaml'):
        map_bag.bag_topics(tmp_path / 'b')


def test_lio_command_passes_mounts_and_ground_truth(tmp_path):
    cmd = map_bag.lio_command(tmp_path / 'bag', tmp_path / 'run', 0.5, ground_truth=True)
    assert cmd[1:3] == ['-m', 'ap1_mapping.map_generation.run_lio_sam']   # by module, not file path
    assert cmd[cmd.index('--mounts') + 1] == str(tmp_path / 'run' / 'mounts.yaml')
    assert '--ground-truth' in cmd
    assert '--ground-truth' not in map_bag.lio_command(tmp_path / 'bag', tmp_path / 'run', 0.5, False)


def test_shipped_mounts_files_are_valid():
    params = SRC / 'config' / 'lio_sam_carla.yaml'          # source copy; installed one needs ROS
    for mounts in (map_bag.DEFAULT_MOUNTS, SRC / 'config' / 'mounts_kart.yaml'):
        map_bag.check_inputs(params, mounts)   # exits on a bad file


def test_default_mounts_is_package_data():
    # found next to the code (works from source and installed), not via a src/ path
    assert map_bag.DEFAULT_MOUNTS == pathlib.Path(sensor_config.CONFIG_DIR) / 'mounts.yaml'
    assert map_bag.DEFAULT_MOUNTS.is_file()


def test_ctrl_c_exits_130_under_ros2_run(monkeypatch, tmp_path):
    # ros2 run calls main() directly (no __main__ block), so main() itself must turn Ctrl+C into 130
    monkeypatch.setattr(map_bag, 'share_dir', lambda: tmp_path)

    def interrupted(*args, **kwargs):
        raise KeyboardInterrupt
    monkeypatch.setattr(map_bag, 'resolve_bag', interrupted)
    with pytest.raises(SystemExit) as exit_:
        map_bag.main(['--bag', 'x'])
    assert exit_.value.code == 130


def test_map_carla_ctrl_c_exits_130(monkeypatch, tmp_path):
    from ap1_mapping.map_generation import map_carla
    monkeypatch.setattr(map_bag, 'share_dir', lambda: tmp_path)

    def interrupted(*args, **kwargs):
        raise KeyboardInterrupt
    monkeypatch.setattr(map_carla, 'check_inputs', interrupted)
    with pytest.raises(SystemExit) as exit_:
        map_carla.main(['--map', 'Town01'])
    assert exit_.value.code == 130


def test_maps_root_follows_ap1_maps(monkeypatch, tmp_path):
    monkeypatch.setenv('AP1_MAPS', str(tmp_path))
    try:
        assert importlib.reload(map_bag).MAPS_ROOT == tmp_path
    finally:
        monkeypatch.undo()          # the real AP1_MAPS back (the containers set one)
        importlib.reload(map_bag)


def test_maps_root_is_restored_after_the_override():
    # runs after the test above: the module must match the real environment again
    assert map_bag.MAPS_ROOT == pathlib.Path(os.environ['AP1_MAPS'])


def test_maps_root_needs_ap1_maps(monkeypatch):
    # no fallback folder: outside the images there's nowhere sensible to put maps
    monkeypatch.delenv('AP1_MAPS')
    try:
        with pytest.raises(SystemExit, match='AP1_MAPS'):
            importlib.reload(map_bag)
    finally:
        monkeypatch.undo()
        importlib.reload(map_bag)



def test_anchor_map_moves_map_to_base_link_at_start(tmp_path):
    def pose(xyz, rpy_deg):
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = rot_matrix(quat_from_rpy(*np.radians(rpy_deg))), xyz
        return T

    def move(T, pts):
        return pts @ T[:3, :3].T + T[:3, 3]

    res = tmp_path / 'results'
    (res / 'map').mkdir(parents=True)
    (tmp_path / 'mounts.yaml').write_text('lidar_link: {xyz: [0.3, 0.0, 2.5], rpy: [0.0, 1.0, 0.0]}\n')
    mount = pose([0.3, 0.0, 2.5], [0.0, 1.0, 0.0])
    base0, base1 = pose([10, 5, 1], [0.7, -0.5, 30]), pose([-3, 9, 1.4], [0.2, 0.3, 210])   # in the world
    map_world = np.linalg.inv(pose((base0 @ mount)[:3, 3], [0, 0, 30.2]))   # LIO-SAM: at the lidar, levelled
    (res / 'lio_sam_optimized_trajectory.tum').write_text(
        ''.join(f'{i} {map_bag.tum_fields(map_world @ b @ mount)}\n' for i, b in enumerate((base0, base1))))
    world_pts = np.array([[1.0, 2.0, 3.0], [-15.0, 4.0, 0.5], [7.0, -9.0, -1.0]])
    header = b'FIELDS x y z intensity\nDATA binary\n'
    cloud = np.hstack([move(map_world, world_pts), np.zeros((3, 1))]).astype('<f4')
    (res / 'map' / 'GlobalMap.pcd').write_bytes(header + cloud.tobytes())

    map_bag.anchor_map(tmp_path)
    pts = np.frombuffer((res / 'map' / 'GlobalMap.pcd').read_bytes(), '<f4', offset=len(header)).reshape(-1, 4)
    assert np.allclose(pts[:, :3], move(np.linalg.inv(base0), world_pts), atol=1e-4)
    rows = [map_bag.tum_pose(r.split()[1:]) for r in (res / 'lio_sam_optimized_trajectory.tum').read_text().splitlines()]
    assert np.allclose(rows[0], np.eye(4), atol=1e-6)                       # base_link, at the origin
    assert np.allclose(rows[1], np.linalg.inv(base0) @ base1, atol=1e-6)


@pytest.mark.parametrize('ground_truth', [True, False])
def test_map_run_evaluates_only_with_ground_truth(tmp_path, monkeypatch, ground_truth):
    calls = []
    monkeypatch.setattr(map_bag, 'run', lambda cmd: 0)                       # LIO-SAM "worked"
    monkeypatch.setattr(map_bag, 'wait_for_exit', lambda *args: None)
    monkeypatch.setattr(map_bag, 'anchor_map', lambda run_dir: calls.append('anchor') or np.eye(4))
    monkeypatch.setattr(map_bag, 'summarize', lambda results: None)
    monkeypatch.setattr(map_bag, 'evaluate', lambda results: calls.append(results), raising=False)
    map_bag.map_run(tmp_path, tmp_path / 'bag', 0.5, ground_truth)
    # after anchor_map, which turns LIO-SAM's paths into base_link poses
    assert calls == (['anchor', tmp_path / 'results'] if ground_truth else ['anchor'])
