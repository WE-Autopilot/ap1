"""map_bag.py input handling. Run from src/mapping: python3 -m pytest test"""
import importlib
import os
import pathlib

import pytest

from ap1_mapping.map_generation import map_bag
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
