"""The launch file's mounts YAML -> static_transform_publisher arguments.
Needs ROS sourced (the launch file imports launch_ros); skipped otherwise."""
import importlib.util
import math
import pathlib

import pytest

pytest.importorskip('launch_ros')
pytest.importorskip('ament_index_python')

LAUNCH = pathlib.Path(__file__).resolve().parents[1] / 'launch' / 'lio_sam_carla.launch.py'
spec = importlib.util.spec_from_file_location('lio_sam_carla_launch', LAUNCH)
launch = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launch)


def test_mount_args_converts_degrees_and_names_frames():
    args = launch.mount_args('lidar_link', {'xyz': [0.1, -0.2, 2.5], 'rpy': [0, 90, 180]})
    value = dict(zip(args[::2], args[1::2]))
    assert value['--frame-id'] == 'base_link' and value['--child-frame-id'] == 'lidar_link'
    assert float(value['--z']) == 2.5 and float(value['--y']) == -0.2
    assert math.isclose(float(value['--pitch']), math.pi / 2)
    assert math.isclose(float(value['--yaw']), math.pi)


def test_load_mounts_reads_shipped_files():
    mapping = LAUNCH.parents[1]
    for path in (mapping / 'ap1_mapping/simulation/config/mounts.yaml', mapping / 'config/mounts_kart.yaml'):
        mounts = launch.load_mounts(path)
        assert {'lidar_link', 'imu_link'} <= set(mounts)


@pytest.mark.parametrize('text', ['', 'lidar_link: {xyz: [0, 0], rpy: [0, 0, 0]}',
                                  'lidar_link: {xyz: [0, 0, 1]}', 'lidar_link: {xyz: [0, 0, a], rpy: [0, 0, 0]}'])
def test_load_mounts_rejects_bad_files(tmp_path, text):
    path = tmp_path / 'mounts.yaml'
    path.write_text(text)
    with pytest.raises(ValueError):
        launch.load_mounts(path)
