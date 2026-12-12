"""run_lio_sam builds its ROS commands as plain argv lists and inherits the
sourced environment (no bash, no `source`). Needs ROS sourced (imports rclpy)."""
import pytest

pytest.importorskip('rclpy')
pytest.importorskip('nav_msgs')
pytest.importorskip('lio_sam.msg')

from ap1_mapping.map_generation import run_lio_sam  # noqa: E402


class Recorder:
    def __init__(self, result=None):
        self.calls, self.result = [], result

    def __call__(self, cmd, **kwargs):
        self.calls.append((cmd, kwargs))
        return self.result


class FakeProcess:
    pid = 12345


def test_launch_lio_sam_runs_ros2_launch_directly(monkeypatch, tmp_path):
    monkeypatch.setenv('DISPLAY', ':0')
    popen = Recorder(FakeProcess())
    monkeypatch.setattr(run_lio_sam.subprocess, 'Popen', popen)
    params, mounts = tmp_path / 'p.yaml', tmp_path / 'm.yaml'
    run_lio_sam.launch_lio_sam(params, 'ap1_mapping', 'lio_sam_carla.launch.py', tmp_path / 'out', mounts)
    cmd, kwargs = popen.calls[0]
    assert cmd == ['ros2', 'launch', 'ap1_mapping', 'lio_sam_carla.launch.py',
                   f'params_file:={params}', f'mounts_file:={mounts}']
    assert kwargs['start_new_session'] is True and 'cwd' not in kwargs


def test_launch_lio_sam_without_mounts(monkeypatch, tmp_path):
    popen = Recorder(FakeProcess())
    monkeypatch.setattr(run_lio_sam.subprocess, 'Popen', popen)
    run_lio_sam.launch_lio_sam(tmp_path / 'p.yaml', 'lio_sam', 'run.launch.py', tmp_path / 'out')
    assert not any(a.startswith('mounts_file:=') for a in popen.calls[0][0])


def test_save_map_passes_the_request_as_one_argument(monkeypatch, tmp_path):
    monkeypatch.setenv('HOME', str(tmp_path))      # LIO-SAM saves relative to HOME
    out = tmp_path / 'maps' / 'run' / 'results'

    class Done:
        returncode, stdout, stderr = 0, 'ok', ''

    def fake_run(cmd, **kwargs):
        fake_run.cmd = cmd
        (out / 'map').mkdir(parents=True)
        (out / 'map' / 'GlobalMap.pcd').write_text('x')   # what LIO-SAM would write
        return Done()
    monkeypatch.setattr(run_lio_sam.subprocess, 'run', fake_run)
    run_lio_sam.save_map(out)
    assert fake_run.cmd == ['ros2', 'service', 'call', '/lio_sam/save_map', 'lio_sam/srv/SaveMap',
                            "{resolution: 0.2, destination: '/maps/run/results/map'}"]


def test_launch_disables_rviz_without_a_display(monkeypatch, tmp_path):
    monkeypatch.delenv('DISPLAY', raising=False)
    popen = Recorder(FakeProcess())
    monkeypatch.setattr(run_lio_sam.subprocess, 'Popen', popen)
    run_lio_sam.launch_lio_sam(tmp_path / 'p.yaml', 'ap1_mapping', 'lio_sam_carla.launch.py', tmp_path / 'out')
    assert 'rviz:=false' in popen.calls[0][0]


def test_launch_keeps_rviz_with_a_display(monkeypatch, tmp_path):
    monkeypatch.setenv('DISPLAY', ':0')
    popen = Recorder(FakeProcess())
    monkeypatch.setattr(run_lio_sam.subprocess, 'Popen', popen)
    run_lio_sam.launch_lio_sam(tmp_path / 'p.yaml', 'ap1_mapping', 'lio_sam_carla.launch.py', tmp_path / 'out')
    assert not any(a.startswith('rviz:=') for a in popen.calls[0][0])
