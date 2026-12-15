"""run_lio_sam records LIO-SAM's time per scan and CPU. Needs ROS sourced and lio_sam built."""
import shutil
import subprocess
import threading

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('lio_sam.msg')

from lio_sam.msg import CloudInfo  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.serialization import serialize_message  # noqa: E402

from ap1_mapping.map_generation import evaluate_run, run_lio_sam  # noqa: E402


def stamped(msg, sec, nanosec):
    msg.header.stamp.sec, msg.header.stamp.nanosec = sec, nanosec
    return msg


@pytest.fixture
def recorder():
    rclpy.init()
    node = run_lio_sam.TrajectoryRecorder()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def test_cloud_info_stamp_reads_the_header_from_raw_bytes():
    raw = serialize_message(stamped(CloudInfo(), 12, 345))
    assert run_lio_sam.cloud_info_stamp(raw) == '12.000000345'


def test_time_per_scan_pairs_the_scan_with_its_odometry(recorder, monkeypatch):
    clock = iter([100.0, 100.1, 100.15])
    monkeypatch.setattr(run_lio_sam.time, 'monotonic', lambda: next(clock))
    recorder.cloud_info_callback(serialize_message(stamped(CloudInfo(), 1, 0)))   # 100.0: skipped by LIO-SAM
    recorder.cloud_info_callback(serialize_message(stamped(CloudInfo(), 1, 5)))   # 100.1
    recorder.lio_callback(stamped(Odometry(), 1, 5))                              # 100.15: 50 ms later
    assert [stamp for stamp, _ in recorder.runtime_ms] == ['1.000000005']
    assert recorder.runtime_ms[0][1] == pytest.approx(50)


def test_sample_cpu_sees_only_lio_sam_processes(tmp_path):
    exe = tmp_path / 'lio_sam_mapOptimization'
    shutil.copy(shutil.which('sleep'), exe)
    child = subprocess.Popen([exe, '30'])
    samples, stop = [], threading.Event()
    thread = threading.Thread(target=run_lio_sam.sample_cpu, args=(samples, stop, 0.05))
    thread.start()
    try:
        stop.wait(0.5)
    finally:
        stop.set()
        thread.join()
        child.kill()
        child.wait()
    assert samples and {name for _, name, _, _ in samples} == {'lio_sam_mapOptimization'}
    assert all(cpu >= 0 and rss > 0 for _, _, cpu, rss in samples)


def test_csv_files_are_what_evaluate_run_reads(tmp_path):
    run_lio_sam.save_csv(tmp_path / 'runtime_ms.csv', run_lio_sam.RUNTIME_COLUMNS, [('1.000000005', 50.0)])
    run_lio_sam.save_csv(tmp_path / 'cpu.csv', run_lio_sam.CPU_COLUMNS, [(0.5, 'lio_sam_mapOptimization', 80.0, 200.0)])
    assert evaluate_run.runtime_stats(tmp_path / 'runtime_ms.csv')['mean'] == 50
    assert evaluate_run.cpu_stats(tmp_path / 'cpu.csv')['lio_sam_mapOptimization']['peak_rss_mb'] == 200
