"""Feeds made-up NDT scans to ndt_health_node and checks the status. Needs the built workspace:

    source install/setup.bash && python3 -m pytest src/localization/test/test_ndt_health.py
"""
import subprocess
import time

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('autoware_internal_debug_msgs')
from ament_index_python.packages import get_package_prefix  # noqa: E402
from autoware_internal_debug_msgs.msg import Float32Stamped, Int32Stamped  # noqa: E402
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus  # noqa: E402

OK, WARN, ERROR = DiagnosticStatus.OK, DiagnosticStatus.WARN, DiagnosticStatus.ERROR


class Harness:
    def __init__(self, node):
        self.node, self.stamp, self.received = node, 0, []
        node.create_subscription(
            DiagnosticArray, '/ap1/localization/health', self.received.append, 10)
        self.nvtl_pub = node.create_publisher(
            Float32Stamped, '/localization/ndt/nearest_voxel_transformation_likelihood', 10)
        self.iterations_pub = node.create_publisher(
            Int32Stamped, '/localization/ndt/iteration_num', 10)

    def latest(self, wait=0.35):
        """Level and key/values after waiting for a few more messages."""
        end = time.monotonic() + wait
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)
        status = self.received[-1].status[0]
        return status.level, {pair.key: pair.value for pair in status.values}

    def send(self, nvtl=None, iterations=None):
        """Publish one or both halves of the current scan."""
        for pub, msg, value in ((self.nvtl_pub, Float32Stamped(), nvtl),
                                (self.iterations_pub, Int32Stamped(), iterations)):
            if value is not None:
                msg.stamp.sec, msg.data = self.stamp, value
                pub.publish(msg)

    def scan(self, nvtl, iterations):
        self.stamp += 1
        self.send(nvtl, iterations)
        return self.latest()


@pytest.fixture
def health_process(monkeypatch):
    # Its own domain, so a running stack can't interfere.
    monkeypatch.setenv('ROS_DOMAIN_ID', '77')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    process = subprocess.Popen([
        f"{get_package_prefix('ap1_localization')}/lib/ap1_localization/ndt_health_node"])
    yield process
    process.terminate()
    process.wait(timeout=10)


@pytest.fixture
def health(health_process):
    rclpy.init()
    try:
        harness = Harness(rclpy.create_node('test_ndt_health'))
        end = time.monotonic() + 20
        while not (harness.received and harness.nvtl_pub.get_subscription_count()
                   and harness.iterations_pub.get_subscription_count()):
            assert time.monotonic() < end, 'no health messages'
            rclpy.spin_once(harness.node, timeout_sec=0.1)
        yield harness
        harness.node.destroy_node()
    finally:
        rclpy.shutdown()


def test_levels(health):
    assert health.latest()[0] == ERROR  # no scan yet
    steps = [
        (2.0, 5, ERROR), (3.1, 30, ERROR), (3.1, 4, OK),
        (2.0, 4, WARN), (3.1, 4, OK),
        (3.1, 30, WARN), (2.0, 5, WARN), (3.1, 4, OK),  # recovered before the third
        (2.0, 3, WARN), (3.1, 30, WARN), (float('nan'), 3, ERROR), (2.0, 3, ERROR),
        (2.81, 29, OK),
    ]
    for nvtl, iterations, expected in steps:
        level, values = health.scan(nvtl, iterations)
        assert level == expected, (nvtl, iterations)
        assert values['converged'] == ('true' if expected == OK else 'false')


def test_message_never_mixes_two_scans(health):
    health.scan(3.1, 4)
    health.stamp += 1
    health.send(nvtl=1.2)  # iterations not in yet
    level, values = health.latest()
    assert (level, float(values['nvtl']), values['iterations']) == (OK, pytest.approx(3.1), '4')
    health.send(iterations=7)
    level, values = health.latest()
    assert (level, float(values['nvtl']), values['iterations']) == (WARN, pytest.approx(1.2), '7')


def test_rate(health):
    health.latest()
    before = len(health.received)
    health.latest(wait=3.0)
    assert len(health.received) - before == pytest.approx(30, abs=3)
