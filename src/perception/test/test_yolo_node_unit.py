"""In-process ROS 2 unit tests for YoloNode's parameters, QoS, and stamp-based rate cap.

Boots rclpy with a stub detector (no ONNX model or GPU); live end-to-end tests are in test/deploy/test_yolo_node.py.
"""
import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import Image

from ap1_perception import yolo_node


class FakeYOLO:
    """Stub YOLO detector recording init args and every forward() call."""

    def __init__(self, model_path, classes=None, device='auto', threads=4):
        self.model_path = model_path
        self.classes = classes
        self.device = device
        self.threads = threads
        self.provider = 'FakeProvider'
        self.conf = 0.25
        self.calls = 0

    def forward(self, _img):
        self.calls += 1
        return np.zeros((0, 4), dtype=np.float32), np.zeros((0,), dtype=np.float32), np.zeros((0,), dtype=np.float32)


@pytest.fixture
def ros_context():
    rclpy.init()
    try:
        yield
    finally:
        rclpy.try_shutdown()


def make_image_msg(sec: int, nanosec: int) -> Image:
    msg = Image()
    msg.header.stamp.sec = sec
    msg.header.stamp.nanosec = nanosec
    msg.header.frame_id = 'camera_color_optical_frame'
    msg.height = 4
    msg.width = 4
    msg.encoding = 'bgr8'
    msg.step = 12
    msg.data = bytes(4 * 4 * 3)
    return msg


def test_yolo_node_qos_params_and_rate_cap(ros_context, monkeypatch):
    monkeypatch.setattr(yolo_node, 'YOLO', FakeYOLO)
    published = []

    node = yolo_node.YoloNode(parameter_overrides=[
        Parameter('model_path', value='fake.onnx'),
        Parameter('device', value='cpu'),
        Parameter('image_topic', value='custom/front/image_raw'),
        Parameter('rate_hz', value=10.0),
        Parameter('threads', value=2),
    ])
    try:
        assert node._model.threads == 2
        assert node._model.device == 'cpu'

        # Check the image subscription uses the configured topic and depth-1 RELIABLE QoS
        image_subs = [s for s in node.subscriptions if s.topic_name.endswith('custom/front/image_raw')]
        assert len(image_subs) == 1
        qos = image_subs[0].qos_profile
        assert qos.depth == 1
        assert qos.reliability == ReliabilityPolicy.RELIABLE

        # Feed a 20 Hz sequence (0.00, 0.05, 0.10, 0.15 s): only 0.00 and 0.10 should run
        monkeypatch.setattr(node._pub, 'publish', published.append)
        for ns in (0, 50_000_000, 100_000_000, 150_000_000):
            node._image_callback(make_image_msg(1, ns))

        assert node._model.calls == 2
        assert [m.header.stamp.nanosec for m in published] == [0, 100_000_000]
    finally:
        node.destroy_node()


@pytest.mark.parametrize('rate_hz', [0.0, -5.0])
def test_yolo_node_rejects_non_positive_rate_hz(ros_context, monkeypatch, rate_hz):
    monkeypatch.setattr(yolo_node, 'YOLO', FakeYOLO)
    with pytest.raises(ValueError, match='rate_hz'):
        yolo_node.YoloNode(parameter_overrides=[
            Parameter('model_path', value='fake.onnx'),
            Parameter('rate_hz', value=rate_hz),
        ])
