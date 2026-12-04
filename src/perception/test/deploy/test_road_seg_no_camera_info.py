"""road_seg_node without CameraInfo: it still segments, and publishes no scaled camera info.

A separate file from test_road_seg_node.py because launch_testing launches the node once
per file: there it has already received camera info, which this test must not send.

The image is plain grey: only the class map's arrival and size are checked, not its contents.
The node listens on topics of its own, so no camera info from anything else can reach it.
"""
import time
import unittest

import numpy as np
import pytest
import rclpy
from cv_bridge import CvBridge
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_testing.actions import ReadyToTest
from perception_common import ROAD_SEG_MODEL_PATH, pick_device
from rclpy.node import Node as RclpyNode
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header

COLOR_TOPIC = 'no_info_test/color/image_raw'
INFO_TOPIC = 'no_info_test/color/camera_info'   # nothing is ever published here
CLASS_MAP_TOPIC = 'ap1/perception/road_seg/class_map'
SEG_INFO_TOPIC = 'ap1/perception/road_seg/camera_info'

WIDTH, HEIGHT = 1920, 1080      # camera resolution
MAP_W, MAP_H = 768, 432         # class map resolution
PUBLISH_HZ = 5.0
MESSAGES_NEEDED = 5
TIMEOUT = 60.0                  # s, for each wait
SETTLE = 1.0                    # s, extra spinning to catch a late camera_info message


@pytest.mark.launch_test
def generate_test_description():
    road_seg_node = Node(
        package='ap1_perception',
        executable='road_seg_node',
        output='screen',
        parameters=[{'model_path': str(ROAD_SEG_MODEL_PATH), 'device': pick_device(),
                     'image_topic': COLOR_TOPIC, 'camera_info_topic': INFO_TOPIC}],
    )
    return LaunchDescription([road_seg_node, ReadyToTest()])


class ImageOnlyFeeder(RclpyNode):
    """Publishes a grey image as a camera stream, with no CameraInfo, and records the outputs."""

    def __init__(self):
        super().__init__('road_seg_no_info_feeder')
        img = np.full((HEIGHT, WIDTH, 3), 128, dtype=np.uint8)
        self._image = CvBridge().cv2_to_imgmsg(img, encoding='bgr8')
        self.image_pub = self.create_publisher(Image, COLOR_TOPIC, 10)

        self.class_maps: list[Image] = []
        self.seg_infos: list[CameraInfo] = []
        self.create_subscription(Image, CLASS_MAP_TOPIC, self.class_maps.append, 10)
        self.create_subscription(CameraInfo, SEG_INFO_TOPIC, self.seg_infos.append, 10)

    def publish_frame(self):
        self._image.header = Header(frame_id='camera_color_optical_frame',
                                    stamp=self.get_clock().now().to_msg())
        self.image_pub.publish(self._image)


def spin_until(node, condition, timeout=TIMEOUT, period=0.1) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return True
        rclpy.spin_once(node, timeout_sec=period)
    return condition()


class TestRoadSegNoCameraInfo(unittest.TestCase):

    def test_segments_without_camera_info(self):
        rclpy.init()
        try:
            node = ImageOnlyFeeder()
            try:
                self.assertTrue(
                    spin_until(node, lambda: node.image_pub.get_subscription_count() > 0),
                    f'road_seg_node never subscribed to {COLOR_TOPIC}')
                node.create_timer(1.0 / PUBLISH_HZ, node.publish_frame)
                self.assertTrue(
                    spin_until(node, lambda: len(node.class_maps) >= MESSAGES_NEEDED),
                    f'got {len(node.class_maps)}/{MESSAGES_NEEDED} messages on {CLASS_MAP_TOPIC} '
                    f'without camera info')
                spin_until(node, lambda: False, timeout=SETTLE)
            finally:
                node.destroy_node()
        finally:
            rclpy.shutdown()

        for msg in node.class_maps:
            self.assertEqual((msg.width, msg.height, msg.encoding), (MAP_W, MAP_H, 'mono8'))
        self.assertEqual(node.seg_infos, [],
                         f'{SEG_INFO_TOPIC} was published although no camera info was received')
