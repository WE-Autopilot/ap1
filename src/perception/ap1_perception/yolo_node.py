"""Object detection ROS 2 node (model = YOLO26).

Detects objects on each camera frame as it arrives, at most rate_hz frames per second
of camera time (frames stamped sooner are skipped), and publishes:
- PUBLISH_TOPIC: vision_msgs/Detection2DArray, pixel boxes in the original image's
  coordinates with the camera image's header (stamp = capture time, frame_id = camera
  optical frame). An empty array means the frame was processed with no detections.

Every STATS_PERIOD seconds it logs, at DEBUG level (run with
`--ros-args --log-level debug` to see it), where the time goes and where frames go missing.
"""
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from ap1_msgs.msg import ObjectClass
from cv_bridge import CvBridge
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from .frame_pacing import STATS_PERIOD, FrameStats, should_process
from .yolo import YOLO


COLOR_TOPIC = "camera/camera/color/image_raw"

# 2D boxes in image pixels (#116); the association node (#90) turns them into
# 3D objects on ap1/perception/objects
PUBLISH_TOPIC = "ap1/perception/objects_2d"

YOLO_MODEL_FILE = "yolo26n.onnx"
# YOLO (COCO) class id -> our ObjectClass
MODEL_CLASSES = {
    0: ObjectClass.PEDESTRIAN,  # person
    2: ObjectClass.VEHICLE,     # car
    3: ObjectClass.VEHICLE,     # motorcycle
    5: ObjectClass.VEHICLE,     # bus
    7: ObjectClass.VEHICLE,     # truck
    11: ObjectClass.SIGN_STOP,  # stop sign
}


def default_yolo_model() -> str:
    """Path to the YOLO model installed with the package: <ap1_perception share>/models."""
    return str(Path(get_package_share_directory("ap1_perception")) / "models" / YOLO_MODEL_FILE)


class YoloNode(Node):
    def __init__(self):
        super().__init__('ap1_perception_yolo')

        self._bridge = CvBridge()
        self._last_processed: float | None = None  # camera stamp (s) of the last detected frame
        self._stats = FrameStats()

        # Startup-only parameters: changing these needs a node restart (not a rebuild).
        # model_path defaults to the model installed with the package, so
        # full_system.launch.py can start this node without overriding it.
        model_path = self._declare('model_path', default_yolo_model(),
                                   'YOLO .onnx model; defaults to the one installed with the package', True)
        device = self._declare('device', 'auto', "'auto', 'cuda' or 'cpu'", True)
        image_topic = self._declare('image_topic', COLOR_TOPIC, 'Camera image to run object detection on', True)
        rate_hz = self._declare('rate_hz', 10.0, 'Max detection rate; frames arriving sooner are skipped', True)
        threads = self._declare('threads', 4, 'CPU threads onnxruntime uses for inference', True)
        if rate_hz <= 0:
            raise ValueError(f'rate_hz must be positive, got {rate_hz}')
        if threads < 1:
            raise ValueError(f'threads must be >= 1, got {threads}')
        self._min_period = 1.0 / rate_hz

        # Tuning parameter: can also be changed live with `ros2 param set`.
        self._declare('conf_threshold', 0.25, 'Min detection confidence, 0-1')

        # Detected classes are fixed by MODEL_CLASSES, not a parameter
        self._model = YOLO(model_path=model_path, classes=list(MODEL_CLASSES), device=device, threads=threads)
        self._apply_tuning()
        self.add_on_set_parameters_callback(self._validate_parameters)
        self.add_post_set_parameters_callback(lambda _params: self._apply_tuning())
        self.get_logger().info(
            f"YOLO loaded from {model_path}, running on {self._model.provider} "
            f"(conf={self._model.conf}, classes={list(MODEL_CLASSES.values())}), "
            f"listening on {image_topic}."
        )

        self._pub = self.create_publisher(Detection2DArray, PUBLISH_TOPIC, 10)

        # Depth 1: while a frame is being processed, keep only the newest waiting frame,
        # never a backlog of stale ones. Reliable, not best effort: an image is hundreds of
        # packets, and best effort drops the whole image when any one of them is lost
        # (on the KITTI bag in Docker that lost over half the frames). A best-effort
        # publisher still works with this: delivery then falls back to best effort.
        image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, image_topic, self._image_callback, image_qos)

        self.create_timer(STATS_PERIOD, self._log_stats)

    def _declare(self, name, default, description, read_only=False):
        """Declare a parameter and return its value."""
        descriptor = ParameterDescriptor(description=description, read_only=read_only)
        return self.declare_parameter(name, default, descriptor).value

    def _validate_parameters(self, params) -> SetParametersResult:
        """Reject out-of-range values before they reach the model."""
        for p in params:
            if p.name == 'conf_threshold' and not 0.0 <= p.value <= 1.0:
                return SetParametersResult(successful=False, reason='conf_threshold must be in [0, 1]')
        return SetParametersResult(successful=True)

    def _apply_tuning(self) -> None:
        """Copy the current tuning parameters onto the model."""
        self._model.conf = self.get_parameter('conf_threshold').value

    def _image_callback(self, color_msg: Image) -> None:
        start = time.perf_counter()
        stamp = color_msg.header.stamp.sec + color_msg.header.stamp.nanosec * 1e-9
        self._stats.record_received(stamp)

        if should_process(stamp, self._last_processed, self._min_period):
            self._last_processed = stamp
            self._process(color_msg)
        else:
            self._stats.record_skipped()
        self._stats.add_busy(time.perf_counter() - start)

    def _process(self, color_msg: Image) -> None:
        # Always publish, with the source image's header (stamp and camera
        # frame): an empty array means nothing was detected in this frame.
        t0 = time.perf_counter()
        # YOLO expects bgr encoding not rgb
        color = self._bridge.imgmsg_to_cv2(color_msg, desired_encoding='bgr8')
        t1 = time.perf_counter()
        boxes, scores, classes = self._model.forward(color)
        t2 = time.perf_counter()

        out = Detection2DArray()
        out.header = color_msg.header
        for box, score, cls in zip(boxes, scores, classes):
            out.detections.append(self._detection(box, score, cls, out.header))
        self._pub.publish(out)
        t3 = time.perf_counter()

        self._stats.record_processed({
            'convert': t1 - t0,
            'model': t2 - t1,
            'publish': t3 - t2,
        })

    def _log_stats(self) -> None:
        """Log the last period's frame counts, step times and busy share, then reset them."""
        line = self._stats.format_and_reset(('convert', 'model', 'publish'))
        if line is not None:
            self.get_logger().debug(line)

    def _detection(self, box, score, cls, header) -> Detection2D:
        """One Detection2D from an xyxy pixel box."""
        x1, y1, x2, y2 = (float(v) for v in box)
        det = Detection2D()
        det.header = header
        det.id = ''  # not tracked yet
        det.bbox.center.position.x = (x1 + x2) / 2
        det.bbox.center.position.y = (y1 + y2) / 2
        det.bbox.size_x = x2 - x1
        det.bbox.size_y = y2 - y1

        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id = MODEL_CLASSES[int(cls)]
        hyp.hypothesis.score = float(score)
        det.results.append(hyp)
        return det


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = YoloNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl-C, or launch stopping the node: exit without a traceback
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
