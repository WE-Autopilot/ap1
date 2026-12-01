"""Associate YOLO image boxes with non-ground LiDAR points in the vehicle frame.

Run with a sourced ROS 2 Jazzy environment: python3 -m ap1_perception.association_node
Use ROS topic remappings (-r) for a different camera or ground-filter publisher.
The default calibration topic belongs to the raw color stream used by yolo_node.
"""

from dataclasses import dataclass
from math import isfinite

import numpy as np
import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from image_geometry import PinholeCameraModel
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, PointCloud2
from sensor_msgs_py.point_cloud2 import dtype_from_fields
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import (
    Detection2DArray,
    Detection3D,
    Detection3DArray,
    ObjectHypothesisWithPose,
)

from .association import (
    AssociationMatch,
    FloatArray,
    box_select_points,
    validate_camera_projection,
)


DETECTIONS_TOPIC = 'ap1/perception/objects_2d'
CAMERA_INFO_TOPIC = 'camera/camera/color/camera_info'
# Provisional topic. Remap to #88's non-ground output. Its header frame is base_link.
NON_GROUND_TOPIC = '/base_link'
OBJECTS_TOPIC = '/ap1/perception/objects'

RAW_DISTORTION_LENGTHS = {'plumb_bob': (0, 4, 5), 'rational_polynomial': (0, 8), '': (0,)}
ORIENTATION_VARIANCE = 1e6  # LiDAR returns inside a pixel box do not establish object attitude.


@dataclass(frozen=True)
class CameraCalibration:
    """Geometry for one detector image stream, updated together from one CameraInfo."""

    optical_frame: str
    image_size: tuple[int, int]  # (width, height) in the detector's input pixels
    projection: FloatArray  # [K | 0] for raw pixels or P for rectified pixels
    rectification: FloatArray  # identity for raw pixels or R for rectified pixels
    distortion: FloatArray | None  # raw lens coefficients, None for rectified pixels


def _detector_image_size(message: CameraInfo) -> tuple[int, int]:
    """Return the image bounds after the camera driver applies its crop and binning."""
    roi = message.roi
    if any((roi.x_offset, roi.y_offset, roi.width, roi.height)):
        width, height = roi.width, roi.height
    else:
        # The driver uses an all-zero region of interest to select the full sensor.
        width, height = message.width, message.height
    if (
        width <= 0 or height <= 0
        or roi.x_offset + width > message.width
        or roi.y_offset + height > message.height
    ):
        raise ValueError('camera region of interest must fit within the calibrated image')

    # One output pixel covers binning_x by binning_y sensor pixels. ROS uses 0 for 1.
    return width // max(1, message.binning_x), height // max(1, message.binning_y)


class AssociationNode(Node):
    """Publish one Detection3DArray per calibrated, time-matched detection/cloud pair."""

    def __init__(self) -> None:
        super().__init__('camera_lidar_association')
        self.output_frame = self._startup_parameter(
            'output_frame', 'base_link', 'Frame of the filtered cloud and published objects.'
        )
        self.image_domain = self._startup_parameter(
            'image_domain', 'raw', 'Pixel coordinates used by YOLO: raw or rectified.'
        )
        self.min_points = self._positive_parameter(
            'min_points', 3, 'Minimum LiDAR returns inside a box (at least 1).'
        )
        self.min_depth_m = self._positive_parameter(
            'min_depth_m', 0.1, 'Minimum forward camera depth in metres (positive).'
        )
        queue_size = self._positive_parameter(
            'sync_queue_size', 10, 'Number of messages to buffer per input (at least 1).'
        )
        slop_s = self._positive_parameter(
            'sync_slop_s', 0.05, 'Maximum image/scan timestamp difference in seconds (positive).'
        )
        self.position_stddev_m = self._positive_parameter(
            'position_stddev_m', 0.1, 'Position standard deviation at zero range (metres, > 0).'
        )
        self.range_stddev_scale = self._startup_parameter(
            'range_stddev_scale', 0.01, 'Position standard deviation added per metre (>= 0).'
        )
        if not self.output_frame.strip():
            raise ValueError('output_frame must name the frame of the non-ground cloud')
        if self.image_domain not in ('raw', 'rectified'):
            raise ValueError('image_domain must be raw or rectified')
        if not isfinite(self.range_stddev_scale) or self.range_stddev_scale < 0:
            raise ValueError('range_stddev_scale must be finite and nonnegative')

        self.camera: CameraCalibration | None = None
        # The listener fills the buffer from /tf and /tf_static for lookup at scan time.
        self.tf_buffer = Buffer(node=self)
        self.listener = TransformListener(self.tf_buffer, self)
        object_qos = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE
        )
        self.output_pub = self.create_publisher(Detection3DArray, OBJECTS_TOPIC, object_qos)
        self.create_subscription(
            CameraInfo, CAMERA_INFO_TOPIC, self._on_camera_info, qos_profile_sensor_data
        )
        self.box_sub = Subscriber(
            self, Detection2DArray, DETECTIONS_TOPIC, qos_profile=qos_profile_sensor_data
        )
        self.cloud_sub = Subscriber(
            self, PointCloud2, NON_GROUND_TOPIC, qos_profile=qos_profile_sensor_data
        )
        self.sync = ApproximateTimeSynchronizer([self.box_sub, self.cloud_sub], queue_size, slop_s)
        self.sync.registerCallback(self._on_synchronized_inputs)

    def _startup_parameter(self, name, default, description):
        """Declare a typed, read-only ROS parameter with help visible to ros2 param describe."""
        descriptor = ParameterDescriptor(description=description, read_only=True)
        return self.declare_parameter(name, default, descriptor).value

    def _positive_parameter(self, name, default, description):
        """Reject invalid tuning values before subscribing to sensor data."""
        value = self._startup_parameter(name, default, description)
        if not isfinite(value) or value <= 0:
            raise ValueError(f'{name} must be finite and positive')
        return value

    def _on_camera_info(self, message: CameraInfo) -> None:
        """Cache the optical-frame-to-pixel model for the image YOLO actually receives.

        CameraInfo describes the lens and image geometry. tf2 supplies the separate
        transform from the vehicle to this optical frame when a cloud arrives.

        In optical coordinates, X points right, Y down and Z forward. With zero
        distortion, pixel u = fx * X/Z + cx and v = fy * Y/Z + cy. For example,
        with fx = fy = 400 and (cx, cy) = (160, 90), the point (1, 0.5, 10) m
        appears at (200, 110) pixels. The cloud callback applies the cached model.
        """
        try:
            if not message.header.frame_id:
                raise ValueError('CameraInfo must name the optical frame')
            if not all(isfinite(f) and f > 0 for f in (message.k[0], message.k[4])):
                raise ValueError('CameraInfo must have calibrated, positive focal lengths')
            image_size = _detector_image_size(message)

            # image_geometry adjusts focal lengths and the principal point for the ROI/binning.
            model = PinholeCameraModel()
            model.from_camera_info(message)
            if self.image_domain == 'raw':
                # K maps a lens-distorted ray to the raw image. The fourth column is zero
                # because the point will already be expressed at the camera's optical centre.
                projection = np.column_stack((model.intrinsic_matrix(), np.zeros(3)))
                rectification = np.eye(3)
                distortion = np.asarray(message.d, dtype=np.float64)
                allowed_lengths = RAW_DISTORTION_LENGTHS.get(message.distortion_model, ())
                if len(distortion) not in allowed_lengths:
                    raise ValueError(
                        f'raw model {message.distortion_model!r} with {len(distortion)} '
                        'distortion coefficients is unsupported'
                    )
            else:
                if message.roi.do_rectify:
                    raise ValueError('rectified ROI geometry is unavailable for do_rectify=True')
                # R rotates the optical ray onto the rectified axes. P maps it to pixels.
                # The detector image is already undistorted, so there is no lens correction.
                projection = model.projection_matrix()
                rectification = model.rotation_matrix()
                distortion = None
                if np.any(projection[:, 3]):
                    raise ValueError('v0 expects a monocular image without a stereo baseline')

            validate_camera_projection(
                projection, rectification_matrix=rectification, image_size=image_size,
                distortion_coeffs=distortion,
            )
            self.camera = CameraCalibration(
                optical_frame=message.header.frame_id,
                image_size=image_size,
                projection=projection,
                rectification=rectification,
                distortion=distortion,
            )
        except ValueError as error:
            # An invalid update may signal a camera change. Using the previous lens is unsafe.
            self.camera = None
            self.get_logger().warning(
                f'Invalid camera calibration: {error}', throttle_duration_sec=5.0
            )

    def _on_synchronized_inputs(
        self, detections: Detection2DArray, non_ground_cloud: PointCloud2
    ) -> None:
        """Project a synchronized scan into the camera and publish results at image time."""
        camera = self.camera
        if camera is None or detections.header.frame_id != camera.optical_frame:
            self.get_logger().warning(
                'Waiting for calibration matching the detection frame', throttle_duration_sec=5.0
            )
            return
        for header in (detections.header, non_ground_cloud.header):
            if header.stamp.sec == 0 and header.stamp.nanosec == 0:
                self.get_logger().warning(
                    'Missing acquisition timestamp', throttle_duration_sec=5.0
                )
                return
        try:
            camera_from_base = self._lookup_camera_transform(
                camera.optical_frame, non_ground_cloud.header.stamp
            )
            points_base = self._read_non_ground_points(non_ground_cloud)
            boxes_xyxy = self._extract_boxes(detections)
            matches = box_select_points(
                points_base, boxes_xyxy, camera_from_base, camera.projection,
                rectification_matrix=camera.rectification,
                image_size=camera.image_size,
                distortion_coeffs=camera.distortion,
                min_points=self.min_points,
                min_depth_m=self.min_depth_m,
            )
        except (ValueError, TransformException) as error:
            self.get_logger().warning(
                f'Association pair dropped: {error}', throttle_duration_sec=5.0
            )
            return
        # An empty array means a valid frame with no supported detections.
        self.output_pub.publish(self._build_objects_message(detections, matches))

    @staticmethod
    def _extract_boxes(detections: Detection2DArray) -> FloatArray:
        """Convert axis-aligned YOLO boxes to pixel edges, keeping one row per detection."""
        boxes = np.full((len(detections.detections), 4), np.nan)
        for index, detection in enumerate(detections.detections):
            box = detection.bbox
            if box.center.theta != 0 or box.size_x <= 0 or box.size_y <= 0:
                continue
            center = box.center.position
            half_width, half_height = box.size_x / 2, box.size_y / 2
            boxes[index] = (
                center.x - half_width, center.y - half_height,
                center.x + half_width, center.y + half_height,
            )
        return boxes

    def _read_non_ground_points(self, message: PointCloud2) -> FloatArray:
        """Decode finite XYZ in metres. The upstream ground filter supplies the point set."""
        if message.header.frame_id != self.output_frame:
            raise ValueError(
                f'expected cloud in {self.output_frame!r}, got {message.header.frame_id!r}'
            )
        if (
            message.row_step < message.width * message.point_step
            or len(message.data) != message.height * message.row_step
        ):
            raise ValueError('inconsistent PointCloud2 data length or row stride')
        try:
            dtype = dtype_from_fields(message.fields, point_step=message.point_step)
        except (AssertionError, KeyError, TypeError, ValueError) as error:
            raise ValueError('invalid PointCloud2 field layout') from error
        if not all(name in (dtype.names or ()) for name in ('x', 'y', 'z')):
            raise ValueError('PointCloud2 requires scalar x, y, z fields')
        # Organized clouds may pad each row and carry extra fields between coordinates.
        byte_order = '>' if message.is_bigendian else '<'
        records = np.ndarray(
            (message.height, message.width), dtype=dtype.newbyteorder(byte_order),
            buffer=message.data, strides=(message.row_step, message.point_step),
        )
        xyz = np.stack([records[name] for name in ('x', 'y', 'z')], axis=-1).reshape(-1, 3)
        return xyz[np.isfinite(xyz).all(axis=1)].astype(np.float64, copy=False)

    def _lookup_camera_transform(self, optical_frame: str, cloud_stamp: TimeMsg) -> FloatArray:
        """Build the optical-from-base rigid transform at acquisition time from tf2."""
        transform = self.tf_buffer.lookup_transform(
            optical_frame, self.output_frame, Time.from_msg(cloud_stamp)
        ).transform
        rotation = transform.rotation
        quaternion = np.array([rotation.x, rotation.y, rotation.z, rotation.w])
        norm = np.linalg.norm(quaternion)
        if not np.isfinite(norm) or norm < 1e-12:
            raise ValueError('invalid TF quaternion')
        x, y, z, w = quaternion / norm
        camera_from_base = np.eye(4)
        camera_from_base[:3, :3] = [
            [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
            [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
            [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
        ]
        translation = transform.translation
        camera_from_base[:3, 3] = (translation.x, translation.y, translation.z)
        return camera_from_base

    def _build_objects_message(
        self, source_detections: Detection2DArray, matches: list[AssociationMatch]
    ) -> Detection3DArray:
        """Join each measurement in the output frame to its original YOLO hypothesis."""
        objects = Detection3DArray()
        objects.header.stamp = source_detections.header.stamp
        objects.header.frame_id = self.output_frame
        for match in matches:
            source = source_detections.detections[match.detection_index]
            valid_hypotheses = (
                result.hypothesis for result in source.results
                if result.hypothesis.class_id and 0 <= result.hypothesis.score <= 1
            )
            best = max(valid_hypotheses, key=lambda hypothesis: hypothesis.score, default=None)
            if best is None:
                continue

            obj = Detection3D()
            obj.header = objects.header
            obj.id = source.id
            result = ObjectHypothesisWithPose()
            result.hypothesis.class_id = best.class_id
            result.hypothesis.score = best.score
            for pose in (result.pose.pose, obj.bbox.center):
                pose.position.x, pose.position.y, pose.position.z = map(float, match.position_xyz)
                pose.orientation.w = 1.0  # ROS initializes the other components to zero.
            obj.bbox.size.x, obj.bbox.size.y, obj.bbox.size.z = map(float, match.extent_xyz)
            result.pose.covariance = self._make_pose_covariance(match.position_xyz)
            obj.results.append(result)
            objects.detections.append(obj)
        return objects

    def _make_pose_covariance(self, position_base: FloatArray) -> list[float]:
        """Estimate position variance from range and mark all three rotations as unknown."""
        distance_m = np.linalg.norm(position_base)
        position_stddev = self.position_stddev_m + self.range_stddev_scale * distance_m
        # ROS PoseWithCovariance expects a row-major matrix in x, y, z, roll, pitch, yaw order.
        variances = [position_stddev**2] * 3 + [ORIENTATION_VARIANCE] * 3
        return np.diag(variances).ravel().tolist()

def main(args: list[str] | None = None) -> None:
    """Run the association node until ROS shuts down."""
    rclpy.init(args=args)
    node = None
    try:
        node = AssociationNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
