"""Associate non-ground LiDAR points with YOLO boxes and measure them in base_link.

Pixel coordinates select cloud rows. The original XYZ rows supply the median
position and the observed span along each vehicle axis, in metres.

For object depth, the legacy projection.box_select_points is deprecated in
favor of this module. Lane projection still uses helpers from projection.py.
"""

from typing import NamedTuple

import numpy as np
from numpy.typing import ArrayLike, NDArray

FloatArray = NDArray[np.float64]
IntArray = NDArray[np.int64]
BoolArray = NDArray[np.bool_]


class AssociationMatch(NamedTuple):
    """A YOLO box index and the base_link cloud rows supporting its measurement."""

    detection_index: int
    point_indices: IntArray
    position_xyz: FloatArray
    extent_xyz: FloatArray


def _rows(values: ArrayLike, width: int, *, require_samples: bool = False) -> FloatArray:
    """Check the number of coordinates per row, including for empty arrays."""
    rows = np.asarray(values, dtype=np.float64)
    if rows.ndim != 2 or rows.shape[1] != width:
        raise ValueError(f'expected an (N, {width}) array, got {rows.shape}')
    if require_samples and (len(rows) == 0 or not np.isfinite(rows).all()):
        raise ValueError('statistics require at least one point and all finite coordinates')
    return rows


def _rotation(matrix: ArrayLike) -> FloatArray:
    """Validate a proper rotation, allowing for rounding of calibration values."""
    rotation = np.asarray(matrix, dtype=np.float64)
    if (
        rotation.shape != (3, 3)
        or not np.isfinite(rotation).all()
        or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5)
        or not np.isclose(np.linalg.det(rotation), 1, atol=1e-5)
    ):
        raise ValueError('expected a finite, right-handed orthonormal 3x3 rotation')
    return rotation


def transform_points(
    points_xyz: FloatArray, transform_target_from_source: FloatArray
) -> FloatArray:
    """Rotate and translate XYZ rows in metres, preserving their cloud indices."""
    points = _rows(points_xyz, 3)
    transform = np.asarray(transform_target_from_source, dtype=np.float64)
    if (
        transform.shape != (4, 4)
        or not np.isfinite(transform).all()
        or not np.allclose(transform[3], [0, 0, 0, 1])
    ):
        raise ValueError('expected a finite homogeneous rigid transform')
    rotation = _rotation(transform[:3, :3])
    translation = transform[:3, 3]
    # Invalid returns keep their row numbers until the visibility check.
    with np.errstate(invalid='ignore', over='ignore'):
        return points @ rotation.T + translation


def _distort_normalized(xy: FloatArray, coefficients: FloatArray) -> FloatArray:
    """Map ideal camera rays (X/Z, Y/Z) onto the raw image's distorted rays."""
    # A shorter distortion model omits higher-order radial coefficients.
    k1, k2, p1, p2, k3, k4, k5, k6 = np.pad(coefficients, (0, 8 - len(coefficients)))
    x, y = xy.T
    radius_sq = x * x + y * y
    numerator = 1 + radius_sq * (k1 + radius_sq * (k2 + radius_sq * k3))
    denominator = 1 + radius_sq * (k4 + radius_sq * (k5 + radius_sq * k6))
    radial_scale = numerator / denominator
    tangent_x = 2 * p1 * x * y + p2 * (radius_sq + 2 * x * x)
    tangent_y = p1 * (radius_sq + 2 * y * y) + 2 * p2 * x * y
    return np.column_stack((x * radial_scale + tangent_x, y * radial_scale + tangent_y))


def validate_camera_projection(
    projection_matrix: FloatArray,
    *,
    rectification_matrix: FloatArray,
    image_size: tuple[int, int],
    distortion_coeffs: FloatArray | None = None,
) -> None:
    """Raise ValueError if the camera model cannot project onto the detector image."""
    projection = np.asarray(projection_matrix, dtype=np.float64)
    rectification = _rotation(rectification_matrix)
    width, height = image_size
    if not all(isinstance(size, (int, np.integer)) and size > 0 for size in (width, height)):
        raise ValueError('image width and height must be positive integers')
    if (
        projection.shape != (3, 4)
        or not np.isfinite(projection).all()
        or min(projection[0, 0], projection[1, 1]) <= 0
        or not np.allclose(projection[2], [0, 0, 1, 0])
    ):
        raise ValueError('expected a finite 3x4 pinhole projection with positive focal lengths')
    if distortion_coeffs is not None:
        if not np.allclose(rectification, np.eye(3)) or np.any(projection[:, 3]):
            raise ValueError('raw pixel projection requires identity R and [K|0]')
        coefficients = np.asarray(distortion_coeffs, dtype=np.float64)
        if coefficients.size not in (0, 4, 5, 8) or not np.isfinite(coefficients).all():
            raise ValueError('expected 0, 4, 5 or 8 finite raw distortion coefficients')


def pointcloud_to_pixel(
    points_camera: FloatArray,
    projection_matrix: FloatArray,
    *,
    rectification_matrix: FloatArray,
    image_size: tuple[int, int],
    min_depth_m: float = 0.1,
    distortion_coeffs: FloatArray | None = None,
) -> tuple[FloatArray, IntArray]:
    """Return visible (u, v) pixels and their original optical-frame cloud indices.

    For rectified images, apply CameraInfo.R and P. For raw images, pass the
    distortion coefficients (possibly empty), the identity rotation and [K|0].
    image_size is (width, height) of the image used for the published pixel boxes.
    """
    camera = _rows(points_camera, 3)
    projection = np.asarray(projection_matrix, dtype=np.float64)
    rectification = np.asarray(rectification_matrix, dtype=np.float64)
    validate_camera_projection(
        projection,
        rectification_matrix=rectification,
        image_size=image_size,
        distortion_coeffs=distortion_coeffs,
    )
    if not np.isfinite(min_depth_m) or min_depth_m <= 0:
        raise ValueError('min_depth_m must be finite and positive')

    in_front = np.isfinite(camera).all(axis=1) & (camera[:, 2] > min_depth_m)
    cloud_indices = np.flatnonzero(in_front)
    points = camera[cloud_indices]
    with np.errstate(over='ignore', divide='ignore', invalid='ignore'):
        if distortion_coeffs is None:
            rectified = points @ rectification.T
            # P maps (X, Y, Z, 1) to (u*Z, v*Z, Z) in the rectified image.
            homogeneous = rectified @ projection[:, :3].T + projection[:, 3]
            rectified_in_front = np.isfinite(homogeneous).all(axis=1) & (
                homogeneous[:, 2] > min_depth_m
            )
            homogeneous = homogeneous[rectified_in_front]
            cloud_indices = cloud_indices[rectified_in_front]
            pixels = homogeneous[:, :2] / homogeneous[:, 2:3]
        else:
            normalized_xy = points[:, :2] / points[:, 2:3]
            coefficients = np.asarray(distortion_coeffs, dtype=np.float64).reshape(-1)
            if coefficients.size:
                normalized_xy = _distort_normalized(normalized_xy, coefficients)
            # K scales rays by focal length and shifts them to the principal point.
            pixels = normalized_xy @ projection[:2, :2].T + projection[:2, 2]

    u, v = pixels.T
    width, height = image_size
    visible = (0 <= u) & (u < width) & (0 <= v) & (v < height)
    return pixels[visible], cloud_indices[visible]


def check_box(coords: FloatArray, box: FloatArray) -> BoolArray:
    """Include the left and top box edges and exclude the right and bottom edges."""
    pixels = _rows(coords, 2)
    bounds = np.asarray(box, dtype=np.float64)
    if bounds.shape != (4,):
        raise ValueError('expected an xyxy box')
    if not np.isfinite(bounds).all():
        return np.zeros(len(pixels), dtype=bool)
    x, y = pixels.T
    left, top, right, bottom = bounds
    return (left <= x) & (x < right) & (top <= y) & (y < bottom)


def get_centroid(points: FloatArray) -> FloatArray:
    """Return the coordinate-wise median XYZ of the selected base_link points."""
    return np.median(_rows(points, 3, require_samples=True), axis=0)


def get_point_extent(points: FloatArray) -> FloatArray:
    """Observed min-to-max span in metres along each base_link axis."""
    return np.ptp(_rows(points, 3, require_samples=True), axis=0)


def box_select_points(
    points_base: FloatArray,
    boxes_xyxy: FloatArray,
    transform_camera_from_base: FloatArray,
    projection_matrix: FloatArray,
    *,
    rectification_matrix: FloatArray,
    image_size: tuple[int, int],
    min_points: int = 3,
    min_depth_m: float = 0.1,
    distortion_coeffs: FloatArray | None = None,
) -> list[AssociationMatch]:
    """Return measurements for boxes with at least min_points, in detection order.

    Overlapping boxes may share points. Extents describe the visible returns
    along the base_link axes. Occluded surfaces are not estimated.
    """
    if not isinstance(min_points, (int, np.integer)) or min_points < 1:
        raise ValueError('min_points must be a positive integer')
    base_xyz = _rows(points_base, 3)
    boxes = _rows(boxes_xyxy, 4)
    camera_xyz = transform_points(base_xyz, transform_camera_from_base)
    pixels, cloud_indices = pointcloud_to_pixel(
        camera_xyz,
        projection_matrix,
        rectification_matrix=rectification_matrix,
        image_size=image_size,
        min_depth_m=min_depth_m,
        distortion_coeffs=distortion_coeffs,
    )
    matches = []
    for detection_index, box in enumerate(boxes):
        selected_indices = cloud_indices[check_box(pixels, box)]
        if len(selected_indices) < min_points:
            continue
        selected_xyz = base_xyz[selected_indices]
        matches.append(
            AssociationMatch(
                detection_index=detection_index,
                point_indices=selected_indices,
                position_xyz=get_centroid(selected_xyz),
                extent_xyz=get_point_extent(selected_xyz),
            )
        )
    return matches
