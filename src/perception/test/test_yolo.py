"""Pure-Python unit tests for the YOLO wrapper's pre/post-processing and ONNX shape handling.

Needs no ROS runtime, model file, or GPU; ROS node wiring is covered by test_yolo_node_unit.py.
"""
from types import SimpleNamespace

import numpy as np
import pytest

from ap1_perception.yolo import _yolo
from ap1_perception.yolo._yolo import YOLO


def bare_yolo(dynamic=False, classes=None, conf=0.25, iou=0.7, max_det=300,
              input_h=_yolo._IMGSZ, input_w=_yolo._IMGSZ):
    """A YOLO without an onnxruntime session, for testing its pure methods."""
    yolo = YOLO.__new__(YOLO)
    yolo.dynamic = dynamic
    yolo.input_h = input_h
    yolo.input_w = input_w
    yolo.classes = None if classes is None else np.asarray(classes)
    yolo.conf = conf
    yolo.iou = iou
    yolo.max_det = max_det
    return yolo


def test_greedy_nms_drops_overlap_keeps_disjoint():
    # Sorted by score. Boxes 0 and 1 overlap with IoU 0.81, box 2 is elsewhere
    boxes = np.array([[0, 0, 10, 10], [1, 1, 10, 10], [20, 20, 30, 30]], dtype=np.float32)
    assert _yolo._greedy_nms(boxes, iou_thresh=0.7).tolist() == [0, 2]
    assert _yolo._greedy_nms(boxes, iou_thresh=0.9).tolist() == [0, 1, 2]


def raw_predictions():
    """Raw model output rows: cx, cy, w, h, then one score per class (3 classes)."""
    return np.array([
        [50, 50, 20, 20, 0.90, 0.00, 0.00],  # class 0
        [51, 51, 20, 20, 0.80, 0.00, 0.00],  # class 0, overlaps the first: suppressed
        [50, 50, 20, 20, 0.00, 0.85, 0.00],  # class 1, same place: NMS is per class
        [90, 90, 10, 10, 0.10, 0.00, 0.00],  # below the confidence threshold
    ], dtype=np.float32)


def test_nms_per_class_and_confidence():
    boxes, scores, classes = bare_yolo()._nms(raw_predictions())
    assert classes.tolist() == [0, 1]
    assert scores.tolist() == pytest.approx([0.90, 0.85])
    np.testing.assert_allclose(boxes, [[40, 40, 60, 60], [40, 40, 60, 60]])


def test_nms_class_filter():
    _, _, classes = bare_yolo(classes=[1])._nms(raw_predictions())
    assert classes.tolist() == [1]


def test_preprocess_letterboxes_to_model_size():
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    img[..., 0] = 255  # blue, in OpenCV's BGR order
    blob, gain, pad = bare_yolo(dynamic=False)._preprocess(img)

    assert blob.shape == (1, 3, 640, 640)
    assert blob.dtype == np.float32
    assert gain == (1.0, 1.0)
    assert pad == (0, 80)  # 160 rows of padding, split top and bottom
    assert blob[0, :, 0, 0] == pytest.approx([114 / 255] * 3)  # padding colour
    assert blob[0, :, 320, 320].tolist() == [0.0, 0.0, 1.0]   # BGR -> RGB


def test_preprocess_dynamic_pads_to_stride_only():
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    blob, gain, pad = bare_yolo(dynamic=True)._preprocess(img)
    assert blob.shape == (1, 3, 480, 640)
    assert pad == (0, 0)


def test_preprocess_scales_down_large_frames():
    img = np.zeros((720, 1280, 3), dtype=np.uint8)
    blob, gain, pad = bare_yolo(dynamic=False)._preprocess(img)
    assert blob.shape == (1, 3, 640, 640)
    assert gain == (0.5, 0.5)
    assert pad == (0, 140)


def test_preprocess_rectangular_fixed_model_1080p():
    # Matches the AP1 architecture's 768x448 export on a 1920x1080 camera frame
    img = np.zeros((1080, 1920, 3), dtype=np.uint8)
    img[..., 0] = 255  # blue, in OpenCV's BGR order
    blob, gain, pad = bare_yolo(dynamic=False, input_h=448, input_w=768)._preprocess(img)

    assert blob.shape == (1, 3, 448, 768)
    assert gain == pytest.approx((0.4, 0.4))
    assert pad == (0, 8)  # 16 rows of padding, 8 top and 8 bottom
    assert blob[0, :, 0, 0] == pytest.approx([114 / 255] * 3)
    assert blob[0, :, 447, 0] == pytest.approx([114 / 255] * 3)
    assert blob[0, :, 224, 384].tolist() == [0.0, 0.0, 1.0]  # BGR -> RGB


def test_preprocess_rectangular_fixed_model_pads_sides():
    # 4:3 frame into 768x448: limited by height, so padding goes left and right
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    blob, gain, pad = bare_yolo(dynamic=False, input_h=448, input_w=768)._preprocess(img)

    assert blob.shape == (1, 3, 448, 768)
    assert pad[1] == 0
    assert pad[0] > 0


def test_forward_unscales_boxes_for_rectangular_model():
    class FakeSession:
        def run(self, _outputs, feeds):
            blob = next(iter(feeds.values()))
            assert blob.shape == (1, 3, 448, 768)
            # Box covering [40, 28, 120, 108] in 768x448 padded space
            # With pad=(0, 8) and gain=0.4 -> [100, 50, 300, 250] in 1920x1080 pixels
            return [np.array([[[40.0, 28.0, 120.0, 108.0, 0.9, 11.0]]], dtype=np.float32)]

    yolo = bare_yolo(dynamic=False, input_h=448, input_w=768)
    yolo.session = FakeSession()
    yolo.input_name = 'images'
    yolo.end2end = True

    boxes, scores, classes = yolo.forward(np.zeros((1080, 1920, 3), dtype=np.uint8))
    np.testing.assert_allclose(boxes, [[100.0, 50.0, 300.0, 250.0]])
    assert scores.tolist() == pytest.approx([0.9])
    assert classes.tolist() == [11.0]


def test_init_reads_fixed_shape_and_forwards_threads(monkeypatch):
    seen = {}

    class StubSession:
        def get_inputs(self):
            return [SimpleNamespace(name='images', shape=[1, 3, 448, 768])]

        def get_outputs(self):
            return [SimpleNamespace(shape=[1, 300, 6])]

    def fake_create_session(model_path, device, threads):
        seen.update(model_path=model_path, device=device, threads=threads)
        return StubSession()

    monkeypatch.setattr(_yolo, 'create_session', fake_create_session)
    yolo = YOLO('model.onnx', device='cpu', threads=2)

    assert seen == {'model_path': 'model.onnx', 'device': 'cpu', 'threads': 2}
    assert (yolo.input_h, yolo.input_w) == (448, 768)
    assert not yolo.dynamic
    assert yolo.end2end


def test_init_dynamic_shape_uses_default_imgsz(monkeypatch):
    class StubSession:
        def get_inputs(self):
            return [SimpleNamespace(name='images', shape=[1, 3, 'height', 'width'])]

        def get_outputs(self):
            return [SimpleNamespace(shape=[1, 84, 'anchors'])]

    monkeypatch.setattr(_yolo, 'create_session', lambda *_args: StubSession())
    yolo = YOLO('model.onnx')

    assert yolo.dynamic
    assert not yolo.end2end
    assert (yolo.input_h, yolo.input_w) == (_yolo._IMGSZ, _yolo._IMGSZ)
