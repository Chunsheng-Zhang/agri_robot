from types import SimpleNamespace

import numpy as np
import pytest

from agri_vision.rgbd import Frame
from agri_vision.yolo.inference.predict_rgbd import box_distance_m, clip_box, detect_and_measure


def test_yolo_distance_uses_foreground_pixels_in_detection_centre():
    depth = np.full((80, 100), 2400, dtype=np.uint16)
    depth[25:55, 35:65] = 1100
    depth[25:29, 35:65] = 0
    box = (25, 15, 75, 65)
    intrinsics = (200, 200, 49.5, 39.5)
    assert box_distance_m(depth, box, intrinsics) == pytest.approx(1.10, abs=0.005)
    depth[25:55, 35:65] = 0
    depth[38, 50] = 1100
    assert box_distance_m(depth, box, intrinsics) is None
    assert clip_box((5, 3, 2, 2), 100, 80) is None
    assert clip_box((-5.0, -2.0, 4.2, 8.3), 100, 80) == (0, 0, 5, 9)


def test_distance_is_radial_and_rejects_a_bimodal_depth_patch():
    depth = np.full((100, 100), 1000, dtype=np.uint16)
    box = (65, 35, 95, 65)
    assert box_distance_m(depth, box, (100, 100, 50, 50)) == pytest.approx(1.044, abs=0.006)
    depth[:, 80:] = 3000
    assert box_distance_m(depth, box, (100, 100, 50, 50)) is None


def test_detection_is_preserved_without_a_matching_depth_or_calibration():
    class Tensor:
        def __init__(self, values):
            self.values = values

        def cpu(self):
            return self

        def tolist(self):
            return self.values

    class Boxes:
        xyxy = Tensor([[20, 20, 60, 60]])
        conf = Tensor([0.8])
        cls = Tensor([0])

        def __len__(self):
            return 1

    model = SimpleNamespace(predict=lambda **_: [SimpleNamespace(boxes=Boxes(), names={0: 'people'})])
    args = SimpleNamespace(imgsz=640, conf=.25, device='cpu')
    layout = (80, 80, 'color_optical')
    color = Frame(0, 1, layout, np.zeros((80, 80, 3), dtype=np.uint8))
    depth = Frame(0, 1, layout, np.full((80, 80), 800, dtype=np.uint16))
    info = layout, (120, 120, 39.5, 39.5)
    assert detect_and_measure(model, color, depth, info, args)[0]['distance_m'] == pytest.approx(.8, abs=.01)
    assert detect_and_measure(model, color, depth, None, args)[0]['distance_m'] is None
    item = detect_and_measure(model, color, None, info, args)[0]
    assert item['class_name'] == 'people' and item['distance_m'] is None
