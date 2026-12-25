"""Tests for solo_amr_vision."""

import numpy as np

from solo_amr_vision.vision_utils import (
    Detection2DItem,
    localize_detection_3d,
    select_target_detections,
)


def test_target_selection_and_3d_localization():
    dets = [
        Detection2DItem('dummy', 0.99, 0, 0, 40, 40, track_id=1),
        Detection2DItem('rc_car', 0.85, 270, 190, 370, 290, track_id=2),
    ]
    filtered, primary, tid = select_target_detections(dets)
    assert len(filtered) == 1
    assert primary is not None and tid == 2

    K = np.array([[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]])
    depth = np.full((480, 640), 1000, dtype=np.uint16)  # 1.0m
    d3 = localize_detection_3d(primary, depth, K)
    assert d3 is not None
    assert abs(d3.z - 1.0) < 1e-4
    assert abs(d3.x) < 1e-4
    assert abs(d3.y) < 1e-4
