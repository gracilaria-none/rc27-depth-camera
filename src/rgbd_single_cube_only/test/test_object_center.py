"""物体中心估计（用可见面片 + 已知边长）的单元测试。"""

import numpy as np
import pytest

from rgbd_single_cube_only.detector_core import DetectorCore


def test_front_face_center_uses_known_size():
    """只看到一个前表面：中心在法向内侧 s/2 处。"""
    pts = np.array([[0.05, 0.02, 1.00],
                    [-0.04, 0.03, 1.01],
                    [0.02, -0.05, 0.99]])
    facets = [(np.array([0.0, 0.0, -1.0]), -1.0, 0.9)]
    center = DetectorCore._object_center(pts, facets, 0.35)
    assert center[2] == pytest.approx(1.0 + 0.175, abs=0.01)
    assert center[0] == pytest.approx(float(np.median(pts[:, 0])), abs=0.01)
    assert center[1] == pytest.approx(float(np.median(pts[:, 1])), abs=0.01)


def test_two_faces_center_shifts_along_both_normals():
    """看到前表面和左侧面：两个方向各内移 s/2，转角被正确考虑。"""
    pts = np.array([[0.30, 0.02, 1.00],
                    [0.28, 0.05, 1.01],
                    [0.32, -0.04, 0.99],
                    [0.15, 0.02, 1.10],
                    [0.15, -0.03, 1.12]])
    facets = [
        (np.array([0.0, 0.0, -1.0]), -1.00, 0.6),
        (np.array([-1.0, 0.0, 0.0]), -0.15, 0.3),
    ]
    center = DetectorCore._object_center(pts, facets, 0.35)
    assert center[0] == pytest.approx(0.15 + 0.175, abs=0.01)
    assert center[2] == pytest.approx(1.00 + 0.175, abs=0.01)


def test_duplicate_parallel_facets_are_collapsed():
    """同一个面被切成平行两片时只算一次，不会重复内移。"""
    pts = np.array([[0.0, 0.0, 1.0], [0.05, 0.05, 1.01]])
    facets = [
        (np.array([0.0, 0.0, -1.0]), -1.0, 0.5),
        (np.array([0.0, 0.0, -1.0]), -1.0, 0.2),
    ]
    center = DetectorCore._object_center(pts, facets, 0.35)
    assert center[2] == pytest.approx(1.175, abs=0.02)


def test_no_facets_or_unknown_size_falls_back_to_median():
    pts = np.array([[0.0, 0.0, 1.0], [0.1, 0.1, 1.1]])
    median = np.median(pts, axis=0)
    assert np.allclose(DetectorCore._object_center(pts, [], 0.35), median)
    facets = [(np.array([0.0, 0.0, -1.0]), -1.0, 1.0)]
    assert np.allclose(DetectorCore._object_center(pts, facets, 0.0), median)
