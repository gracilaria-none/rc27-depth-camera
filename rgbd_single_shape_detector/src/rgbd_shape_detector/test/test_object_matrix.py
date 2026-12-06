"""物体矩阵话题的测试：类型码、距离排序、角度定义、消息 layout。"""

import math

import numpy as np
import pytest

from rgbd_shape_detector.detection import (ColorClass, Detection, ShapeClass)
from rgbd_shape_detector.object_matrix import (TYPE_NAMES, build_object_matrix,
                                               describe_matrix, matrix_rows,
                                               object_bearing,
                                               object_type_code)

UP = np.array([0.0, -1.0, 0.0])       # 相机装正时的“上”


def make_det(shape, color, xyz, distance=None) -> Detection:
    det = Detection(shape=shape, color=color,
                    centroid_xyz=np.asarray(xyz, dtype=float))
    det.distance_m = float(np.linalg.norm(xyz)) if distance is None else distance
    return det


# ================================================================ 类型码
@pytest.mark.parametrize('shape,color,code', [
    (ShapeClass.CUBE, ColorClass.RED, 1),
    (ShapeClass.CUBE, ColorClass.BLUE, 2),
    (ShapeClass.CUBE, ColorClass.MIXED, 3),
    (ShapeClass.SPHERE, ColorClass.RED, 4),
    (ShapeClass.SPHERE, ColorClass.BLUE, 5),
    (ShapeClass.SPHERE, ColorClass.MIXED, 6),
    (ShapeClass.CUBE, ColorClass.UNKNOWN, 7),
    (ShapeClass.SPHERE, ColorClass.UNKNOWN, 8),
    (ShapeClass.UNKNOWN, ColorClass.RED, 0),
    (ShapeClass.UNKNOWN, ColorClass.UNKNOWN, 0),
])
def test_object_type_code(shape, color, code):
    det = make_det(shape, color, (0.0, 0.0, 1.0))
    assert object_type_code(det) == code
    assert code in TYPE_NAMES


# ================================================================ 角度
def test_bearing_reference_directions():
    """0=右侧正前方，+90=右前方，±180=正后方，-90=右后方。"""
    def bearing(x, y, z):
        return math.degrees(object_bearing((x, y, z), UP))

    assert bearing(1.0, 0.0, 0.0) == pytest.approx(0.0, abs=1e-6)      # 正右
    assert bearing(0.0, 0.0, 1.0) == pytest.approx(90.0, abs=1e-6)     # 正前
    assert bearing(-1.0, 0.0, 0.0) == pytest.approx(180.0, abs=1e-6)   # 正左
    assert bearing(0.0, 0.0, -1.0) == pytest.approx(-90.0, abs=1e-6)   # 正后
    assert bearing(0.7071, 0.0, 0.7071) == pytest.approx(45.0, abs=1e-3)


def test_bearing_ignores_height():
    """角度只在水平面内算，物体高低不影响。"""
    flat = object_bearing((0.6, 0.0, 0.8), UP)
    high = object_bearing((0.6, 0.5, 0.8), UP)
    assert flat == pytest.approx(high, abs=1e-9)


def test_bearing_reference_rotation():
    """把基准方向转 90°（朝前），正前方的物体角度应变成 0。"""
    angle = object_bearing((0.0, 0.0, 1.0), UP, reference_deg=90.0)
    assert math.degrees(angle) == pytest.approx(0.0, abs=1e-6)


def test_bearing_uses_support_plane_up():
    """相机俯仰时用支撑面法向当“上”，角度仍然正确。"""
    tilt = math.radians(30.0)
    up = np.array([0.0, -math.cos(tilt), -math.sin(tilt)])   # 相机下俯 30°
    # 相机 +X 在水平面上仍是 (1,0,0)；物体沿相机 +X 放置
    angle = object_bearing((1.0, 0.0, 0.0), up)
    assert math.degrees(angle) == pytest.approx(0.0, abs=1e-6)


# ================================================================ 矩阵
def test_matrix_sorted_by_distance_and_layout():
    near = make_det(ShapeClass.CUBE, ColorClass.RED, (0.0, 0.0, 0.5))
    far = make_det(ShapeClass.SPHERE, ColorClass.BLUE, (0.0, 0.0, 2.0))
    mid = make_det(ShapeClass.CUBE, ColorClass.MIXED, (1.0, 0.0, 1.0))
    msg = build_object_matrix([far, mid, near], up=UP, degrees=True)

    # layout 给出矩阵大小
    assert [d.label for d in msg.layout.dim] == ['objects', 'features']
    assert [d.size for d in msg.layout.dim] == [3, 3]
    # ROS 约定：stride 是该维度的块大小（外层 = N*3，内层 = 3）
    assert [d.stride for d in msg.layout.dim] == [9, 3]
    assert msg.layout.data_offset == 0
    assert len(msg.data) == 9

    rows = np.asarray(msg.data).reshape(3, 3)
    distances = rows[:, 1]
    assert distances == pytest.approx([0.5, math.sqrt(2.0), 2.0])   # 由近到远
    # 每行 = [类型码, 距离, 角度]，角度单位由 degrees 控制
    assert rows[0, 0] == 1      # red cube
    assert rows[1, 0] == 3      # mixed cube
    assert rows[2, 0] == 5      # blue sphere
    assert rows[0, 2] == pytest.approx(90.0, abs=1e-6)   # 正前方 -> +90°
    assert rows[1, 2] == pytest.approx(45.0, abs=1e-6)   # 右前方 45°


def test_matrix_radians_by_default():
    det = make_det(ShapeClass.CUBE, ColorClass.RED, (0.0, 0.0, 1.0))
    msg = build_object_matrix([det], up=UP)
    assert msg.data[2] == pytest.approx(math.pi / 2.0, abs=1e-9)


def test_matrix_empty():
    msg = build_object_matrix([], up=UP)
    assert msg.layout.dim[0].size == 0
    assert msg.layout.dim[1].size == 3
    assert len(msg.data) == 0


def test_matrix_rows_matches_describe():
    dets = [make_det(ShapeClass.CUBE, ColorClass.RED, (0.0, 0.0, 0.5)),
            make_det(ShapeClass.SPHERE, ColorClass.BLUE, (0.0, 0.0, 2.0))]
    rows = matrix_rows(dets, up=UP, degrees=True)
    described = describe_matrix(dets, up=UP, degrees=True)
    assert described['rows'] == 2
    assert [obj['type'] for obj in described['objects']] == [int(r[0]) for r in rows]
    assert described['angle_unit'] == 'deg'


def test_empty_matrix_layout_strides():
    msg = build_object_matrix([])
    assert [d.size for d in msg.layout.dim] == [0, 3]
    assert [d.stride for d in msg.layout.dim] == [0, 3]
    assert list(msg.data) == []
