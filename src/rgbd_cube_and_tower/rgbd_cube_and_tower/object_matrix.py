"""把检测结果压成一个「物体矩阵」话题。

矩阵是 ``N x 3`` 的 Float64：每一行 = ``[物体类型码, 距离(m), 角度]``，
话题类型是 ``std_msgs/Float64MultiArray``：

* ``layout.dim[0]`` = ``('objects', N, 3)`` —— 行数
* ``layout.dim[1]`` = ``('features', 3, 1)`` —— 列数
* ``data`` = N*3 个 double，行优先
* 行按**距离由近到远**排序（最近的目标在第一行）

角度定义
--------
在**机器人水平面**内（水平面的“上”取深度模式拟合出的支撑面法向，取不到时用相机 -Y），
以「右侧面正方向」为 0°：

* 0 rad  = 物体正好在右侧面正前方（沿右侧面外法线）
* +90°   = 物体在右前方（朝相机 +Z 方向）
* ±180°  = 物体在正后方
* -90°   = 物体在右后方 → 即左侧

`angle_reference_deg` 可以把基准方向绕竖直轴再转一个角度（比如相机装歪了，
或右侧面法线不等于相机 +X 时用）。符号：从基准方向朝“前方”转是正。
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
from std_msgs.msg import Float64MultiArray, MultiArrayDimension

from .detection import ColorClass, Detection, ShapeClass
from .stacking import STACK_TYPE_CODES

#: 相机装正时“上”就是 -Y（光学坐标系 Y 向下）
DEFAULT_UP = np.array([0.0, -1.0, 0.0])

#: 物体类型码（矩阵第一列）
TYPE_CODES: Dict[Tuple[ShapeClass, ColorClass], int] = {
    (ShapeClass.CUBE, ColorClass.RED): 1,
    (ShapeClass.CUBE, ColorClass.BLUE): 2,
    (ShapeClass.CUBE, ColorClass.MIXED): 3,
    (ShapeClass.SPHERE, ColorClass.RED): 4,
    (ShapeClass.SPHERE, ColorClass.BLUE): 5,
    (ShapeClass.SPHERE, ColorClass.MIXED): 6,
    (ShapeClass.CUBE, ColorClass.UNKNOWN): 7,
    (ShapeClass.SPHERE, ColorClass.UNKNOWN): 8,
}

#: 类型码 -> 名字（写进 JSON / 日志 / 文档）
TYPE_NAMES: Dict[int, str] = {
    0: 'unknown',
    1: 'red_cube',
    2: 'blue_cube',
    3: 'mixed_cube',
    4: 'red_sphere',
    5: 'blue_sphere',
    6: 'mixed_sphere',
    7: 'other_cube',
    8: 'other_sphere',
    20: 'stack_blue_red',
    21: 'stack_red_blue',
    22: 'stack_blue_blue',
    23: 'stack_red_red',
    24: 'tower_red',
    25: 'tower_blue',
}

#: 矩阵列含义
COLUMNS = ('type', 'distance_m', 'angle')


STACK_NAMES = {
    20: 'stack_blue_red', 21: 'stack_red_blue', 22: 'stack_blue_blue',
    23: 'stack_red_red', 24: 'tower_red', 25: 'tower_blue',
}


def object_type_code(detection: Detection) -> int:
    """映射成矩阵里的类型码：叠放优先，其次 (形状, 颜色)；认不出返回 0。"""
    if detection.stack_type:
        return STACK_TYPE_CODES.get(detection.stack_type, 0)
    return TYPE_CODES.get((detection.shape, detection.color), 0)


def _horizontal_basis(up: Optional[Sequence[float]]) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """返回 (up, right, forward) 三个正交单位向量。

    ``right`` 是相机 +X 在水平面上的投影（相机朝前安装时就是机器人右侧面法线），
    ``forward`` = up × right（相机 +Z 方向的水平投影）。
    """
    up_vector = DEFAULT_UP if up is None else np.asarray(up, dtype=float)
    norm = float(np.linalg.norm(up_vector))
    if norm < 1e-9:
        up_vector = DEFAULT_UP.copy()
    else:
        up_vector = up_vector / norm

    right = np.array([1.0, 0.0, 0.0])
    right = right - float(right @ up_vector) * up_vector
    if float(np.linalg.norm(right)) < 1e-6:      # 相机 +X 与 up 平行（极端情况）
        fallback = np.array([0.0, 0.0, 1.0])
        right = fallback - float(fallback @ up_vector) * up_vector
    right = right / float(np.linalg.norm(right))
    forward = np.cross(up_vector, right)
    return up_vector, right, forward


def object_bearing(centroid: Sequence[float],
                   up: Optional[Sequence[float]] = None,
                   reference_deg: float = 0.0) -> float:
    """物体相对「参考方向」的有符号水平夹角（弧度，范围 -π..π）。

    参考方向默认就是右侧面正方向（相机 +X）；``reference_deg`` 可再绕竖直轴旋转。
    """
    up_vector, right, forward = _horizontal_basis(up)
    phi = math.radians(float(reference_deg))
    reference = math.cos(phi) * right + math.sin(phi) * forward

    direction = np.asarray(centroid, dtype=float)
    direction = direction - float(direction @ up_vector) * up_vector
    norm = float(np.linalg.norm(direction))
    if norm < 1e-9:
        return 0.0
    direction = direction / norm
    x = float(reference @ direction)
    y = float(up_vector @ np.cross(reference, direction))
    return math.atan2(y, x)


def sort_by_distance(detections: Sequence[Detection]) -> List[Detection]:
    """按距离由近到远排序（距离相同保持原检测顺序）。"""
    return sorted(detections, key=lambda det: float(det.distance_m))


def matrix_rows(detections: Sequence[Detection],
                up: Optional[Sequence[float]] = None,
                reference_deg: float = 0.0,
                degrees: bool = False) -> List[Tuple[float, float, float]]:
    """返回 N 行 ``(类型码, 距离m, 角度)``，按距离由近到远。"""
    rows: List[Tuple[float, float, float]] = []
    for detection in sort_by_distance(detections):
        angle = object_bearing(detection.centroid_xyz, up, reference_deg)
        if degrees:
            angle = math.degrees(angle)
        rows.append((float(object_type_code(detection)),
                     float(detection.distance_m),
                     float(angle)))
    return rows


def build_object_matrix(detections: Sequence[Detection],
                        up: Optional[Sequence[float]] = None,
                        reference_deg: float = 0.0,
                        degrees: bool = False) -> Float64MultiArray:
    """构造 ``std_msgs/Float64MultiArray``：layout 给矩阵大小，data 是行优先矩阵。"""
    rows = matrix_rows(detections, up=up, reference_deg=reference_deg, degrees=degrees)

    message = Float64MultiArray()
    rows_dim = MultiArrayDimension()
    rows_dim.label = 'objects'
    rows_dim.size = len(rows)
    rows_dim.stride = len(rows) * len(COLUMNS)
    cols_dim = MultiArrayDimension()
    cols_dim.label = 'features'
    cols_dim.size = len(COLUMNS)
    cols_dim.stride = len(COLUMNS)
    message.layout.dim = [rows_dim, cols_dim]
    message.layout.data_offset = 0
    message.data = [value for row in rows for value in row]
    return message


def describe_matrix(detections: Sequence[Detection],
                    up: Optional[Sequence[float]] = None,
                    reference_deg: float = 0.0,
                    degrees: bool = False) -> Dict[str, Any]:
    """给日志/JSON 用的可读描述，和矩阵内容一一对应。"""
    rows = matrix_rows(detections, up=up, reference_deg=reference_deg, degrees=degrees)
    return {
        'rows': len(rows),
        'columns': list(COLUMNS),
        'angle_unit': 'deg' if degrees else 'rad',
        'objects': [
            {'type': int(row[0]), 'type_name': TYPE_NAMES.get(int(row[0]), 'unknown'),
             'distance_m': round(row[1], 3), 'angle': round(row[2], 4)}
            for row in rows
        ],
    }
