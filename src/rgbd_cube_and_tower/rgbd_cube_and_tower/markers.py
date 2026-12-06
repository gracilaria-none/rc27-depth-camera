"""把检测结果转成 visualization_msgs/MarkerArray，方便在 RViz2 里看三维位置。"""

from __future__ import annotations

from typing import Sequence

import numpy as np
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

from .detection import ColorClass, Detection, ShapeClass

_RGBA = {
    ColorClass.RED: (0.92, 0.15, 0.18, 0.60),
    ColorClass.BLUE: (0.15, 0.35, 0.92, 0.60),
    ColorClass.MIXED: (0.72, 0.20, 0.66, 0.60),
    ColorClass.UNKNOWN: (0.75, 0.75, 0.75, 0.50),
}


def _quat_from_axis_z(normal: np.ndarray) -> tuple:
    """构造把 +Z 轴旋到 normal 的四元数 (x, y, z, w)。"""
    z = np.array([0.0, 0.0, 1.0])
    n = np.asarray(normal, dtype=float)
    norm = float(np.linalg.norm(n))
    if norm < 1e-9:
        return (0.0, 0.0, 0.0, 1.0)
    n = n / norm
    dot = float(np.clip(z @ n, -1.0, 1.0))
    if dot > 0.999999:
        return (0.0, 0.0, 0.0, 1.0)
    if dot < -0.999999:
        return (1.0, 0.0, 0.0, 0.0)
    axis = np.cross(z, n)
    axis /= np.linalg.norm(axis)
    angle = float(np.arccos(dot))
    s = float(np.sin(angle * 0.5))
    return (float(axis[0] * s), float(axis[1] * s),
            float(axis[2] * s), float(np.cos(angle * 0.5)))


def _point(xyz: Sequence[float]) -> Point:
    p = Point()
    p.x, p.y, p.z = float(xyz[0]), float(xyz[1]), float(xyz[2])
    return p


def build_markers(detections: Sequence[Detection], frame_id: str, stamp,
                  text_scale: float = 0.05) -> MarkerArray:
    """生成 MarkerArray：DELETEALL + 每个目标一个几何体 + 一个文字标签。"""
    arr = MarkerArray()

    clear = Marker()
    clear.header.frame_id = frame_id
    clear.header.stamp = stamp
    clear.action = Marker.DELETEALL
    arr.markers.append(clear)

    for det in detections:
        rgba = _RGBA.get(det.color, _RGBA[ColorClass.UNKNOWN])
        marker_id = 10 + det.index * 2

        m = Marker()
        m.header.frame_id = frame_id
        m.header.stamp = stamp
        m.ns = 'rgbd_cube_and_tower'
        m.id = marker_id
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b, m.color.a = rgba

        sphere = det.shape_result.sphere
        if det.shape == ShapeClass.SPHERE and sphere.valid and sphere.radius > 0.0:
            m.type = Marker.SPHERE
            m.pose.position = _point(sphere.center)
            d = 2.0 * float(sphere.radius)
            m.scale.x = m.scale.y = m.scale.z = d
        else:
            ext = np.asarray(det.extent, dtype=float)
            ext = np.where(np.isfinite(ext) & (ext > 1e-4), ext, 0.01)
            m.type = Marker.CUBE if det.shape != ShapeClass.SPHERE else Marker.SPHERE
            m.pose.position = _point(det.centroid_xyz)
            if det.shape == ShapeClass.SPHERE:
                m.scale.x = m.scale.y = m.scale.z = float(np.max(ext))
            else:
                normal = det.shape_result.plane.normal
                m.pose.orientation.x, m.pose.orientation.y, \
                    m.pose.orientation.z, m.pose.orientation.w = _quat_from_axis_z(normal)
                m.scale.x, m.scale.y, m.scale.z = (float(v) for v in ext)
        arr.markers.append(m)

        text = Marker()
        text.header.frame_id = frame_id
        text.header.stamp = stamp
        text.ns = 'labels'
        text.id = marker_id + 1
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.pose.position = _point(np.asarray(det.centroid_xyz)
                                    - np.array([0.0, float(np.max(det.extent)) * 0.5 + 0.03, 0.0]))
        text.pose.orientation.w = 1.0
        text.scale.z = text_scale
        text.color.r = text.color.g = text.color.b = 1.0
        text.color.a = 1.0
        text.text = (f'#{det.index} {det.shape.value}/{det.color.value} '
                     f'{det.distance_m:.2f}m')
        arr.markers.append(text)

    return arr
