"""可视化界面的数据整理（纯函数，不依赖 Qt / ROS，方便单元测试）。"""

from __future__ import annotations

import json
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from .stacking import STACK_TYPE_CODES, STACK_TYPE_NAMES

TYPE_LABELS = {1: '红立方', 2: '蓝立方', 3: '混色立方'}
TYPE_LABELS.update({code: STACK_TYPE_NAMES[kind].split('（')[0]
                    for kind, code in STACK_TYPE_CODES.items()})
STATUS_LABELS = {'ok': '支撑面正常', 'not_enough_depth': '深度不足',
                 'no_support_plane': '未找到支撑面', 'waiting': '等待数据'}
MATRIX_LABELS = {'ok': '底座矩阵正常', 'uncalibrated': '机械臂未标定', 'no_ground': '无有效地面',
                 'no_pose': '等待关节位姿', 'pose_out_of_sync': '位姿时间不匹配',
                 'invalid_stamp': '图像时间戳无效', 'frame_mismatch': '相机坐标系不匹配',
                 'no_objects': '暂无目标'}
DISCARD_LABELS = {'too_small': '太小', 'too_large': '过大',
                  'not_square': '非正方', 'size_mismatch': '尺寸',
                  'no_face': '无面片', 'sphere': '球形',
                  'low_confidence': '低置信', 'other': '其他'}
COLOR_LABELS = {'red': '红', 'blue': '蓝', 'mixed': '混色', 'unknown': '未知'}
TYPE_LEGEND = ('类型码：1/2/3 单立方 · 20 蓝红 · 21 红蓝 · 22 蓝蓝 · '
               '23 红红 · 24 红塔 · 25 蓝塔')


def parse_detections(text: str) -> Optional[Dict[str, Any]]:
    """解析 ``~/detections`` 的 JSON 字符串；坏数据返回 None。"""
    try:
        payload = json.loads(text)
    except (TypeError, ValueError):
        return None
    return payload if isinstance(payload, dict) else None


def summarize(payload: Optional[Dict[str, Any]]) -> str:
    """一行摘要：总数 / 形状 / 颜色。"""
    if not payload:
        return '暂无检测数据'
    counts = payload.get('counts', {}) or {}
    status = str(payload.get('status', 'waiting'))
    return (f"[{STATUS_LABELS.get(status, status)}] 总计 {counts.get('total', 0)} · "
            f"红 {counts.get('red', 0)} · 蓝 {counts.get('blue', 0)} · "
            f"混色 {counts.get('mixed', 0)}")


def detail_text(payload: Optional[Dict[str, Any]]) -> str:
    if not payload:
        return ''
    stats = payload.get('stats') or {}
    timings = [('support_ms', '地面拟合'), ('total_ms', '检测'), ('queue_ms', '排队'),
               ('local_ms', '本地总计')]
    parts = [f'{name} {stats[key]:.2f} ms' for key, name in timings if key in stats]
    parts.extend(f'{name} {stats[key]}' for key, name in
                 [('expired', '超时'), ('overwritten', '覆盖')] if key in stats)
    matrix_status = stats.get('matrix_status')
    if matrix_status:
        parts.insert(0, MATRIX_LABELS.get(matrix_status, matrix_status))
    discarded = {key: count for key, count in (stats.get('discarded') or {}).items() if count}
    if discarded:
        parts.append('丢弃 ' + ' / '.join(
            f'{DISCARD_LABELS.get(key, key)} {int(count)}'
            for key, count in discarded.items()))
    return ' · '.join(parts)


def stamp_text(payload: Optional[Dict[str, Any]]) -> str:
    """帧时间戳（相机时间域，不是 Unix 时间）：只用于确认数据在更新。"""
    if not payload:
        return '-'
    stamp = payload.get('stamp', {}) or {}
    sec = stamp.get('sec', 0)
    nanosec = stamp.get('nanosec', 0)
    if not sec and not nanosec:
        return '-'
    return f'{sec}.{nanosec // 1000000:03d}'


def table_rows(payload: Optional[Dict[str, Any]]) -> List[List[str]]:
    """检测 JSON -> 表格行：编号 / 形状 / 颜色 / 距离 / 边长 / 置信度。"""
    if not payload:
        return []
    rows: List[List[str]] = []
    for obj in payload.get('objects', []) or []:
        shape = str(obj.get('shape', 'unknown'))
        color = str(obj.get('color', 'unknown'))
        distance = float(obj.get('distance_m', 0.0) or 0.0)
        size = float(obj.get('cube_size_m', 0.0) or 0.0)
        confidence = float(obj.get('confidence', 0.0) or 0.0)
        rows.append([
            str(obj.get('id', len(rows))),
            TYPE_LABELS.get(STACK_TYPE_CODES.get(obj.get('stack', {}).get('type')), '立方'),
            COLOR_LABELS.get(color, '未知'),
            f'{distance:.2f}',
            f'{size:.3f}' if shape == 'cube' and size > 0 else '-',
            f'{confidence * 100:.0f}%',
        ])
    return rows


def type_label(code: int) -> str:
    return TYPE_LABELS.get(int(code), '未知')


def matrix_from_msg(msg: Any) -> Tuple[int, int, List[float]]:
    """从 ``Float64MultiArray`` 取出 (行, 列, 数据)，不 import ROS 消息类型。"""
    dims = list(getattr(getattr(msg, 'layout', None), 'dim', []) or [])
    rows = int(getattr(dims[0], 'size', 0)) if len(dims) > 0 else 0
    cols = int(getattr(dims[1], 'size', 0)) if len(dims) > 1 else 0
    data = [float(value) for value in (getattr(msg, 'data', []) or [])]
    if not dims:
        rows, cols = len(data) // 3, 3
    if cols != 3 or rows < 0 or rows * cols != len(data) or not np.isfinite(data).all():
        return 0, 3, []
    return rows, cols, data


def matrix_text(rows: int, cols: int, data: Sequence[float],
                angle_unit: str = 'rad', max_rows: int = 20) -> str:
    """把 N×3 矩阵排成等宽文本（按距离由近到远，行序即发布顺序）。"""
    unit = 'deg' if str(angle_unit).lower().startswith('deg') else 'rad'
    header = (f'物体矩阵 {rows} × {cols}（按 J1 水平距离升序）\n'
              f"{'类型码':<6}{'类型':<8}{'水平距离(m)':>9}{'方位角(' + unit + ')':>13}")
    if cols != 3 or rows <= 0 or not data:
        return f'物体矩阵 0 × {cols}\n（暂无目标或无有效底座坐标）'
    lines = [header]
    for index in range(min(rows, max_rows)):
        base = index * cols
        if base + cols > len(data):
            break
        code = int(round(data[base]))
        distance = data[base + 1]
        angle = data[base + 2]
        lines.append(f'{code:<6}{type_label(code):<8}{distance:>9.3f}{angle:>13.3f}')
    if rows > max_rows:
        lines.append(f'... 还有 {rows - max_rows} 行')
    return '\n'.join(lines)


def depth_to_bgr(image, min_m: float = 0.05, max_m: float = 3.0) -> np.ndarray:
    """把深度图转成伪彩色 BGR。

    * ``uint16`` 按毫米解释（RealSense ``16UC1``），``float32`` 按米解释；
    * 无效值（0 / NaN / inf）画成黑色；
    * 颜色范围由 ``[min_m, max_m]`` 线性映射到 JET 色表（近=暖色，远=冷色）。
    """
    arr = np.asarray(image)
    if arr.ndim != 2 or arr.size == 0:
        return np.zeros((2, 2, 3), dtype=np.uint8)
    if arr.dtype == np.uint16:
        meters = arr.astype(np.float32) * 0.001
    else:
        meters = arr.astype(np.float32, copy=False)
    invalid = ~np.isfinite(meters) | (meters <= 0.0)
    span = max(float(max_m) - float(min_m), 1e-6)
    scale = 255.0 / span
    gray = cv2.addWeighted(meters, -scale, meters, 0, float(max_m) * scale, dtype=cv2.CV_8U)
    bgr = cv2.applyColorMap(gray, cv2.COLORMAP_JET)
    bgr[invalid] = (0, 0, 0)
    return bgr
