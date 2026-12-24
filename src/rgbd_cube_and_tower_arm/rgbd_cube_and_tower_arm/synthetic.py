"""用针孔射线与地面、箱体求交，给离线对比和 ROS 回放生成同一组 RGB-D 帧。"""

from dataclasses import dataclass
from math import cos, sin

import numpy as np

from .camera import Camera


@dataclass(frozen=True)
class Box:
    x: float
    z: float
    size: float
    color: str
    bottom: float = 0.0


PALETTE = {'red': (223, 34, 34), 'blue': (50, 0, 255), 'gray': (125, 125, 125)}


def scene(kind, x=0.0, z=1.95, offset=0.0):
    """x、z 为最下层几何中心。双色块以较高半部的颜色命名。"""
    if kind in ('mixed', 'red', 'blue'):
        return [Box(x, z, 0.20 if kind == 'mixed' else 0.35,
                    'blue/red' if kind == 'mixed' else kind)]
    lower, upper = kind.split('-')
    tower = upper == 'tower'
    boxes = [Box(x, z, 0.35, 'red' if tower else lower),
             Box(x + offset, z, 0.35, 'blue' if tower else upper, 0.35)]
    if tower:
        boxes.append(Box(x + offset, z, 0.20,
                         'blue/red' if lower == 'red' else 'red/blue', 0.70))
    return boxes


def pose(phase):
    """光学系到场地的旋转及光心，场地坐标 Y 向下，地面 Y=0。"""
    eye = np.array([0.17 * sin(phase), -1.0 + 0.06 * sin(phase * 2),
                    0.10 * cos(phase)], np.float32)
    pitch = 0.30 + 0.09 * sin(phase)
    yaw = 0.07 * cos(phase)
    roll = 0.08 * sin(phase * 2)
    cp, sp, cy, sy = cos(pitch), sin(pitch), cos(yaw), sin(yaw)
    cr, sr = cos(roll), sin(roll)
    rotation = np.array([[cy, -sy*sp, sy*cp], [0, cp, sp], [-sy, -cy*sp, cy*cp]],
                        np.float32) @ np.array([[cr, -sr, 0], [sr, cr, 0], [0, 0, 1]], np.float32)
    return eye, rotation


def render(boxes, phase=0.0, camera=Camera(), noise_mm=0.0, holes=0.0, seed=42):
    """返回 RGB8 和浮点米深度。以毫米量化，模拟视野外深度无效。"""
    eye, rotation = pose(phase)
    x = (np.arange(camera.width, dtype=np.float32) - camera.cx) / camera.fx
    y = (np.arange(camera.height, dtype=np.float32) - camera.cy) / camera.fy
    dx, dy, dz = [a*x + b*y[:, None] + c for a, b, c in rotation]
    depth = np.full(dx.shape, np.inf, np.float32)
    np.divide(-eye[1], dy, out=depth, where=dy > 0)
    # 地面保留红蓝色干扰。用场地坐标绘制 0.5 m 网格，方便观察相机运动。
    rgb = np.full((*depth.shape, 3), (44, 49, 58), np.uint8)
    z_floor = np.minimum(depth, 4.)
    floor_x, floor_z = eye[0] + dx*z_floor, eye[2] + dz*z_floor
    floor = depth < 4.
    rgb[floor] = (125, 57, 57)
    rgb[floor & (floor_x < 0)] = (42, 57, 125)
    grid = (np.abs(floor_x*2 - np.rint(floor_x*2)) < 0.01) | (
        np.abs(floor_z*2 - np.rint(floor_z*2)) < 0.01)
    rgb[floor & grid] += 30
    for box in boxes:
        half = box.size / 2
        center = (box.x, -box.bottom - half, box.z)
        near, far = 0.0, depth
        for d, coord, origin in zip((dx, dy, dz), center, eye):
            with np.errstate(divide='ignore', invalid='ignore'):
                a, b = (coord - half - origin) / d, (coord + half - origin) / d
            near = np.maximum(near, np.minimum(a, b))
            far = np.minimum(far, np.maximum(a, b))
        visible = (near <= far) & (near < depth)
        depth[visible] = near[visible]
        colors = box.color.split('/')
        rgb[visible] = PALETTE[colors[0]]
        if len(colors) == 2:
            upper = visible & (eye[1] + dy * near < center[1])
            rgb[upper] = PALETTE[colors[1]]
        # Shade by the visible face. All faces retain the same HSV hue range.
        top = visible & (np.abs(eye[1] + dy*near - (center[1]-half)) < 1e-5)
        side = visible & (np.abs(np.abs(eye[0] + dx*near - center[0]) - half) < 1e-5)
        rgb[top] = 0.72 * rgb[top] + 70
        rgb[side] = 0.70 * rgb[side]
    depth[depth > 3.0] = 0
    rng = np.random.default_rng(seed)
    if noise_mm:
        depth += rng.normal(0, noise_mm * 0.001, depth.shape).astype(np.float32) * (depth > 0)
    if holes:
        depth[rng.random(depth.shape) < holes] = 0
    return rgb, np.rint(depth * 1000).astype(np.float32) * np.float32(0.001)


def base_pose(phase):
    """Simulation ground truth. Base X is field Z, Y is -X, Z is -Y."""
    eye, rotation = pose(phase)
    axes = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
    return axes @ rotation, axes @ eye
