"""合成 RGB-D 场景渲染器（纯 numpy，无 ROS 依赖）。

用途
----
1. 没有实物时自测整套算法：`benchmark_synthetic` 用它批量生成已知答案的场景。
2. `scene_simulator` 节点用它发布假的 color/depth/camera_info 话题，
   配合 :ref:`demo_sim.launch.py` 可以在没有物体的情况下看整条链路。

渲染内容：相机光心在原点，光轴 +Z（光学坐标系）。
支持球体、任意姿态长方体（正方体）、地面，带 z-buffer 遮挡、深度噪声、丢点。
"""

from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from .geometry import CameraIntrinsics

BASE_RGB: Dict[str, Tuple[int, int, int]] = {
    'red': (210, 35, 45),
    'blue': (35, 65, 205),
    'mixed': (150, 50, 125),   # 仅用于单色预览；mixed 会按局部 x 拆成红/蓝
}
BACKGROUND_RGB = (38, 40, 44)
GROUND_RGB = (92, 92, 96)
LIGHT_DIR = np.array([-0.35, -0.55, -0.95], dtype=float)
LIGHT_DIR = LIGHT_DIR / np.linalg.norm(LIGHT_DIR)


def rpy_to_matrix(rpy: Sequence[float]) -> np.ndarray:
    """RPY（弧度）-> 旋转矩阵，采用 ZYX：R = Rz(yaw) @ Ry(pitch) @ Rx(roll)。"""
    roll, pitch, yaw = (float(rpy[0]), float(rpy[1]), float(rpy[2]))
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=float)
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=float)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=float)
    return rz @ ry @ rx


@dataclass
class SceneObject:
    shape: str                                  # 'cube' | 'sphere'
    color: str                                  # 'red' | 'blue' | 'mixed'
    xyz: Tuple[float, float, float]
    size: float                                 # 边长（cube）或直径（sphere）
    rpy: Tuple[float, float, float] = (0.0, 0.0, 0.0)

    def __post_init__(self) -> None:
        if self.shape not in ('cube', 'sphere'):
            raise ValueError(f'未知形状 {self.shape!r}，只能是 cube / sphere')
        if self.color not in ('red', 'blue', 'mixed'):
            raise ValueError(f'未知颜色 {self.color!r}，只能是 red / blue / mixed')
        if self.size <= 0.0:
            raise ValueError('size 必须 > 0')
        self.xyz = (float(self.xyz[0]), float(self.xyz[1]), float(self.xyz[2]))
        self.rpy = (float(self.rpy[0]), float(self.rpy[1]), float(self.rpy[2]))

    @classmethod
    def from_dict(cls, d: dict) -> 'SceneObject':
        return cls(shape=str(d['shape']), color=str(d['color']),
                   xyz=tuple(d['xyz']), size=float(d['size']),
                   rpy=tuple(d.get('rpy', (0.0, 0.0, 0.0))))

    def to_dict(self) -> dict:
        return {'shape': self.shape, 'color': self.color,
                'xyz': list(self.xyz), 'size': self.size, 'rpy': list(self.rpy)}


@dataclass
class Scene:
    objects: List[SceneObject] = field(default_factory=list)
    ground: bool = True
    ground_y: float = 0.18
    background_rgb: Tuple[int, int, int] = BACKGROUND_RGB

    @classmethod
    def from_dict(cls, d: dict) -> 'Scene':
        return cls(objects=[SceneObject.from_dict(o) for o in d.get('objects', [])],
                   ground=bool(d.get('ground', True)),
                   ground_y=float(d.get('ground_y', 0.18)))

    @classmethod
    def from_json(cls, text: str) -> 'Scene':
        return cls.from_dict(json.loads(text))

    def rest_on_ground(self) -> 'Scene':
        """把所有物体移动到「刚好放在地面 y=ground_y 上」。"""
        if not self.ground:
            return self
        out = []
        for o in self.objects:
            half = 0.5 * o.size
            out.append(SceneObject(o.shape, o.color,
                                   (o.xyz[0], self.ground_y - half, o.xyz[2]),
                                   o.size, o.rpy))
        self.objects = out
        return self

    def to_dict(self) -> dict:
        return {'objects': [o.to_dict() for o in self.objects],
                'ground': self.ground, 'ground_y': self.ground_y}


def default_scene() -> Scene:
    """演示用默认场景：红正方体、蓝球、红蓝双色正方体、红球。"""
    return Scene(objects=[
        # 立方体绕相机 Y 轴转（相当于在桌面上转了个角度），能看到两个面
        SceneObject('cube', 'red', (-0.14, 0.155, 0.55), 0.050, (0.0, 0.42, 0.10)),
        SceneObject('sphere', 'blue', (0.00, 0.155, 0.60), 0.050),
        SceneObject('cube', 'mixed', (0.15, 0.150, 0.70), 0.060, (-0.05, 0.62, 0.0)),
        SceneObject('sphere', 'red', (0.05, 0.1575, 0.95), 0.045),
    ])


def scene_from_json_or_default(text: Optional[str]) -> Scene:
    """接受 JSON 字符串或 **JSON 文件路径**；空值用默认场景。"""
    if not text or not text.strip() or text.strip() in ('{}', '[]'):
        return default_scene()
    value = text.strip()
    if not value.startswith('{') and os.path.isfile(value):
        with open(value, 'r', encoding='utf-8') as handle:
            value = handle.read()
    return Scene.from_json(value)


# ======================================================================== 渲染
def _ray_dirs(intr: CameraIntrinsics) -> np.ndarray:
    """每像素射线方向（z 分量为 1，因此 t == 深度 z）。"""
    u = np.arange(intr.width, dtype=np.float64)
    v = np.arange(intr.height, dtype=np.float64)
    dx = (u - intr.cx) / intr.fx
    dy = (v - intr.cy) / intr.fy
    return np.stack(np.broadcast_arrays(dx[None, :], dy[:, None],
                                        np.ones((intr.height, intr.width))), axis=-1)


def _intersect_sphere(dirs: np.ndarray, center: np.ndarray, radius: float) -> np.ndarray:
    a = np.einsum('ijk,ijk->ij', dirs, dirs)
    b = -2.0 * np.einsum('ijk,k->ij', dirs, center)
    c0 = float(center @ center) - radius * radius
    disc = b * b - 4.0 * a * c0
    t = np.full(disc.shape, np.inf)
    hit = disc > 0.0
    if np.any(hit):
        sq = np.sqrt(disc[hit])
        t1 = (-b[hit] - sq) / (2.0 * a[hit])
        t2 = (-b[hit] + sq) / (2.0 * a[hit])
        near = np.where(t1 > 1e-9, t1, t2)
        t[hit] = np.where(near > 1e-9, near, np.inf)
    return t


def _intersect_box(dirs: np.ndarray, center: np.ndarray, half: float,
                   rot: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """返回 (t, 世界法向)，未命中 t=inf。"""
    rt = rot.T
    o_local = -rt @ center                                # (3,)
    d_local = np.einsum('ij,uvj->uvi', rt, dirs)          # (h, w, 3)

    lo = np.full(dirs.shape[:2], -np.inf)
    hi = np.full(dirs.shape[:2], np.inf)
    parallel_bad = np.zeros(dirs.shape[:2], dtype=bool)
    for ax in range(3):
        o = float(o_local[ax])
        d = d_local[..., ax]
        with np.errstate(divide='ignore', invalid='ignore'):
            t1 = (-half - o) / d
            t2 = (half - o) / d
        par = np.abs(d) < 1e-12
        outside = np.abs(o) > half
        lo_ax = np.where(par, np.where(outside, np.inf, -np.inf), np.minimum(t1, t2))
        hi_ax = np.where(par, np.where(outside, -np.inf, np.inf), np.maximum(t1, t2))
        lo = np.maximum(lo, lo_ax)
        hi = np.minimum(hi, hi_ax)
        parallel_bad |= par & outside

    t = np.full(dirs.shape[:2], np.inf)
    valid = (lo <= hi) & (hi > 1e-9) & ~parallel_bad
    t_enter = np.where(valid, lo, np.inf)
    positive = t_enter > 1e-9
    t = np.where(positive, t_enter, np.inf)

    # 命中点的局部坐标 -> 面法向
    hit = np.isfinite(t)
    normal = np.zeros(dirs.shape[:2] + (3,))
    if np.any(hit):
        p_local = o_local[None, :] + t[hit][:, None] * d_local[hit]
        axis = np.argmax(np.abs(p_local), axis=1)
        sign = np.sign(p_local[np.arange(len(axis)), axis])
        n_local = np.zeros_like(p_local)
        n_local[np.arange(len(axis)), axis] = sign
        normal[hit] = n_local @ rot.T
    return t, normal


def _shade(base_rgb: Tuple[int, int, int], normals: np.ndarray) -> np.ndarray:
    diff = np.clip(normals @ LIGHT_DIR, 0.0, 1.0)
    intensity = 0.45 + 0.55 * diff
    base = np.asarray(base_rgb, dtype=np.float64) / 255.0
    return np.clip(base[None, None, :] * intensity[..., None], 0.0, 1.0)


def render_scene(
    scene: Scene,
    intr: CameraIntrinsics,
    noise_std_mm: float = 2.0,
    dropout: float = 0.01,
    seed: int = 0,
    color_noise: float = 4.0,
) -> Tuple[np.ndarray, np.ndarray]:
    """渲染一帧，返回 (rgb uint8 HxWx3, depth uint16 mm HxW)。0 表示无效深度。"""
    rng = np.random.default_rng(seed)
    h, w = intr.height, intr.width
    dirs = _ray_dirs(intr)

    depth = np.full((h, w), np.inf)
    rgb = np.empty((h, w, 3), dtype=np.float64)
    rgb[:] = np.asarray(scene.background_rgb, dtype=np.float64) / 255.0

    # ---- 地面 ----
    if scene.ground:
        dy = dirs[..., 1]
        with np.errstate(divide='ignore', invalid='ignore'):
            t_ground = scene.ground_y / dy
        hit = (dy > 1e-6) & (t_ground > 1e-9)
        t_ground = np.where(hit, t_ground, np.inf)
        ground_n = np.array([0.0, -1.0, 0.0])
        shade = _shade(GROUND_RGB, np.broadcast_to(ground_n, (h, w, 3)))
        # 地面加一点棋盘纹理，更像真实桌面
        t_safe = np.where(hit, t_ground, 0.0)
        px = dirs[..., 0] * t_safe
        pz = t_safe
        checker = (np.floor(px / 0.06) + np.floor(pz / 0.06)) % 2.0
        shade = shade * np.where(checker[..., None] > 0.5, 1.08, 0.82)
        better = hit & (t_ground < depth)
        depth = np.where(better, t_ground, depth)
        rgb = np.where(better[..., None], np.clip(shade, 0, 1), rgb)

    # ---- 物体 ----
    for obj in scene.objects:
        center = np.asarray(obj.xyz, dtype=float)
        if obj.shape == 'sphere':
            radius = obj.size * 0.5
            t = _intersect_sphere(dirs, center, radius)
            hit = np.isfinite(t)
            normals = np.zeros((h, w, 3))
            if np.any(hit):
                hit_pts = dirs[hit] * t[hit][:, None]
                normals[hit] = (hit_pts - center) / radius
            base = BASE_RGB[obj.color]
        else:
            rot = rpy_to_matrix(obj.rpy)
            t, normals = _intersect_box(dirs, center, obj.size * 0.5, rot)
            hit = np.isfinite(t)
            base = BASE_RGB[obj.color]

        better = hit & (t < depth)
        if not np.any(better):
            continue
        depth = np.where(better, t, depth)

        if obj.color == 'mixed':
            # 一半红一半蓝：按物体局部 x<0 -> 蓝，x>=0 -> 红 分界
            hit_pts = dirs[better] * t[better][:, None]
            if obj.shape == 'cube':
                local = (hit_pts - center) @ rot.T
            else:
                local = hit_pts - center
            left = local[:, 0] < 0.0
            shade = np.empty((int(better.sum()), 3))
            shade[left] = _shade(BASE_RGB['blue'], normals[better][left])
            shade[~left] = _shade(BASE_RGB['red'], normals[better][~left])
            rgb[better] = shade
        else:
            rgb[better] = _shade(base, normals[better])

    # ---- 色彩噪声 ----
    if color_noise > 0:
        rgb += rng.normal(0.0, color_noise / 255.0, size=rgb.shape)

    # ---- 深度噪声 / 量化 / 丢点 ----
    valid = np.isfinite(depth)
    z = np.where(valid, depth, 0.0)
    if noise_std_mm > 0:
        sigma = (noise_std_mm * (0.5 + 0.5 * z)) / 1000.0
        z = np.where(valid, z + rng.normal(0.0, 1.0, size=z.shape) * sigma, 0.0)
    if dropout > 0:
        drop = rng.random(z.shape) < dropout
        z = np.where(drop & valid, 0.0, z)
    depth_mm = np.clip(np.rint(z * 1000.0), 0, 65535).astype(np.uint16)
    depth_mm[~valid] = 0

    rgb_u8 = np.clip(rgb * 255.0 + 0.5, 0, 255).astype(np.uint8)
    return rgb_u8, depth_mm
