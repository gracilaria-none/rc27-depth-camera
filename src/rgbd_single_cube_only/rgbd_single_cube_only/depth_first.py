"""深度优先检测：先用几何找“立在支撑面上的物体”，再用 RGB 取色。

为什么需要这个模式
------------------
ROBOCON 2026「女娲补天」的场地里，启动/重试区就是 ``223-34-34`` 红和
``50-0-255`` 蓝，和塔基/塔顶的贴纸颜色几乎一样；纯颜色分割会把整片场地
当成目标。改成：

1. 用深度图拟合支撑平面（地面区、L1、L2，允许多层、允许相机俯仰）；
2. 去掉支撑面后，剩下“高度在 [min, max] 之间”的点就是立着的物体；
3. 图像空间连通域得到候选块，交给形状判别（正方体/球）；
4. 用主面片的平面内跨度估出正方体边长，和配置里三种正方体的尺寸比对；
5. 只在这些块自己的像素里做 HSV 统计 → 红/蓝/混色。

这样场地颜色完全不参与“找目标”，只参与“给目标上色”。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import cv2
import numpy as np

from .detection import ColorClass

#: 相机坐标系里的“上”：光学坐标系 Y 向下，所以 -Y 是上
UP_AXIS = np.array([0.0, -1.0, 0.0])


@dataclass
class CubeSizeSpec:
    """三种正方体的已知边长（米）。0 表示该类未配置。"""

    red: float = 0.0
    blue: float = 0.0
    mixed: float = 0.0
    tolerance: float = 0.25      # 相对误差容差，0.25 = ±25%
    require_match: bool = True   # 正方体尺寸对不上任何一类时丢弃

    def configured(self) -> bool:
        return max(self.red, self.blue, self.mixed) > 0.0

    def entries(self) -> List[Tuple[ColorClass, float]]:
        out = []
        for color, size in ((ColorClass.RED, self.red),
                            (ColorClass.BLUE, self.blue),
                            (ColorClass.MIXED, self.mixed)):
            if size > 0.0:
                out.append((color, size))
        return out

    def size_of(self, color_class: ColorClass) -> float:
        """返回某一类的配置边长（米），未配置返回 0。"""
        for color, size in self.entries():
            if color == color_class:
                return float(size)
        return 0.0

    def classify(self, size_m: float) -> Tuple[ColorClass, float, List[str]]:
        """按尺寸判颜色类。

        Returns
        -------
        (size_class, relative_error, matched_names)
            * 只有一个类落在容差内 -> 判为该类；
            * 多个类都落在容差内（比如红蓝塔基都是 0.35m）-> 返回 UNKNOWN，
              命中列表里给出来，交给 RGB 去区分；
            * 一个都没有 -> UNKNOWN + 最近一类的相对误差。
        """
        if not self.configured() or not np.isfinite(size_m) or size_m <= 0.0:
            return ColorClass.UNKNOWN, 0.0, []
        scored = sorted((abs(size_m - s) / s, color)
                        for color, s in self.entries())
        best_err, _ = scored[0]
        matched = [color.value for err, color in scored if err <= self.tolerance]
        if len(matched) == 1:
            return ColorClass(matched[0]), float(best_err), matched
        return ColorClass.UNKNOWN, float(best_err), matched


@dataclass
class DepthFirstConfig:
    """深度优先模式的参数。长度单位米，角度单位度。"""

    # ---- 支撑平面（地面区 / L1 / L2） ----
    max_support_planes: int = 4
    plane_threshold_m: float = 0.02      # 平面内点厚度
    plane_iterations: int = 120
    plane_min_inlier_ratio: float = 0.05
    plane_min_extent_m: float = 0.8      # 支撑面至少要横跨 0.8m，排除方块顶面
    plane_parallel_deg: float = 12.0     # 与基准面的平行容差
    plane_max_tilt_deg: float = 70.0     # 基准面法向与相机 -Y 的最大夹角

    # ---- 物体点筛选 ----
    object_min_height_m: float = 0.02    # 高于支撑面这么多才算物体
    object_max_height_m: float = 1.0     # 太高的（墙、基座）不算

    # ---- 其它 ----
    split_jump_m: float = 0.02     # 相邻像素深度差超过它就不许连通
    plane_region_margin_m: float = 0.15  # 每层支撑面有效区域的外扩量
    morph_kernel: int = 3                # 闭运算核，把方块相邻的面粘连起来
    color_sample_erode_px: int = 4       # 取色前把掩膜内缩，避开边缘混色


@dataclass
class SupportPlane:
    normal: np.ndarray   # 单位法向，朝“上”（远离支撑面、朝向相机一侧）
    d: float             # 平面上点满足 normal·p = d
    inlier_ratio: float = 0.0
    # 平面内的一组正交基与内点范围：用来把“无限平面”限制在它实际覆盖的区域
    u: Optional[np.ndarray] = None
    v: Optional[np.ndarray] = None
    u_range: Tuple[float, float] = (0.0, 0.0)
    v_range: Tuple[float, float] = (0.0, 0.0)
    margin_m: float = 0.0

    def contains(self, points: np.ndarray) -> np.ndarray:
        """点是否落在该平面的有效区域（内点包围矩形 + margin）内。"""
        if self.u is None or self.v is None:
            return np.ones(len(points), dtype=bool)
        t = points @ self.u
        s = points @ self.v
        return ((t >= self.u_range[0] - self.margin_m)
                & (t <= self.u_range[1] + self.margin_m)
                & (s >= self.v_range[0] - self.margin_m)
                & (s <= self.v_range[1] + self.margin_m))


def _plane_basis(normal: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """给定法向，返回平面内一对正交单位向量 (u, v)。"""
    n = np.asarray(normal, dtype=float)
    n = n / max(float(np.linalg.norm(n)), 1e-12)
    ref = (np.array([0.0, 0.0, 1.0]) if abs(n[2]) < 0.9
           else np.array([1.0, 0.0, 0.0]))
    u = np.cross(n, ref)
    u = u / max(float(np.linalg.norm(u)), 1e-12)
    return u, np.cross(n, u)


@dataclass
class SupportPlaneModel:
    up: np.ndarray
    planes: List[SupportPlane] = field(default_factory=list)

    def heights(self, points: np.ndarray) -> np.ndarray:
        """每个点在“最近的下方支撑面”之上的高度（米）。

        支撑面可能有多层（地面 0、L1 0.6m、L2 0.9m），取位于点下方的
        最高那一层：点在 L1 上高度就是 0，方块在 L1 上高度就是它自己的高度。
        找不到下方支撑面的点返回 inf（当作背景）。
        """
        height = np.full(len(points), np.inf)
        tol = 0.02
        for plane in self.planes:
            # 每层用自己的法向（倾斜平台也正确），并且只在自己覆盖的区域内生效
            s = points @ plane.normal
            h = s - plane.d
            h = np.where(plane.contains(points), h, np.inf)
            height = np.minimum(height, np.where(h >= -tol, h, np.inf))
        return height


# ====================================================================== 平面
def _ls_plane(points: np.ndarray) -> Optional[Tuple[np.ndarray, float, float]]:
    if len(points) < 3:
        return None
    center = points.mean(axis=0)
    try:
        _, _, vt = np.linalg.svd(points - center, full_matrices=False)
    except np.linalg.LinAlgError:
        return None
    normal = vt[-1]
    norm = float(np.linalg.norm(normal))
    if norm < 1e-12:
        return None
    normal = normal / norm
    residual = (points - center) @ normal
    return normal, float(normal @ center), float(np.sqrt(np.mean(residual ** 2)))


@dataclass
class _PlaneFit:
    normal: np.ndarray
    offset: float
    inlier_ratio: float
    inlier_mask: np.ndarray


def _ransac_plane(points: np.ndarray, thresh: float, iterations: int,
                  rng: np.random.Generator, max_points: int = 3000) -> Optional[_PlaneFit]:
    n = len(points)
    if n < 3:
        return None
    iters = int(max(1, iterations))
    idx = rng.integers(0, n, size=(iters, 3))
    p0, p1, p2 = points[idx[:, 0]], points[idx[:, 1]], points[idx[:, 2]]
    cross = np.cross(p1 - p0, p2 - p0)
    lengths = np.linalg.norm(cross, axis=1)
    ok = lengths > 1e-10
    if not np.any(ok):
        return None
    normals = cross[ok] / lengths[ok, None]
    offsets = np.einsum('ij,ij->i', normals, p0[ok])

    step = max(1, int(math.ceil(n / float(max_points))))
    sub = points[::step]
    dist = np.abs(sub @ normals.T - offsets[None, :])
    counts = np.count_nonzero(dist <= thresh, axis=0)
    best = int(np.argmax(counts))
    normal, offset = normals[best], float(offsets[best])

    mask = np.abs(points @ normal - offset) <= thresh
    if int(mask.sum()) >= 3:
        # 精修用抽样子集，SVD 不需要全量点（几万个点的 SVD 很贵，结果几乎一样）
        inliers = points[mask]
        stride = max(1, int(math.ceil(len(inliers) / 4000.0)))
        refined = _ls_plane(inliers[::stride])
        if refined is not None:
            normal, offset, _ = refined
    dist_all = np.abs(points @ normal - offset)
    inlier_mask = dist_all <= thresh
    count = int(inlier_mask.sum())
    if count < 3:
        return None
    return _PlaneFit(normal=normal, offset=float(offset),
                     inlier_ratio=count / float(n), inlier_mask=inlier_mask)


def _plane_extent(points: np.ndarray, normal: np.ndarray) -> float:
    """平面内点在这张平面上的最大跨度（米）。"""
    if len(points) < 3:
        return 0.0
    ref = np.array([0.0, 0.0, 1.0])
    if abs(float(normal @ ref)) > 0.9:
        ref = np.array([1.0, 0.0, 0.0])
    u = np.cross(normal, ref)
    norm = float(np.linalg.norm(u))
    if norm < 1e-9:
        return 0.0
    u = u / norm
    v = np.cross(normal, u)
    pu = points @ u
    pv = points @ v
    return float(max(pu.max() - pu.min(), pv.max() - pv.min()))


#: 支撑面的内点必须主要来自一块连续的区域（避免“两个方块顶面”被拟合成一张假地面）
_PLANE_CONNECTED_RATIO = 0.80


def _plane_is_contiguous(inlier_mask: np.ndarray, pixels: Optional[np.ndarray],
                         image_shape: Optional[Tuple[int, int]]) -> bool:
    if pixels is None or image_shape is None:
        return True
    count = int(inlier_mask.sum())
    if count == 0:
        return False
    canvas = np.zeros(image_shape, dtype=np.uint8)
    canvas[pixels[inlier_mask, 0], pixels[inlier_mask, 1]] = 1
    num, _, stats, _ = cv2.connectedComponentsWithStats(canvas, connectivity=8)
    if num <= 1:
        return False
    largest = int(stats[1:, cv2.CC_STAT_AREA].max())
    return largest >= _PLANE_CONNECTED_RATIO * count


def fit_support_model(points: np.ndarray, config: DepthFirstConfig,
                      rng: np.random.Generator,
                      pixels: Optional[np.ndarray] = None,
                      image_shape: Optional[Tuple[int, int]] = None) -> Optional[SupportPlaneModel]:
    """迭代拟合支撑平面（地面区 / L1 / L2）。

    * 第一张接受的面叫基准面，必须“法向接近相机 -Y（水平）”且横跨够大；
    * 后续面必须与基准面平行；
    * 不满足的面（墙、台阶侧面、方块顶面）只把内点剔除，不算支撑面。
    """
    if len(points) < 100:
        return None
    total_points = int(len(points))
    remaining = np.asarray(points, dtype=float)
    remaining_pixels = pixels
    planes: List[SupportPlane] = []
    base_up: Optional[np.ndarray] = None
    cos_parallel = math.cos(math.radians(config.plane_parallel_deg))
    cos_tilt = math.cos(math.radians(config.plane_max_tilt_deg))

    attempts = 0
    max_attempts = config.max_support_planes + 2
    while attempts < max_attempts and len(remaining) >= 100:
        attempts += 1
        fit = _ransac_plane(remaining, config.plane_threshold_m,
                            config.plane_iterations, rng)
        if fit is None:
            break
        if fit.inlier_ratio < config.plane_min_inlier_ratio:
            break
        inlier_points = remaining[fit.inlier_mask]
        center = inlier_points.mean(axis=0)
        normal = fit.normal
        # 方向朝上：平面法向应指向相机（原点）那一侧
        up = normal if float(-center @ normal) > 0.0 else -normal
        up_d = float(up @ center)

        tilted = float(up @ UP_AXIS) < cos_tilt
        not_parallel = base_up is not None and abs(float(up @ base_up)) < cos_parallel
        too_small = _plane_extent(inlier_points, up) < config.plane_min_extent_m
        # 内点必须来自同一块连续区域：否则“两个方块顶面连成的假平面”会被当成地面
        fragmented = not _plane_is_contiguous(fit.inlier_mask, remaining_pixels, image_shape)
        if tilted or not_parallel or too_small or fragmented:
            remaining = remaining[~fit.inlier_mask]
            if remaining_pixels is not None:
                remaining_pixels = remaining_pixels[~fit.inlier_mask]
            continue

        if base_up is None:
            base_up = up
        u_vec, v_vec = _plane_basis(up)
        tu = inlier_points @ u_vec
        tv = inlier_points @ v_vec
        planes.append(SupportPlane(
            normal=up, d=up_d, inlier_ratio=float(fit.inlier_ratio),
            u=u_vec, v=v_vec,
            u_range=(float(tu.min()), float(tu.max())),
            v_range=(float(tv.min()), float(tv.max())),
            margin_m=float(config.plane_region_margin_m)))
        remaining = remaining[~fit.inlier_mask]
        if remaining_pixels is not None:
            remaining_pixels = remaining_pixels[~fit.inlier_mask]
        # 剩余点已经很少（大多被当前层解释掉）就没必要再拟合了（R-001）
        if len(remaining) < 0.30 * total_points:
            break

    if not planes or base_up is None:
        return None
    return SupportPlaneModel(up=base_up, planes=planes)


def object_point_mask(grid: np.ndarray, valid: np.ndarray,
                      model: SupportPlaneModel,
                      config: DepthFirstConfig) -> Tuple[np.ndarray, np.ndarray]:
    """返回 (物体点掩膜, 每个有效点的高度)。"""
    mask = np.zeros(valid.shape, dtype=bool)
    if not np.any(valid):
        return mask, np.empty(0)
    points = grid[valid]
    heights = model.heights(points)
    keep = ((heights >= config.object_min_height_m)
            & (heights <= config.object_max_height_m))
    mask[valid] = keep
    return mask, heights
