"""检测结果的数据结构（纯 numpy，不依赖 ROS，方便单元测试）。

约定
----
* 坐标系：相机光学坐标系（optical frame），X 右、Y 下、Z 前，单位 **米**。
* ``centroid_xyz`` / ``extent`` 描述的是 **可见表面点云** 的统计量，
  不是物体的几何中心（球体会额外给出 ``sphere_center`` / ``sphere_radius``）。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Dict, List, Tuple

import numpy as np


class ColorClass(str, Enum):
    """颜色类别。MIXED = 一半红一半蓝（主要指双色正方体）。"""

    RED = 'red'
    BLUE = 'blue'
    MIXED = 'mixed'
    UNKNOWN = 'unknown'


class ShapeClass(str, Enum):
    """几何类别。"""

    CUBE = 'cube'
    SPHERE = 'sphere'
    UNKNOWN = 'unknown'


def _f(x: Any) -> float:
    """把 numpy 标量安全地转成 Python float（NaN/Inf 归零，保证 JSON 合法）。"""
    try:
        v = float(x)
    except (TypeError, ValueError):
        return 0.0
    if not np.isfinite(v):
        return 0.0
    return round(v, 6)


def _arr(x: Any, ndigits: int = 6) -> list:
    a = np.asarray(x, dtype=float).ravel()
    return [round(float(v), ndigits) if np.isfinite(v) else 0.0 for v in a]


@dataclass
class PlaneFit:
    """平面拟合结果。"""

    normal: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, -1.0]))
    offset: float = 0.0
    rms: float = float('nan')              # 仅用内点的 RMS（受阈值限制）
    global_rms: float = float('nan')       # 用全部点的最小二乘平面 RMS
    inlier_ratio: float = 0.0
    inlier_count: int = 0

    def to_dict(self) -> Dict[str, Any]:
        return {
            'normal': _arr(self.normal),
            'offset': _f(self.offset),
            'rms': _f(self.rms),
            'global_rms': _f(self.global_rms),
            'inlier_ratio': _f(self.inlier_ratio),
            'inlier_count': int(self.inlier_count),
        }


@dataclass
class SphereFit:
    """球拟合结果（Taubin/Kasa 代数拟合 + 内点迭代）。"""

    valid: bool = False
    center: np.ndarray = field(default_factory=lambda: np.zeros(3))
    radius: float = float('nan')
    rms: float = float('nan')
    inlier_ratio: float = 0.0

    def to_dict(self) -> Dict[str, Any]:
        return {
            'valid': bool(self.valid),
            'center': _arr(self.center),
            'radius': _f(self.radius),
            'rms': _f(self.rms),
            'inlier_ratio': _f(self.inlier_ratio),
        }


@dataclass
class ShapeFeatures:
    """形状判别用到的全部特征量，会原样写进 JSON 话题，方便现场调参。"""

    n_points: int = 0
    noise_sigma: float = 0.0     # 由局部拉普拉斯估计的深度噪声（米）
    plane_threshold: float = 0.0  # 实际使用的平面内点阈值（米）
    plane_rms: float = 0.0
    plane_global_rms: float = 0.0
    plane_inlier_ratio: float = 0.0
    facet_count: int = 0
    facet_orientations: int = 0
    facet_coverage: float = 0.0
    facet_p90: float = 0.0        # 到最近面片距离的 90 分位（鲁棒残差）
    sphere_valid: bool = False
    sphere_radius: float = 0.0
    sphere_rms: float = 0.0
    sphere_inlier_ratio: float = 0.0
    sphere_plane_ratio: float = 0.0   # sphere_rms / plane_global_rms，越小越像球
    normal_count: int = 0
    normal_concentration: float = 0.0  # 法向向主方向集中的比例
    normal_clusters: int = 0
    normal_coverage: float = 0.0       # 前若干个法向簇的累计覆盖比例
    pca_planarity: float = 0.0
    depth_span: float = 0.0
    width: float = 0.0
    height: float = 0.0
    thickness: float = 0.0

    def to_dict(self) -> Dict[str, Any]:
        return {
            'n_points': int(self.n_points),
            'noise_sigma': _f(self.noise_sigma),
            'plane_threshold': _f(self.plane_threshold),
            'plane_rms': _f(self.plane_rms),
            'plane_global_rms': _f(self.plane_global_rms),
            'plane_inlier_ratio': _f(self.plane_inlier_ratio),
            'facet_count': int(self.facet_count),
            'facet_orientations': int(self.facet_orientations),
            'facet_coverage': _f(self.facet_coverage),
            'facet_p90': _f(self.facet_p90),
            'sphere_valid': bool(self.sphere_valid),
            'sphere_radius': _f(self.sphere_radius),
            'sphere_rms': _f(self.sphere_rms),
            'sphere_inlier_ratio': _f(self.sphere_inlier_ratio),
            'sphere_plane_ratio': _f(self.sphere_plane_ratio),
            'normal_count': int(self.normal_count),
            'normal_concentration': _f(self.normal_concentration),
            'normal_clusters': int(self.normal_clusters),
            'normal_coverage': _f(self.normal_coverage),
            'pca_planarity': _f(self.pca_planarity),
            'depth_span': _f(self.depth_span),
            'width': _f(self.width),
            'height': _f(self.height),
            'thickness': _f(self.thickness),
        }


@dataclass
class ShapeResult:
    """形状分类结果。"""

    shape: ShapeClass = ShapeClass.UNKNOWN
    confidence: float = 0.0
    reason: str = ''
    scores: Dict[str, float] = field(default_factory=dict)
    features: ShapeFeatures = field(default_factory=ShapeFeatures)
    plane: PlaneFit = field(default_factory=PlaneFit)
    sphere: SphereFit = field(default_factory=SphereFit)

    def to_dict(self) -> Dict[str, Any]:
        return {
            'shape': self.shape.value,
            'confidence': _f(self.confidence),
            'reason': self.reason,
            'scores': {k: _f(v) for k, v in self.scores.items()},
            'plane': self.plane.to_dict(),
            'sphere': self.sphere.to_dict(),
            'features': self.features.to_dict(),
        }


@dataclass
class Detection:
    """单个物体的最终检测结果（颜色 + 形状 + 位置）。"""

    index: int = 0
    color: ColorClass = ColorClass.UNKNOWN
    shape: ShapeClass = ShapeClass.UNKNOWN
    confidence: float = 0.0
    bbox: Tuple[int, int, int, int] = (0, 0, 0, 0)      # x, y, w, h
    area_px: int = 0
    centroid_px: Tuple[float, float] = (0.0, 0.0)
    centroid_xyz: np.ndarray = field(default_factory=lambda: np.zeros(3))
    distance_m: float = 0.0
    extent: np.ndarray = field(default_factory=lambda: np.zeros(3))
    red_ratio: float = 0.0
    blue_ratio: float = 0.0
    merged_parts: int = 1
    cube_size_m: float = 0.0                 # 由主面片估出的正方体边长
    size_class: ColorClass = ColorClass.UNKNOWN   # 按尺寸判出的颜色类
    size_error: float = 0.0                  # 与最近一类的相对误差
    size_matches: List[str] = field(default_factory=list)  # 落在容差内的类
    cube_size_aspect: float = 1.0            # 主面片投影矩形长宽比（≈1 才是正方形面）
    color_conflict: bool = False             # RGB 与几何尺寸类别冲突
    color_source: str = 'rgb'                # 颜色来源：'rgb' | 'size'
    mask: np.ndarray | None = None
    shape_result: ShapeResult = field(default_factory=ShapeResult)
    # 叠放/塔：非空表示这是一个叠放物体，不是单个立方体
    stack_type: str = ''                     # blue-red / red-blue / blue-blue / red-red / red-tower / blue-tower
    stack_layers: List[str] = field(default_factory=list)  # 底层→顶层颜色（塔只记底/中）
    tower_color: str = ''                    # 塔：'red' | 'blue'
    stack_height_m: float = 0.0

    def to_dict(self) -> Dict[str, Any]:
        x, y, w, h = self.bbox
        return {
            'id': int(self.index),
            'shape': self.shape.value,
            'color': self.color.value,
            'confidence': _f(self.confidence),
            'bbox': [int(x), int(y), int(w), int(h)],
            'area_px': int(self.area_px),
            'centroid_px': _arr(self.centroid_px, 2),
            'centroid': _arr(self.centroid_xyz),
            'distance_m': _f(self.distance_m),
            'extent': _arr(self.extent),
            'red_ratio': _f(self.red_ratio),
            'blue_ratio': _f(self.blue_ratio),
            'merged_parts': int(self.merged_parts),
            'cube_size_m': _f(self.cube_size_m),
            'size_class': self.size_class.value,
            'size_error': _f(self.size_error),
            'size_matches': list(self.size_matches),
            'cube_size_aspect': _f(self.cube_size_aspect),
            'color_conflict': bool(self.color_conflict),
            'color_source': self.color_source,
            'stack': {
                'type': self.stack_type,
                'layers': list(self.stack_layers),
                'tower_color': self.tower_color,
                'height_m': _f(self.stack_height_m),
            },
            'shape_debug': self.shape_result.to_dict(),
        }
