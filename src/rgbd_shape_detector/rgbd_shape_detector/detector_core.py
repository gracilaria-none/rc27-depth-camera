"""核心检测流程：颜色分割 -> 连通域 -> 深度点云 -> 形状 -> 颜色合并。

本模块不依赖 ROS，方便单元测试和离线调参。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

from .color_segmenter import ColorSegmentConfig, ColorSegmenter
from .depth_first import (CubeSizeSpec, DepthFirstConfig, fit_support_model,
                          object_point_mask)
from .detection import ColorClass, Detection, ShapeClass
from .geometry import CameraIntrinsics
from .shape_classifier import ShapeClassifier, ShapeConfig


@dataclass
class DetectorConfig:
    """检测参数总表。"""

    color: ColorSegmentConfig = field(default_factory=ColorSegmentConfig)
    shape: ShapeConfig = field(default_factory=ShapeConfig)
    cube_sizes: CubeSizeSpec = field(default_factory=CubeSizeSpec)
    depth: DepthFirstConfig = field(default_factory=DepthFirstConfig)

    #: ``color`` = 先按颜色分割再验形状（旧流程）
    #: ``depth`` = 先用深度找物体再 RGB 取色（ROBOCON 场地有色时用这个）
    detection_mode: str = 'color'

    # ---- 通用 ----
    depth_min_m: float = 0.05
    depth_max_m: float = 3.0
    min_area_px: int = 150          # 小于该像素面积不认为是物体
    max_extent_m: float = 0.60      # 三维尺寸超过该值的区域不当作目标（过滤大面积彩色背景）
    max_objects: int = 20

    # ---- 深度窗：只保留物体前表面之后 depth_window_m 内的点 ----
    depth_window_m: float = 0.30
    depth_front_margin_m: float = 0.02

    # ---- 红蓝双色物体合并 ----
    mixed_ratio_min: float = 0.10    # 红/蓝都超过该比例 -> mixed
    mixed_max_aspect: float = 1.8    # 红蓝区域整体长宽比过大时不像单个双色正方体
    merge_mixed: bool = True
    merge_gap_px: int = 12           # 两块包围盒最大间隙
    merge_depth_tol_m: float = 0.06  # 两块中位深度差上限
    merge_overlap_ratio: float = 0.55  # 沿分界方向的重叠比例
    merge_require_same_shape: bool = True   # 只合并同形状的红蓝两块


class DetectorCore:
    """RGB-D 检测器。输入一帧 RGB + 对齐深度，输出 ``Detection`` 列表。"""

    def __init__(self, config: Optional[DetectorConfig] = None) -> None:
        self.cfg = config or DetectorConfig()
        if self.cfg.detection_mode not in ('color', 'depth'):
            raise ValueError(
                f"detection_mode 只能是 'color' 或 'depth'，收到 {self.cfg.detection_mode!r}")
        self.segmenter = ColorSegmenter(self.cfg.color)
        self.classifier = ShapeClassifier(self.cfg.shape)
        self._rng = np.random.default_rng(self.cfg.shape.random_seed)
        #: 最近一帧的状态，节点用来打日志（'ok' / 'no_support_plane' ...）
        self.last_status = 'ok'
        #: 最近一帧拟合出的「上」方向（深度模式才有），矩阵话题用它定义水平面
        self.last_up: Optional[np.ndarray] = None

    # ================================================================== 主入口
    def detect(self, rgb: np.ndarray, depth_m: np.ndarray,
               intr: CameraIntrinsics) -> List[Detection]:
        if rgb.ndim != 3 or rgb.shape[2] < 3:
            raise ValueError(f'RGB 图像形状非法: {rgb.shape}')
        if rgb.shape[:2] != (intr.height, intr.width):
            raise ValueError(
                f'RGB {rgb.shape[:2]} 与内参 {(intr.height, intr.width)} 不一致')
        if depth_m.shape[:2] != rgb.shape[:2]:
            raise ValueError(
                f'深度图 {depth_m.shape[:2]} 与彩色图 {rgb.shape[:2]} 不一致；'
                '请使用 align_depth.enable:=true 后的 aligned_depth_to_color')

        if self.cfg.detection_mode == 'depth':
            return self._detect_depth(rgb, depth_m, intr)

        self.last_up = None
        seg = self.segmenter.segment(rgb)
        grid = intr.point_grid(depth_m, self.cfg.depth_min_m, self.cfg.depth_max_m)

        num, labels, _, _ = cv2.connectedComponentsWithStats(
            seg.union.astype(np.uint8), connectivity=8)
        detections: List[Detection] = []
        for i in range(1, num):
            mask = labels == i
            det = self._analyze(mask, seg.label, grid, intr)
            if det is not None:
                detections.append(det)

        if self.cfg.merge_mixed:
            detections = self._merge_mixed_pairs(detections, seg.label, grid, intr)

        return self._finalize(detections)

    def _finalize(self, detections: List[Detection]) -> List[Detection]:
        detections.sort(key=lambda d: (int(d.centroid_px[1]) // 40, d.centroid_px[0]))
        for k, det in enumerate(detections):
            det.index = k
        return detections

    # ========================================================== 深度优先模式
    def _detect_depth(self, rgb: np.ndarray, depth_m: np.ndarray,
                      intr: CameraIntrinsics) -> List[Detection]:
        """先用深度图找“立在支撑面上的物体”，再在这些物体自己的像素里取色。"""
        self.last_status = 'ok'
        self.last_up = None
        seg = self.segmenter.segment(rgb)
        grid = intr.point_grid(depth_m, self.cfg.depth_min_m, self.cfg.depth_max_m)
        valid = np.isfinite(grid[..., 2])
        if int(np.count_nonzero(valid)) < 200:
            self.last_status = 'not_enough_depth'
            return []

        points = grid[valid]
        rows, cols = np.nonzero(valid)
        pixels = np.stack([rows, cols], axis=1)
        # 传全量点：RANSAC 打分内部会自己抽样，但内点掩膜要按全量算，
        # 这样连通性检查才是在完整图像上做的
        model = fit_support_model(points, self.cfg.depth, self._rng,
                                  pixels=pixels, image_shape=valid.shape)
        if model is None:
            # 视野里没有可用的地面/平台：深度模式无从下手，本帧不出结果
            self.last_status = 'no_support_plane'
            return []

        self.last_up = np.asarray(model.up, dtype=float).copy()
        object_mask, _ = object_point_mask(grid, valid, model, self.cfg.depth)
        kernel_size = int(self.cfg.depth.morph_kernel)
        if kernel_size > 1:
            # 用闭运算：开运算会把立方体“顶面/侧面”之间 1px 的接缝切掉
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                               (kernel_size, kernel_size))
            object_mask = cv2.morphologyEx(object_mask.astype(np.uint8),
                                           cv2.MORPH_CLOSE, kernel) > 0

        num, labels, _, _ = cv2.connectedComponentsWithStats(
            object_mask.astype(np.uint8), connectivity=8)
        detections: List[Detection] = []
        for i in range(1, num):
            mask = labels == i
            if int(np.count_nonzero(mask)) < self.cfg.min_area_px:
                continue
            det = self._analyze(mask, seg.label, grid, intr,
                                apply_depth_window=False, erode_color_mask=True)
            if det is None:
                continue
            # 尺寸匹配：配置了方块尺寸、且要求匹配时，边长必须对上某一类
            if (self.cfg.cube_sizes.require_match
                    and self.cfg.cube_sizes.configured()
                    and det.shape == ShapeClass.CUBE
                    and not det.size_matches):
                continue
            detections.append(det)
        return self._finalize(detections)

    # ================================================================== 单目标
    def _analyze(self, mask: np.ndarray, label: np.ndarray,
                 grid: np.ndarray, intr: CameraIntrinsics,
                 apply_depth_window: bool = True,
                 erode_color_mask: bool = False) -> Optional[Detection]:
        area = int(np.count_nonzero(mask))
        if area < self.cfg.min_area_px:
            return None

        z = grid[..., 2]
        zs = z[mask]
        finite = np.isfinite(zs)
        if int(np.count_nonzero(finite)) < 8:
            return None

        if apply_depth_window:
            # 深度窗：以物体最前面的 5% 分位为基准，排除后面很远的背景
            front = float(np.percentile(zs[finite], 5.0))
            in_window = ((z >= front - self.cfg.depth_front_margin_m)
                         & (z <= front + self.cfg.depth_window_m))
            valid = mask & in_window & np.isfinite(z)
        else:
            # 深度优先模式：mask 本身就是几何分割出来的，不再截窗
            valid = mask & np.isfinite(z)
        n_valid = int(np.count_nonzero(valid))
        if n_valid < 8:
            return None

        # 大物体上万个点对判别没有额外帮助，抽稀到 ~8000 点，RANSAC 快 2~3 倍
        if n_valid > 8000:
            ys_all, xs_all = np.nonzero(valid)
            step = int(math.ceil(n_valid / 8000.0))
            thin = np.zeros_like(valid)
            thin[ys_all[::step], xs_all[::step]] = True
            valid = valid & thin
            n_valid = int(np.count_nonzero(valid))

        ys, xs = np.nonzero(mask)
        x0, x1 = int(xs.min()), int(xs.max()) + 1
        y0, y1 = int(ys.min()), int(ys.max()) + 1
        w, h = int(x1 - x0), int(y1 - y0)

        # 法向需要相邻像素，ROI 外扩 2 像素
        pad = 2
        gx0, gy0 = max(0, x0 - pad), max(0, y0 - pad)
        gx1, gy1 = min(grid.shape[1], x1 + pad), min(grid.shape[0], y1 + pad)
        shape_result = self.classifier.classify(grid[gy0:gy1, gx0:gx1],
                                                valid[gy0:gy1, gx0:gx1])

        pts = grid[valid]
        centroid = np.median(pts, axis=0)
        distance = float(np.linalg.norm(centroid))
        extent = pts.max(axis=0) - pts.min(axis=0)
        if self.cfg.max_extent_m > 0.0 and float(np.max(extent)) > self.cfg.max_extent_m:
            return None

        color_mask = mask
        erode_px = int(self.cfg.depth.color_sample_erode_px)
        if erode_color_mask and erode_px > 0:
            k = 2 * erode_px + 1
            kernel = np.ones((k, k), dtype=np.uint8)
            eroded = cv2.erode(mask.astype(np.uint8), kernel) > 0
            if np.any(eroded):
                color_mask = eroded
        color_name, red_ratio, blue_ratio = self.segmenter.classify_color(
            label, color_mask, self.cfg.mixed_ratio_min)
        if color_name == 'mixed' and self._aspect((x0, y0, w, h)) > self.cfg.mixed_max_aspect:
            # 红蓝两块拼起来太狭长，通常不是「一个双色正方体」，取主要颜色
            color_name = 'red' if red_ratio >= blue_ratio else 'blue'
        try:
            color = ColorClass(color_name)
        except ValueError:
            color = ColorClass.UNKNOWN

        # 颜色置信度：纯色时看纯度，双色时看弱侧占比
        if color == ColorClass.MIXED:
            color_conf = float(min(red_ratio, blue_ratio) / 0.5)
        elif color in (ColorClass.RED, ColorClass.BLUE):
            color_conf = float(max(red_ratio, blue_ratio))
        else:
            color_conf = 0.0
        color_conf = float(np.clip(color_conf, 0.0, 1.0))

        # 正方体尺寸：用主面片的平面内跨度估边长，再和配置的三种尺寸比对
        cube_size = 0.0
        size_class = ColorClass.UNKNOWN
        size_error = 0.0
        size_matches: List[str] = []
        if shape_result.shape == ShapeClass.CUBE:
            cube_size = self._estimate_cube_size(pts, shape_result.facets)
            size_class, size_error, size_matches = self.cfg.cube_sizes.classify(cube_size)

        confidence = float(np.clip(0.5 * color_conf + 0.5 * shape_result.confidence,
                                   0.0, 1.0)) if shape_result.shape != ShapeClass.UNKNOWN \
            else float(0.5 * color_conf)

        return Detection(
            color=color,
            shape=shape_result.shape,
            confidence=confidence,
            bbox=(x0, y0, w, h),
            area_px=area,
            centroid_px=(float(xs.mean()), float(ys.mean())),
            centroid_xyz=centroid,
            distance_m=distance,
            extent=extent,
            red_ratio=red_ratio,
            blue_ratio=blue_ratio,
            cube_size_m=cube_size,
            size_class=size_class,
            size_error=size_error,
            size_matches=size_matches,
            mask=mask,
            shape_result=shape_result,
        )

    @staticmethod
    def _estimate_cube_size(points: np.ndarray,
                            facets: Sequence) -> float:
        """估计正方体边长：把点投影到主面片平面上，取最小外接矩形。

        正方体任意一个面都是边长 × 边长；把整块点云投影到主面片所在平面，
        投影的**最小外接矩形**两条边都等于边长（普通 AABB 在方块转过角度时
        会偏大，最多偏大 √2 倍）。
        """
        if facets:
            normal = np.asarray(facets[0][0], dtype=float)
            norm = float(np.linalg.norm(normal))
            if norm > 1e-9:
                normal = normal / norm
                ref = (np.array([0.0, 0.0, 1.0]) if abs(normal[2]) < 0.9
                       else np.array([1.0, 0.0, 0.0]))
                u = np.cross(normal, ref)
                u_norm = float(np.linalg.norm(u))
                if u_norm > 1e-9:
                    u = u / u_norm
                    v = np.cross(normal, u)
                    projected = np.stack([points @ u, points @ v], axis=1)
                    rect = cv2.minAreaRect(projected.astype(np.float32))
                    e1, e2 = float(rect[1][0]), float(rect[1][1])
                    if e1 > 1e-4 and e2 > 1e-4:
                        return max(e1, e2)
        return float(np.max(np.ptp(points, axis=0)))

    # =========================================================== 红蓝双色合并
    @staticmethod
    def _bbox_gap(a: Tuple[int, int, int, int], b: Tuple[int, int, int, int]) -> float:
        ax, ay, aw, ah = a
        bx, by, bw, bh = b
        gx = max(0.0, bx - (ax + aw), ax - (bx + bw))
        gy = max(0.0, by - (ay + ah), ay - (by + bh))
        return float(max(gx, gy))

    @staticmethod
    def _aspect(bbox: Tuple[int, int, int, int]) -> float:
        _, _, w, h = bbox
        return max(w, h) / float(max(1, min(w, h)))

    @staticmethod
    def _split_compatible(a, b, min_overlap: float) -> bool:
        """判断两块是否像「同一个物体被分成左右/上下两半」。"""
        ax, ay, aw, ah = a
        bx, by, bw, bh = b
        ov_y = min(ay + ah, by + bh) - max(ay, by)
        ov_x = min(ax + aw, bx + bw) - max(ax, bx)
        overlap_y = ov_y / max(1.0, float(min(ah, bh)))
        overlap_x = ov_x / max(1.0, float(min(aw, bw)))
        return overlap_y >= min_overlap or overlap_x >= min_overlap

    def _merge_mixed_pairs(self, dets: List[Detection], label: np.ndarray,
                           grid: np.ndarray, intr: CameraIntrinsics) -> List[Detection]:
        if len(dets) < 2:
            return dets

        candidates = []
        for i in range(len(dets)):
            for j in range(i + 1, len(dets)):
                a, b = dets[i], dets[j]
                if {a.color, b.color} != {ColorClass.RED, ColorClass.BLUE}:
                    continue
                if self.cfg.merge_require_same_shape and a.shape != b.shape:
                    continue
                if a.shape == ShapeClass.UNKNOWN and b.shape == ShapeClass.UNKNOWN:
                    continue
                gap = self._bbox_gap(a.bbox, b.bbox)
                if gap > self.cfg.merge_gap_px:
                    continue
                dz = abs(a.distance_m - b.distance_m)
                if dz > self.cfg.merge_depth_tol_m:
                    continue
                if not self._split_compatible(a.bbox, b.bbox, self.cfg.merge_overlap_ratio):
                    continue
                ux0 = min(a.bbox[0], b.bbox[0])
                uy0 = min(a.bbox[1], b.bbox[1])
                ux1 = max(a.bbox[0] + a.bbox[2], b.bbox[0] + b.bbox[2])
                uy1 = max(a.bbox[1] + a.bbox[3], b.bbox[1] + b.bbox[3])
                if self._aspect((ux0, uy0, ux1 - ux0, uy1 - uy0)) > self.cfg.mixed_max_aspect:
                    continue
                score = gap + 100.0 * dz
                candidates.append((score, i, j))

        if not candidates:
            return dets

        candidates.sort()
        used: set = set()
        merged: List[Detection] = []
        for _, i, j in candidates:
            if i in used or j in used:
                continue
            union_mask = dets[i].mask | dets[j].mask
            new_det = self._analyze(union_mask, label, grid, intr)
            if new_det is None:
                continue
            new_det.merged_parts = int(dets[i].merged_parts + dets[j].merged_parts)
            merged.append(new_det)
            used.update((i, j))

        out = [d for k, d in enumerate(dets) if k not in used] + merged
        return out
