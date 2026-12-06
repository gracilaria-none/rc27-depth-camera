"""核心检测流程：颜色分割 -> 连通域 -> 深度点云 -> 形状 -> 颜色合并。

本模块不依赖 ROS，方便单元测试和离线调参。
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

from .color_segmenter import ColorSegmentConfig, ColorSegmenter
from .depth_first import (CubeSizeSpec, DepthFirstConfig, fit_support_model,
                          object_point_mask)
from .detection import ColorClass, Detection, ShapeClass
from .geometry import CameraIntrinsics
from .stacking import classify_height, tower_type, two_layer_type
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
    min_confidence: float = 0.20
    cube_size_aspect_max: float = 1.5  # 主面片最小外接矩形长宽比上限

    # ---- 深度窗：只保留物体前表面之后 depth_window_m 内的点 ----
    depth_window_m: float = 0.30
    depth_front_margin_m: float = 0.02

    # ---- 红蓝双色物体合并 ----
    mixed_ratio_min: float = 0.10    # 红/蓝都超过该比例 -> mixed
    min_color_fraction: float = 0.15  # 彩色像素占候选总像素下限
    mixed_max_aspect: float = 1.8    # 红蓝区域整体长宽比过大时不像单个双色正方体
    merge_mixed: bool = True
    merge_gap_px: int = 12           # 两块包围盒最大间隙
    merge_depth_tol_m: float = 0.06  # 两块中位深度差上限
    merge_overlap_ratio: float = 0.55  # 沿分界方向的重叠比例
    merge_require_same_shape: bool = True   # 只合并同形状的红蓝两块


#: 叠放/塔：高度门限与容差（米）
STACK_MIN_HEIGHT_M = 0.55
STACK_HEIGHT_TOL_M = 0.12
STACK_MIN_BAND_PX = 40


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
        #: 最近一帧的统计（候选数 / 淘汰原因 / 耗时），节点写进 JSON
        self.last_stats: dict = {}
        #: 最近一次被 _analyze 拒绝的原因
        self._last_reject = ''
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
        self.last_status = 'ok'
        self.last_stats = {'candidates': 0, 'discarded': {},
                           'support_ms': 0.0, 'total_ms': 0.0}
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
        self.last_stats = {
            'candidates': 0,
            'discarded': {'too_small': 0, 'too_large': 0, 'not_square': 0,
                          'size_mismatch': 0, 'low_confidence': 0, 'other': 0},
            'support_ms': 0.0,
            'total_ms': 0.0,
        }
        t_start = time.perf_counter()
        seg = self.segmenter.segment(rgb)
        grid = intr.point_grid(depth_m, self.cfg.depth_min_m, self.cfg.depth_max_m)
        valid = np.isfinite(grid[..., 2])
        if int(np.count_nonzero(valid)) < 200:
            self.last_status = 'not_enough_depth'
            return []

        points = grid[valid]
        rows, cols = np.nonzero(valid)
        pixels = np.stack([rows, cols], axis=1)
        t0 = time.perf_counter()
        # 传全量点：RANSAC 打分内部会自己抽样，但内点掩膜要按全量算，
        # 这样连通性检查才是在完整图像上做的
        model = fit_support_model(points, self.cfg.depth, self._rng,
                                  pixels=pixels, image_shape=valid.shape)
        self.last_stats['support_ms'] = round((time.perf_counter() - t0) * 1e3, 1)
        if model is None:
            # 视野里没有可用的地面/平台：深度模式无从下手，本帧不出结果
            self.last_status = 'no_support_plane'
            self.last_stats['total_ms'] = round(
                (time.perf_counter() - t_start) * 1e3, 1)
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

        # 深度跳变切断：闭运算可能把前景和更远的背景桥接成一块（L-001）
        object_mask = self._split_by_jump(
            object_mask, grid, self.cfg.depth.split_jump_m)

        num, labels, stats, _ = cv2.connectedComponentsWithStats(
            object_mask.astype(np.uint8), connectivity=8)
        detections: List[Detection] = []
        discarded = self.last_stats['discarded']
        for i in range(1, num):
            mask = labels == i
            area = int(stats[i, cv2.CC_STAT_AREA])
            if area < self.cfg.min_area_px:
                discarded['too_small'] += 1
                continue
            self.last_stats['candidates'] += 1
            # 叠放/塔：高的连通域先按高度分层判定，再走普通单立方体流程
            valid_comp = mask & valid
            heights = model.heights(grid[valid_comp])
            finite_h = heights[np.isfinite(heights)]
            h_top = (float(np.percentile(finite_h, 99.5))
                     if finite_h.size else 0.0)
            if h_top >= STACK_MIN_HEIGHT_M:
                stack_det = self._analyze_stack(mask, valid_comp, heights,
                                                h_top, grid, seg.label, model)
                if stack_det is None:
                    discarded['other'] += 1
                    continue
                detections.append(stack_det)
                continue
            det = self._analyze(mask, seg.label, grid, intr,
                                apply_depth_window=False, erode_color_mask=True)
            if det is None:
                reason = self._last_reject if self._last_reject in discarded else 'other'
                discarded[reason] += 1
                continue
            # 主面片不是正方形面（长条背景/桌面碎片）不当作立方体
            if (det.shape == ShapeClass.CUBE
                    and det.cube_size_aspect > self.cfg.cube_size_aspect_max):
                discarded['not_square'] += 1
                continue
            # 既判不出形状也没有颜色证据的碎片：纯噪声，不发布
            if (det.shape == ShapeClass.UNKNOWN
                    and det.color == ColorClass.UNKNOWN):
                discarded['other'] += 1
                continue
            if det.confidence < self.cfg.min_confidence:
                discarded['low_confidence'] += 1
                continue
            # 尺寸匹配：配置了方块尺寸、且要求匹配时，边长必须对上某一类
            if (self.cfg.cube_sizes.require_match
                    and self.cfg.cube_sizes.configured()
                    and det.shape == ShapeClass.CUBE
                    and not det.size_matches):
                discarded['size_mismatch'] += 1
                continue
            detections.append(det)
        self.last_stats['total_ms'] = round(
            (time.perf_counter() - t_start) * 1e3, 1)
        return self._finalize(detections)

    # ================================================================== 叠放/塔
    def _analyze_stack(self, mask: np.ndarray, valid_comp: np.ndarray,
                       heights: np.ndarray, h_top: float,
                       grid: np.ndarray, label: np.ndarray,
                       model) -> Optional[Detection]:
        """把一个高的连通域按高度分层：两层叠放或完整塔。

        - 两层：底层/顶层各 0.35 m，按底层/顶层颜色分四类；
        - 完整塔：0.35 + 0.35 + 0.20 m，塔色由顶部小立方体**上半**颜色决定；
        - 距离：用底层立方体的面片估出底层中心，再沿支撑面法向抬到总高一半处
          （即叠放体的几何中心）。
        """
        sizes = self.cfg.cube_sizes
        base_h = max(sizes.red, sizes.blue) or 0.35
        top_h = sizes.mixed or 0.20
        n_layers = classify_height(h_top, base_h, top_h, STACK_HEIGHT_TOL_M)
        if n_layers == 0:
            return None

        hmap = np.full(valid_comp.shape, np.nan, dtype=np.float32)
        hmap[valid_comp] = heights

        def band(lo: float, hi: float) -> np.ndarray:
            return valid_comp & (hmap >= lo) & (hmap < hi)

        def color_of(band_mask: np.ndarray) -> str:
            if int(np.count_nonzero(band_mask)) < STACK_MIN_BAND_PX:
                return ''
            name, _r, _b = self.segmenter.classify_color(
                label, band_mask, self.cfg.mixed_ratio_min,
                self.cfg.min_color_fraction)
            return name

        if n_layers == 2:
            mid = 0.5 * h_top
            bottom = color_of(band(0.0, mid))
            top = color_of(band(mid + 0.02, h_top + 0.02))
            stack_type = two_layer_type(bottom, top)
            if not stack_type:
                return None
            color = (ColorClass.MIXED if bottom != top
                     else ColorClass(bottom))
            layer_colors = [bottom, top]
            tower_color = ''
        else:
            bottom = color_of(band(0.0, base_h))
            middle = color_of(band(base_h, 2.0 * base_h))
            upper = color_of(band(2.0 * base_h + 0.5 * top_h, h_top + 0.02))
            if bottom not in ('red', 'blue') or middle not in ('red', 'blue'):
                return None
            if upper == 'mixed':
                # 小立方体上半红蓝各半时取占比大的一侧
                upper_mask = band(2.0 * base_h + 0.5 * top_h, h_top + 0.02)
                _n, red, blue = self.segmenter.classify_color(
                    label, upper_mask, self.cfg.mixed_ratio_min,
                    self.cfg.min_color_fraction)
                upper = 'red' if red >= blue else 'blue'
            stack_type = tower_type(upper)
            if not stack_type:
                return None
            tower_color = upper
            color = ColorClass(upper)
            layer_colors = [bottom, middle]

        # 上下层不一定对齐：逐层用各自的面片 + 已知边长估中心，再取平均。
        # 每层单独做水平尺寸约束（一个立方体的可见轮廓 ≤ ~0.5 m），
        # 层间横向偏差不会因此被误杀。
        up = np.asarray(model.up, dtype=float)
        up = up / max(float(np.linalg.norm(up)), 1e-9)
        if n_layers == 2:
            layer_specs = [(0.0, 0.5 * h_top, base_h),
                           (0.5 * h_top + 0.02, h_top + 0.02, base_h)]
        else:
            layer_specs = [(0.0, base_h, base_h),
                           (base_h, 2.0 * base_h, base_h),
                           (2.0 * base_h, h_top + 0.02, top_h)]
        layer_centers = []
        for lo, hi, size in layer_specs:
            band_mask = band(lo, hi)
            pts_band = grid[band_mask]
            if pts_band.shape[0] < 20:
                continue
            horiz = pts_band - (pts_band @ up)[:, None] * up
            hext = horiz.max(axis=0) - horiz.min(axis=0)
            if float(np.max(hext)) > 0.60:
                continue
            ys_b, xs_b = np.nonzero(band_mask)
            pad = 2
            gy0 = max(0, int(ys_b.min()) - pad)
            gy1 = min(grid.shape[0], int(ys_b.max()) + 1 + pad)
            gx0 = max(0, int(xs_b.min()) - pad)
            gx1 = min(grid.shape[1], int(xs_b.max()) + 1 + pad)
            shape_result = self.classifier.classify(
                grid[gy0:gy1, gx0:gx1], band_mask[gy0:gy1, gx0:gx1])
            layer_centers.append(self._object_center(
                pts_band, shape_result.facets, size))
        if not layer_centers:
            return None
        center = np.mean(np.stack(layer_centers), axis=0)

        ys, xs = np.nonzero(mask)
        x0, x1 = int(xs.min()), int(xs.max()) + 1
        y0, y1 = int(ys.min()), int(ys.max()) + 1
        pts = grid[valid_comp]
        _n, red_ratio, blue_ratio = self.segmenter.classify_color(
            label, mask, self.cfg.mixed_ratio_min, self.cfg.min_color_fraction)
        return Detection(
            index=0,
            color=color,
            shape=ShapeClass.CUBE,
            confidence=0.75,
            bbox=(x0, y0, x1 - x0, y1 - y0),
            area_px=int(np.count_nonzero(mask)),
            centroid_px=(float(xs.mean()), float(ys.mean())),
            centroid_xyz=center,
            distance_m=float(np.linalg.norm(center)),
            extent=pts.max(axis=0) - pts.min(axis=0),
            red_ratio=red_ratio,
            blue_ratio=blue_ratio,
            cube_size_m=h_top,
            size_class=ColorClass.UNKNOWN,
            size_matches=[],
            color_source='stack',
            stack_type=stack_type,
            stack_layers=layer_colors,
            tower_color=tower_color,
            stack_height_m=h_top,
            mask=mask,
        )

    # ================================================================== 单目标
    def _analyze(self, mask: np.ndarray, label: np.ndarray,
                 grid: np.ndarray, intr: CameraIntrinsics,
                 apply_depth_window: bool = True,
                 erode_color_mask: bool = False) -> Optional[Detection]:
        self._last_reject = ''
        area = int(np.count_nonzero(mask))
        if area < self.cfg.min_area_px:
            self._last_reject = 'too_small'
            return None

        z = grid[..., 2]
        zs = z[mask]
        finite = np.isfinite(zs)
        if int(np.count_nonzero(finite)) < 8:
            self._last_reject = 'too_few_points'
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
            self._last_reject = 'too_few_points'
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

        pts = grid[valid]
        centroid = np.median(pts, axis=0)
        distance = float(np.linalg.norm(centroid))
        extent = pts.max(axis=0) - pts.min(axis=0)
        # 先按尺寸淘汰，再拟合形状：超大组件不再白跑一次 RANSAC（R-001）
        if self.cfg.max_extent_m > 0.0 and float(np.max(extent)) > self.cfg.max_extent_m:
            self._last_reject = 'too_large'
            return None

        # 法向需要相邻像素，ROI 外扩 2 像素
        pad = 2
        gx0, gy0 = max(0, x0 - pad), max(0, y0 - pad)
        gx1, gy1 = min(grid.shape[1], x1 + pad), min(grid.shape[0], y1 + pad)
        shape_result = self.classifier.classify(grid[gy0:gy1, gx0:gx1],
                                                valid[gy0:gy1, gx0:gx1])

        color_mask = mask
        erode_px = int(self.cfg.depth.color_sample_erode_px)
        if erode_color_mask and erode_px > 0:
            k = 2 * erode_px + 1
            kernel = np.ones((k, k), dtype=np.uint8)
            eroded = cv2.erode(mask.astype(np.uint8), kernel) > 0
            if np.any(eroded):
                color_mask = eroded
        color_name, red_ratio, blue_ratio = self.segmenter.classify_color(
            label, color_mask, self.cfg.mixed_ratio_min,
            self.cfg.min_color_fraction)
        if color_name == 'mixed' and self._aspect((x0, y0, w, h)) > self.cfg.mixed_max_aspect:
            # 红蓝两块拼起来太狭长，通常不是「一个双色正方体」，取主要颜色
            color_name = 'red' if red_ratio >= blue_ratio else 'blue'
        try:
            color = ColorClass(color_name)
        except ValueError:
            color = ColorClass.UNKNOWN

        # 正方体尺寸：用主面片的平面内跨度估边长 + 长宽比，再和配置的三种尺寸比对
        cube_size = 0.0
        cube_aspect = 1.0
        size_class = ColorClass.UNKNOWN
        size_error = 0.0
        size_matches: List[str] = []
        if shape_result.shape == ShapeClass.CUBE:
            cube_size, cube_aspect = self._estimate_cube_size(
                pts, shape_result.facets)
            if cube_aspect <= self.cfg.cube_size_aspect_max:
                size_class, size_error, size_matches = self.cfg.cube_sizes.classify(
                    cube_size)
        elif (shape_result.shape == ShapeClass.UNKNOWN
              and color in (ColorClass.RED, ColorClass.BLUE, ColorClass.MIXED)
              and self.cfg.cube_sizes.configured()):
            # 尺寸兜底：形状拟合给不出结论时，若「正方形面 + 边长正好是配置的
            # 某一类」，仍按立方体发布（报告 L-002：分割出的真实方块常落在
            # unknown，靠边长把它救回来）。置信度压低，JSON 里 reason=size_rescue。
            size, aspect = self._estimate_cube_size(pts, shape_result.facets)
            if aspect <= self.cfg.cube_size_aspect_max:
                cls, err, matches = self.cfg.cube_sizes.classify(size)
                if matches:
                    shape_result.shape = ShapeClass.CUBE
                    shape_result.confidence = 0.55
                    shape_result.reason = 'size_rescue'
                    cube_size, cube_aspect = size, aspect
                    size_class, size_error, size_matches = cls, err, matches

        # 距离用「已知边长 + 可见面片」估计的物体中心（考虑转角），
        # 而不是可见点云的中位点（物体转动时后者会偏近）
        known_size = 0.0
        if size_matches:
            known_size = self.cfg.cube_sizes.size_of(ColorClass(size_matches[0]))
        elif size_class != ColorClass.UNKNOWN:
            known_size = self.cfg.cube_sizes.size_of(size_class)
        elif cube_size > 0.0:
            known_size = cube_size
        if shape_result.shape == ShapeClass.CUBE:
            centroid = self._object_center(pts, shape_result.facets, known_size)
            distance = float(np.linalg.norm(centroid))

        # 几何优先：尺寸唯一匹配某一类时，用它作为颜色类别（L-003）
        # 例：200 mm 的方块在 ROBOCON 里就是半红半蓝的塔顶，即使只看到红色一面。
        color_conflict = False
        color_source = 'rgb'
        if (shape_result.shape == ShapeClass.CUBE
                and self.cfg.cube_sizes.configured()
                and len(size_matches) == 1):
            geometry_color = ColorClass(size_matches[0])
            if geometry_color != color:
                color_conflict = True
                color_source = 'size'
                color = geometry_color

        # 双色类别必须和尺寸一致：尺寸不匹配 mixed 时，双色按主导颜色回退
        # （报告 L-003：35cm 的双色立方体不能发布成 20cm 的混色类型）
        if (color == ColorClass.MIXED
                and shape_result.shape == ShapeClass.CUBE
                and self.cfg.cube_sizes.configured()
                and 'mixed' not in size_matches):
            color = ColorClass.RED if red_ratio >= blue_ratio else ColorClass.BLUE
            color_conflict = True

        # 颜色置信度：纯色时看占比，双色时看弱侧占比
        if color == ColorClass.MIXED:
            color_conf = float(min(red_ratio, blue_ratio) / 0.5)
        elif color in (ColorClass.RED, ColorClass.BLUE):
            color_conf = float(max(red_ratio, blue_ratio))
        else:
            color_conf = 0.0
        if color_source == 'size':
            # 颜色由几何推出：用尺寸匹配度给一个保守置信度
            color_conf = max(color_conf,
                             float(np.clip(1.0 - size_error, 0.3, 0.95)))
        color_conf = float(np.clip(color_conf, 0.0, 1.0))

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
            cube_size_aspect=cube_aspect,
            color_conflict=color_conflict,
            color_source=color_source,
            mask=mask,
            shape_result=shape_result,
        )

    @staticmethod
    def _object_center(points: np.ndarray, facets: Sequence,
                       known_size_m: float) -> np.ndarray:
        """用可见面片 + 已知边长估计立方体中心（考虑物体转角）。

        每个可见面片的平面是 ``n·p = d``（n 指向相机，所以 d < 0）。立方体中心
        在该面片内侧 ``known_size/2`` 处，即满足 ``n·c = d - known_size/2``。
        取最多 3 个不同朝向的面片做最小二乘，再用一个很弱的弹簧把切向位置钉在
        可见点中位点上（lambda=0.01，只影响法向上的平移量）。

        这样即使物体转过角度、只看到一个面，距离也是到**中心**的，而不是到
        可见表面的中位点。
        """
        median = np.median(points, axis=0)
        if known_size_m <= 0.0 or not facets:
            return median
        planes = []
        cos_dup = math.cos(math.radians(15.0))
        for normal, offset, _ratio in facets:
            n = np.asarray(normal, dtype=float)
            norm = float(np.linalg.norm(n))
            if norm < 1e-9:
                continue
            n = n / norm
            d = float(offset)
            if d > 0.0:
                # 相机在原点，可见面的外法向应让相机落在外侧（d < 0）
                n, d = -n, -d
            if any(abs(float(n @ other)) > cos_dup for other, _ in planes):
                continue
            planes.append((n, d))
            if len(planes) >= 3:
                break
        if not planes:
            return median
        lam = 0.01
        matrix = lam * np.eye(3)
        rhs = lam * median
        half = 0.5 * float(known_size_m)
        for n, d in planes:
            matrix += np.outer(n, n)
            rhs += (d - half) * n
        try:
            return np.linalg.solve(matrix, rhs)
        except np.linalg.LinAlgError:
            return median

    @staticmethod
    def _estimate_cube_size(points: np.ndarray,
                            facets: Sequence) -> Tuple[float, float]:
        """估计正方体边长：返回 ``(边长, 长宽比)``。

        正方体任意一个面都是边长 × 边长；把整块点云投影到主面片所在平面，
        投影的**最小外接矩形**两条边都等于边长（普通 AABB 在方块转过角度时
        会偏大，最多偏大 √2 倍）。长宽比远大于 1 说明看到的是长条面
        （桌面碎片、墙），不能当成立方体。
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
                        hi, lo = max(e1, e2), min(e1, e2)
                        return hi, hi / lo
        span = np.ptp(points, axis=0)
        hi = float(span.max())
        lo = float(max(span.min(), 1e-6))
        return hi, hi / lo

    @staticmethod
    def _shift_image(image: np.ndarray, dy: int, dx: int) -> np.ndarray:
        """把图像平移 (dy, dx)，空出来的边缘填无效值（供跳变比较用）。"""
        fill = np.nan if image.dtype.kind == 'f' else 0
        out = np.full_like(image, fill)
        height, width = image.shape[:2]
        ys = slice(max(0, dy), height + min(0, dy))
        xs = slice(max(0, dx), width + min(0, dx))
        yd = slice(max(0, -dy), height + min(0, -dy))
        xd = slice(max(0, -dx), width + min(0, -dx))
        out[yd, xd] = image[ys, xs]
        return out

    @staticmethod
    def _shift_image_3d(image: np.ndarray, dy: int, dx: int) -> np.ndarray:
        out = np.full_like(image, np.nan)
        height, width = image.shape[:2]
        ys = slice(max(0, dy), height + min(0, dy))
        xs = slice(max(0, dx), width + min(0, dx))
        yd = slice(max(0, -dy), height + min(0, -dy))
        xd = slice(max(0, -dx), width + min(0, -dx))
        out[yd, xd] = image[ys, xs]
        return out

    @classmethod
    def _split_by_jump(cls, mask: np.ndarray, grid: np.ndarray,
                       jump_m: float) -> np.ndarray:
        """相邻像素三维距离超过 ``jump_m`` 时切断连通。

        用三维距离而不是单看深度差：墙面/地面掠射时深度变化也很快，只看深度
        会把它们切成碎片；真正的前景/背景边界三维距离很大。
        两侧像素都去掉，避免 8 邻域从 1 像素的缝里绕过去；闭运算填出来的
        无效像素（NaN）也按“断开”处理，防止桥接。
        """
        if jump_m <= 0.0:
            return mask
        mask_u8 = mask.astype(np.uint8)
        finite = np.isfinite(grid).all(axis=-1)
        safe = np.where((mask & finite)[..., None], grid, np.nan).astype(np.float32)
        jump_sq = float(jump_m) * float(jump_m)
        out = mask.copy()
        for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
            other = cls._shift_image_3d(safe, dy, dx)
            other_mask = cls._shift_image(mask_u8, dy, dx) > 0
            pair = mask & other_mask
            with np.errstate(invalid='ignore'):
                delta = safe - other
                # 比较平方距离，省掉 30 万像素的 sqrt
                dist_sq = np.einsum('...i,...i->...', delta, delta)
                jump = pair & (np.isnan(dist_sq) | (dist_sq > jump_sq))
            # 两侧都去掉：只去掉一侧会留下 1px 缝，8 邻域会从对角绕过去。
            # 注意要朝“邻点那侧”平移，方向和取邻点时相反
            jump_other = cls._shift_image(jump.astype(np.uint8), -dy, -dx) > 0
            out &= ~(jump | jump_other)
        return out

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
