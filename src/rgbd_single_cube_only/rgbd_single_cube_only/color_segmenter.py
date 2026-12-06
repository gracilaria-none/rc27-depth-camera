"""颜色分割：红 / 蓝 / 红蓝双色。

只用 OpenCV 的 HSV 阈值 + 形态学，输出三张 mask 和一张标签图：

* ``label == 0`` 背景
* ``label == 1`` 红
* ``label == 2`` 蓝

红蓝双色正方体在阈值上会被分成「红块 + 蓝块」两片；
本模块只负责给出两种颜色各自的像素，合并成「一个物体」由
:mod:`rgbd_single_cube_only.detector_core` 完成。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, List, Sequence, Tuple

import cv2
import numpy as np

HueRange = Tuple[int, int]


def _normalize_ranges(ranges: Sequence[int] | Sequence[Sequence[int]]) -> List[HueRange]:
    """把 [0,12,165,180] 或 [(0,12),(165,180)] 统一成 [(0,12),(165,180)]。"""
    if len(ranges) == 0:
        return []
    first = ranges[0]
    if isinstance(first, (list, tuple, np.ndarray)):
        out = [(int(r[0]), int(r[1])) for r in ranges]  # type: ignore[index]
    else:
        flat = [int(v) for v in ranges]  # type: ignore[arg-type]
        if len(flat) % 2 != 0:
            raise ValueError(f'色相范围必须是偶数个数字，收到 {flat}')
        out = [(flat[i], flat[i + 1]) for i in range(0, len(flat), 2)]
    for lo, hi in out:
        if not (0 <= lo <= 180 and 0 <= hi <= 180) or lo > hi:
            raise ValueError(f'非法色相范围 ({lo}, {hi})，OpenCV 的 H 取值 0..180')
    return out


@dataclass
class ColorSegmentConfig:
    """颜色分割参数。OpenCV HSV：H∈[0,180]，S,V∈[0,255]。"""

    red_hue_ranges: Sequence[HueRange] = ((0, 12), (165, 180))
    blue_hue_ranges: Sequence[HueRange] = ((95, 135),)
    sat_min: int = 90
    val_min: int = 40
    sat_max: int = 255
    val_max: int = 255
    open_kernel: int = 3      # 开运算，去噪点
    close_kernel: int = 5     # 闭运算，补空洞（也能把红蓝两半连起来）
    min_area_px: int = 150

    def __post_init__(self) -> None:
        self.red_hue_ranges = _normalize_ranges(self.red_hue_ranges)
        self.blue_hue_ranges = _normalize_ranges(self.blue_hue_ranges)


@dataclass
class Segmentation:
    red: np.ndarray
    blue: np.ndarray
    union: np.ndarray
    label: np.ndarray          # uint8: 0/1/2


class ColorSegmenter:
    """HSV 红蓝分割器。"""

    def __init__(self, config: ColorSegmentConfig | None = None) -> None:
        self.config = config or ColorSegmentConfig()
        self._open = None
        self._close = None
        if self.config.open_kernel and self.config.open_kernel > 0:
            k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                          (self.config.open_kernel, self.config.open_kernel))
            self._open = k
        if self.config.close_kernel and self.config.close_kernel > 0:
            k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                          (self.config.close_kernel, self.config.close_kernel))
            self._close = k

    # ------------------------------------------------------------------ 工具
    def _hue_mask(self, hsv: np.ndarray, ranges: Iterable[HueRange]) -> np.ndarray:
        lo = np.array([0, self.config.sat_min, self.config.val_min], dtype=np.uint8)
        hi = np.array([180, self.config.sat_max, self.config.val_max], dtype=np.uint8)
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for h0, h1 in ranges:
            lo[0], hi[0] = h0, h1
            mask |= cv2.inRange(hsv, lo, hi)
        return mask

    @staticmethod
    def color_ratios(label: np.ndarray, mask: np.ndarray) -> Tuple[float, float]:
        """红/蓝像素占 ``mask`` **总像素** 的比例（分母包含未着色像素）。

        旧实现用红+蓝像素作分母：候选里只有 4 个红像素、74 个灰色像素时
        也会得到 ``red_ratio=1.0``。改用总像素后，颜色必须有足够占比才成立。
        """
        m = np.asarray(mask, dtype=bool)
        total = int(np.count_nonzero(m))
        if total == 0:
            return 0.0, 0.0
        red = int(np.count_nonzero((label == 1) & m))
        blue = int(np.count_nonzero((label == 2) & m))
        return red / total, blue / total

    def classify_color(self, label: np.ndarray, mask: np.ndarray,
                       mixed_ratio_min: float = 0.10,
                       min_color_fraction: float = 0.15) -> Tuple[str, float, float]:
        """按像素占比给出 red / blue / mixed；彩色占比不足时返回 unknown。"""
        red_ratio, blue_ratio = self.color_ratios(label, mask)
        if red_ratio + blue_ratio < min_color_fraction:
            return 'unknown', red_ratio, blue_ratio
        if red_ratio >= mixed_ratio_min and blue_ratio >= mixed_ratio_min:
            return 'mixed', red_ratio, blue_ratio
        if red_ratio > blue_ratio:
            return 'red', red_ratio, blue_ratio
        return 'blue', red_ratio, blue_ratio

    # ------------------------------------------------------------------ 主流程
    def segment(self, rgb: np.ndarray) -> Segmentation:
        """RGB uint8 (H,W,3) -> Segmentation。"""
        if rgb.ndim != 3 or rgb.shape[2] < 3:
            raise ValueError(f'期望 RGB 图像 (H,W,3)，收到 {rgb.shape}')
        rgb = np.ascontiguousarray(rgb[..., :3])
        if rgb.dtype != np.uint8:
            rgb = np.clip(rgb, 0, 255).astype(np.uint8)

        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        red = self._hue_mask(hsv, self.config.red_hue_ranges)
        blue = self._hue_mask(hsv, self.config.blue_hue_ranges)

        if self._open is not None:
            red = cv2.morphologyEx(red, cv2.MORPH_OPEN, self._open)
            blue = cv2.morphologyEx(blue, cv2.MORPH_OPEN, self._open)

        union = cv2.bitwise_or(red, blue)
        if self._close is not None:
            union = cv2.morphologyEx(union, cv2.MORPH_CLOSE, self._close)
        # 闭运算后 union 可能包含原本未判色的空洞像素，
        # 但这些像素在 label 里仍是 0，不会影响红蓝占比。

        label = np.zeros(union.shape, dtype=np.uint8)
        label[red > 0] = 1
        label[(blue > 0) & (red == 0)] = 2
        return Segmentation(red=red > 0, blue=blue > 0, union=union > 0, label=label)

    def mask_area(self, mask: np.ndarray) -> int:
        return int(np.count_nonzero(mask))
