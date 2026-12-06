"""把检测结果画到彩色图上（OpenCV，输出 BGR）。"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Optional, Sequence

import cv2
import numpy as np

from .detection import ColorClass, Detection, ShapeClass

COLOR_BGR: Dict[ColorClass, tuple] = {
    ColorClass.RED: (40, 40, 235),
    ColorClass.BLUE: (235, 90, 40),
    ColorClass.MIXED: (210, 60, 190),
    ColorClass.UNKNOWN: (200, 200, 200),
}

_CN_COLOR = {ColorClass.RED: '红', ColorClass.BLUE: '蓝',
             ColorClass.MIXED: '红蓝', ColorClass.UNKNOWN: '?'}
_CN_SHAPE = {ShapeClass.CUBE: '正方体', ShapeClass.SPHERE: '球体',
             ShapeClass.UNKNOWN: '未知'}


@dataclass
class AnnotatorConfig:
    font_scale: float = 0.48
    thickness: int = 1
    draw_contour: bool = True
    draw_bbox: bool = True
    draw_centroid: bool = True
    draw_text: bool = True
    draw_header: bool = True
    text_chinese: bool = False   # 中文需要 OpenCV 带 freetype；默认用英文更稳妥


class Annotator:
    """在 RGB 图上叠加检测结果，返回 BGR 图像。"""

    def __init__(self, config: Optional[AnnotatorConfig] = None) -> None:
        self.cfg = config or AnnotatorConfig()

    # ------------------------------------------------------------------ 文本
    def _label(self, det: Detection) -> str:
        if det.stack_type:
            if det.tower_color:
                kind = f'tower/{det.tower_color}'
            else:
                kind = f'stack/{det.stack_type}'
            return (f'#{det.index} {kind} {det.distance_m:.2f}m '
                    f'{det.confidence * 100:.0f}%')
        if self.cfg.text_chinese:
            color, shape = _CN_COLOR[det.color], _CN_SHAPE[det.shape]
            return f'#{det.index} {shape}/{color} {det.distance_m:.2f}m {det.confidence * 100:.0f}%'
        shape = det.shape.value
        color = det.color.value
        return (f'#{det.index} {shape}/{color} {det.distance_m:.2f}m '
                f'{det.confidence * 100:.0f}%')

    def _put_label(self, img: np.ndarray, text: str, x: int, y: int,
                   color: tuple) -> None:
        font = cv2.FONT_HERSHEY_SIMPLEX
        scale = self.cfg.font_scale
        thick = self.cfg.thickness
        (tw, th), baseline = cv2.getTextSize(text, font, scale, thick)
        top = max(0, y - th - baseline - 5)
        left = max(0, min(x, img.shape[1] - tw - 6))
        cv2.rectangle(img, (left, top), (left + tw + 4, top + th + baseline + 4),
                      color, -1, cv2.LINE_AA)
        cv2.putText(img, text, (left + 2, top + th + 2), font, scale,
                    (255, 255, 255), thick, cv2.LINE_AA)

    # ------------------------------------------------------------------ 主流程
    def draw(self, rgb: np.ndarray, detections: Sequence[Detection],
             header: Optional[str] = None) -> np.ndarray:
        img = cv2.cvtColor(np.ascontiguousarray(rgb), cv2.COLOR_RGB2BGR)

        for det in detections:
            color = COLOR_BGR.get(det.color, COLOR_BGR[ColorClass.UNKNOWN])
            x, y, w, h = det.bbox

            if self.cfg.draw_contour and det.mask is not None:
                contours, _ = cv2.findContours(det.mask.astype(np.uint8),
                                               cv2.RETR_EXTERNAL,
                                               cv2.CHAIN_APPROX_SIMPLE)
                cv2.drawContours(img, contours, -1, color, 2, cv2.LINE_AA)
            if self.cfg.draw_bbox:
                cv2.rectangle(img, (x, y), (x + w, y + h), color,
                              max(1, self.cfg.thickness), cv2.LINE_AA)
            if self.cfg.draw_centroid:
                cx, cy = int(round(det.centroid_px[0])), int(round(det.centroid_px[1]))
                cv2.drawMarker(img, (cx, cy), color, cv2.MARKER_CROSS, 12, 1, cv2.LINE_AA)
            if self.cfg.draw_text:
                self._put_label(img, self._label(det), x, y - 6, color)

        if self.cfg.draw_header and header:
            self._draw_header(img, header)
        return img

    def _draw_header(self, img: np.ndarray, text: str) -> None:
        font = cv2.FONT_HERSHEY_SIMPLEX
        scale = max(0.45, self.cfg.font_scale)
        (tw, th), baseline = cv2.getTextSize(text, font, scale, 1)
        overlay = img.copy()
        cv2.rectangle(overlay, (0, 0), (tw + 12, th + baseline + 10), (0, 0, 0), -1)
        cv2.addWeighted(overlay, 0.55, img, 0.45, 0.0, img)
        cv2.putText(img, text, (6, th + 4), font, scale, (240, 240, 240), 1, cv2.LINE_AA)
