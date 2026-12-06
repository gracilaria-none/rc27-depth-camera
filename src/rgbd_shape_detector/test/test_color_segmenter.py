"""颜色分割单元测试。"""

import numpy as np
import pytest

from rgbd_shape_detector.color_segmenter import (ColorSegmentConfig,
                                                 ColorSegmenter)


def _blank(w=200, h=150):
    img = np.zeros((h, w, 3), dtype=np.uint8)
    img[:] = (60, 60, 60)
    return img


def test_red_and_blue_masks():
    img = _blank()
    img[30:80, 20:70] = (220, 40, 40)      # 红
    img[30:80, 110:170] = (40, 60, 210)    # 蓝
    seg = ColorSegmenter(ColorSegmentConfig()).segment(img)
    assert seg.red[50, 40] and not seg.blue[50, 40]
    assert seg.blue[50, 140] and not seg.red[50, 140]
    assert not seg.union[10, 10]
    assert np.count_nonzero(seg.red) > 1500
    assert np.count_nonzero(seg.blue) > 2500


def test_mixed_object_ratio():
    img = _blank()
    img[40:100, 40:80] = (40, 60, 210)     # 左半蓝
    img[40:100, 80:120] = (220, 40, 40)    # 右半红
    seg = ColorSegmenter(ColorSegmentConfig()).segment(img)
    mask = np.zeros(img.shape[:2], dtype=bool)
    mask[40:100, 40:120] = True
    name, red_ratio, blue_ratio = ColorSegmenter().classify_color(seg.label, mask)
    assert name == 'mixed', (name, red_ratio, blue_ratio)
    assert 0.4 < red_ratio < 0.6
    assert 0.4 < blue_ratio < 0.6


def test_pure_blue_and_red_colors():
    img = _blank()
    img[40:100, 40:100] = (220, 40, 40)
    seg = ColorSegmenter(ColorSegmentConfig()).segment(img)
    name, red_ratio, _ = ColorSegmenter().classify_color(seg.label, seg.red)
    assert name == 'red' and red_ratio > 0.99


def test_gray_and_white_not_detected():
    img = np.zeros((100, 100, 3), dtype=np.uint8)
    img[:] = (200, 200, 200)
    seg = ColorSegmenter(ColorSegmentConfig()).segment(img)
    assert not seg.union.any()


def test_flat_parameter_lists_are_accepted():
    cfg = ColorSegmentConfig(red_hue_ranges=[0, 12, 165, 180],
                             blue_hue_ranges=[95, 135])
    assert cfg.red_hue_ranges == [(0, 12), (165, 180)]
    assert cfg.blue_hue_ranges == [(95, 135)]


def test_dark_red_is_still_red():
    img = _blank()
    img[40:100, 40:100] = (95, 18, 22)     # 暗红（V 只有 95）
    seg = ColorSegmenter(ColorSegmentConfig()).segment(img)
    assert seg.red[70, 70]


def test_color_ratios_use_total_pixels():
    """分母是候选总像素：4/400 个红像素不能判成纯红（报告 L-004）。"""
    label = np.zeros((20, 20), dtype=np.uint8)
    label[:2, :2] = 1                       # 4 个红像素
    mask = np.ones((20, 20), dtype=bool)    # 候选 400 像素
    red, blue = ColorSegmenter.color_ratios(label, mask)
    assert red == pytest.approx(4 / 400)
    assert blue == pytest.approx(0.0)
    name, _, _ = ColorSegmenter().classify_color(label, mask)
    assert name == 'unknown'
    # 给足彩色像素就能正常判红
    mask2 = np.zeros((20, 20), dtype=bool)
    mask2[:10] = True                       # 200 像素，其中 4 个红
    name2, red2, _ = ColorSegmenter().classify_color(label, mask2, min_color_fraction=0.01)
    assert name2 == 'red' and red2 == pytest.approx(4 / 200)
