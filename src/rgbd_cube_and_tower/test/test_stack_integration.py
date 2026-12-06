"""合成正面箱体：叠放/塔的分层、颜色与中心距离测试。

不依赖渲染器，直接在 z=2 m 处构造一个箱体正面：
- 支撑面在相机下方 1 m（光学系 Y 向下，up = -Y），高度 = 1.0 - y；
- 每层像素按高度区间填 label（1=红，2=蓝）；
- 调用 ``_analyze_stack`` 的完整分层逻辑。
"""

import numpy as np
import pytest

from rgbd_cube_and_tower.depth_first import CubeSizeSpec
from rgbd_cube_and_tower.detection import ColorClass
from rgbd_cube_and_tower.detector_core import DetectorConfig, DetectorCore


class _Model:
    """只用到 up 的支撑面替身。"""
    up = np.array([0.0, -1.0, 0.0])


def _scene(total_h, bands):
    """返回 (core, mask, heights, h_top, grid, label, model)。"""
    H, W = 800, 640
    fx = fy = 600.0
    cx, cy = 320.0, 240.0
    z = 2.0
    floor_y = 1.0
    top_y = floor_y - total_h
    u0 = int(round(cx - 0.175 / z * fx))
    u1 = int(round(cx + 0.175 / z * fx))
    v_top = int(round(cy + top_y / z * fy))
    v_base = int(round(cy + floor_y / z * fy))

    grid = np.full((H, W, 3), np.nan, np.float32)
    grid[v_top:v_base, u0:u1, 0] = ((np.arange(u0, u1) - cx) / fx * z)[None, :]
    grid[v_top:v_base, u0:u1, 1] = ((np.arange(v_top, v_base) - cy) / fy * z)[:, None]
    grid[v_top:v_base, u0:u1, 2] = z
    mask = np.zeros((H, W), bool)
    mask[v_top:v_base, u0:u1] = True

    row_height = floor_y - ((np.arange(v_top, v_base) - cy) / fy * z)
    label = np.zeros((H, W), np.uint8)
    for lo, hi, value in bands:
        rows = (row_height >= lo) & (row_height < hi)
        label[v_top:v_base, u0:u1][rows, :] = value
    label = np.ascontiguousarray(label)

    hmap = np.full((H, W), np.nan, np.float32)
    hmap[v_top:v_base, u0:u1] = row_height[:, None]
    heights = hmap[mask]
    h_top = float(np.percentile(heights, 99.5))

    core = DetectorCore(DetectorConfig(
        cube_sizes=CubeSizeSpec(red=0.35, blue=0.35, mixed=0.20)))
    return core, mask, heights, h_top, grid, label, _Model()


@pytest.mark.parametrize('bottom,top,expected', [
    (1, 2, 'red-blue'),
    (2, 1, 'blue-red'),
    (1, 1, 'red-red'),
    (2, 2, 'blue-blue'),
])
def test_two_layer_types(bottom, top, expected):
    core, mask, heights, h_top, grid, label, model = _scene(
        0.70, [(0.0, 0.35, bottom), (0.35, 0.71, top)])
    det = core._analyze_stack(mask, mask, heights, h_top, grid, label, model)
    assert det is not None
    assert det.stack_type == expected
    assert det.stack_height_m == pytest.approx(0.70, abs=0.02)
    assert det.stack_layers == [('red' if bottom == 1 else 'blue'),
                                ('red' if top == 1 else 'blue')]
    assert det.tower_color == ''
    assert det.color == (ColorClass.MIXED if bottom != top
                         else ColorClass.RED if bottom == 1
                         else ColorClass.BLUE)
    # 中心在正面上后方 0.175 m、高度一半处
    assert det.centroid_xyz[2] == pytest.approx(2.175, abs=0.02)
    assert det.centroid_xyz[1] == pytest.approx(0.65, abs=0.02)
    assert det.distance_m == pytest.approx(2.27, abs=0.05)


def test_tower_colour_comes_from_the_upper_half():
    # 底红、中蓝、小立方体上半红 -> 红塔
    core, mask, heights, h_top, grid, label, model = _scene(
        0.90, [(0.0, 0.35, 1), (0.35, 0.70, 2),
               (0.70, 0.80, 2), (0.80, 0.91, 1)])
    det = core._analyze_stack(mask, mask, heights, h_top, grid, label, model)
    assert det is not None
    assert det.stack_type == 'red-tower'
    assert det.tower_color == 'red'
    assert det.stack_layers == ['red', 'blue']
    assert det.stack_height_m == pytest.approx(0.90, abs=0.02)
    # 三层中心取平均：底 0.825、中 0.475、小立方体 0.20 -> 0.50
    assert det.centroid_xyz[1] == pytest.approx(0.50, abs=0.02)
    assert det.distance_m == pytest.approx(2.21, abs=0.05)


def test_tower_needs_a_pure_upper_half():
    # 上半红蓝各半 -> 取占比大的一侧；全灰 -> 丢弃
    core, mask, heights, h_top, grid, label, model = _scene(
        0.90, [(0.0, 0.35, 1), (0.35, 0.70, 2),
               (0.70, 0.80, 2), (0.80, 0.91, 1)])
    det = core._analyze_stack(mask, mask, heights, h_top, grid, label, model)
    assert det is not None

    # 上半完全无颜色 -> 丢弃
    core, mask, heights, h_top, grid, label, model = _scene(
        0.90, [(0.0, 0.35, 1), (0.35, 0.70, 2),
               (0.70, 0.80, 2), (0.80, 0.91, 0)])
    assert core._analyze_stack(mask, mask, heights, h_top, grid, label, model) is None


def _offset_scene(top_offset_m=0.15):
    """两层各自一个矩形：上层相对下层横向偏移 top_offset_m（允许错位）。"""
    H, W = 800, 640
    fx = fy = 600.0
    cx, cy = 320.0, 240.0
    z = 2.0
    floor_y = 1.0
    half = 0.175
    v_top = int(round(cy + (floor_y - 0.70) / z * fy))
    v_mid = int(round(cy + (floor_y - 0.35) / z * fy))
    v_base = int(round(cy + floor_y / z * fy))
    grid = np.full((H, W, 3), np.nan, np.float32)
    mask = np.zeros((H, W), bool)
    label = np.zeros((H, W), np.uint8)
    for v0, v1, shift, value in ((v_top, v_mid, top_offset_m, 2),
                                 (v_mid, v_base, 0.0, 1)):
        u0 = int(round(cx + (-half + shift) / z * fx))
        u1 = int(round(cx + (half + shift) / z * fx))
        grid[v0:v1, u0:u1, 0] = ((np.arange(u0, u1) - cx) / fx * z)[None, :]
        grid[v0:v1, u0:u1, 1] = ((np.arange(v0, v1) - cy) / fy * z)[:, None]
        grid[v0:v1, u0:u1, 2] = z
        mask[v0:v1, u0:u1] = True
        label[v0:v1, u0:u1] = value
    hmap = np.where(mask, floor_y - grid[..., 1], np.nan).astype(np.float32)
    heights = hmap[mask]
    h_top = float(np.percentile(heights, 99.5))
    core = DetectorCore(DetectorConfig(
        cube_sizes=CubeSizeSpec(red=0.35, blue=0.35, mixed=0.20)))
    return core, mask, heights, h_top, grid, label, _Model()


def test_offset_between_layers_is_allowed():
    """上下层横向错位 0.15 m 时仍应识别，中心取两层中心平均。"""
    core, mask, heights, h_top, grid, label, model = _offset_scene(0.15)
    det = core._analyze_stack(mask, mask, heights, h_top, grid, label, model)
    assert det is not None
    assert det.stack_type == 'red-blue'
    # 底层中心 x=0，上层中心 x=0.15 -> 平均 x=0.075
    assert det.centroid_xyz[0] == pytest.approx(0.075, abs=0.02)
    assert det.centroid_xyz[1] == pytest.approx(0.65, abs=0.02)
    assert det.distance_m == pytest.approx(2.27, abs=0.06)
