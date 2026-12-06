"""深度优先模式的测试：场地本身有色时，靠深度找方块、再用 RGB 上色。

场景按 ROBOCON 2026「女娲补天」摆：地面 0.5m 以下，红/蓝 350mm 塔基、
200mm 半红半蓝塔顶；地面再涂上场地的红/蓝区域（模拟启动区/重试区）。
"""

import numpy as np
import pytest

from rgbd_shape_detector.detection import ColorClass, ShapeClass
from rgbd_shape_detector.depth_first import (CubeSizeSpec, DepthFirstConfig,
                                             SupportPlane, SupportPlaneModel)
from rgbd_shape_detector.detector_core import DetectorConfig, DetectorCore
from rgbd_shape_detector.geometry import CameraIntrinsics
from rgbd_shape_detector.render import Scene, SceneObject, render_scene

INTR = CameraIntrinsics(fx=608.45, fy=607.50, cx=316.81, cy=242.29,
                        width=640, height=480)
GROUND_Y = 0.5                     # 相机离地 0.5m，和真实机器人差不多
SIZES = CubeSizeSpec(red=0.35, blue=0.35, mixed=0.20, tolerance=0.25,
                     require_match=True)
DEPTH_CFG = DepthFirstConfig(object_min_height_m=0.03)


def robocon_scene() -> Scene:
    return Scene(objects=[
        SceneObject('cube', 'red', (-0.55, 0.325, 2.00), 0.35, (0.0, 0.45, 0.0)),
        SceneObject('cube', 'blue', (0.50, 0.325, 2.30), 0.35, (0.0, -0.50, 0.0)),
        SceneObject('cube', 'mixed', (0.00, 0.400, 1.55), 0.20, (0.0, 0.20, 0.0)),
    ], ground=True, ground_y=GROUND_Y)


def floor_mask(depth_m: np.ndarray) -> np.ndarray:
    """按深度找地面像素。"""
    h, w = depth_m.shape
    v, u = np.mgrid[0:h, 0:w]
    dy = (v - INTR.cy) / INTR.fy
    with np.errstate(divide='ignore', invalid='ignore'):
        ground_z = GROUND_Y / dy
    return (dy > 1e-3) & np.isfinite(depth_m) & (ground_z < 3.0) \
        & (np.abs(depth_m - ground_z) < 0.03)


def paint_field_colors(rgb: np.ndarray, depth_m: np.ndarray) -> np.ndarray:
    """把地面涂成场地的红/蓝：左三分之一红、右三分之一蓝（只涂地面）。"""
    out = rgb.copy()
    _, w = depth_m.shape
    floor = floor_mask(depth_m)
    _, u = np.meshgrid(np.arange(depth_m.shape[1]), np.arange(depth_m.shape[0]))         if False else np.mgrid[0:depth_m.shape[0], 0:depth_m.shape[1]]
    out[floor & (u < w // 3)] = (223, 34, 34)      # 场地红 223-34-34
    out[floor & (u > 2 * w // 3)] = (50, 0, 255)   # 场地蓝 50-0-255
    return out


def paint_zone_next_to(rgb: np.ndarray, depth_m: np.ndarray,
                       bbox, color, pad: int = 25) -> np.ndarray:
    """在某个方块周围的地面涂一块场地色（模拟方块紧挨着红/蓝启动区）。"""
    out = rgb.copy()
    floor = floor_mask(depth_m)
    x, y, w, h = bbox
    zone = np.zeros(depth_m.shape, dtype=bool)
    zone[max(0, y - pad):y + h + pad, max(0, x - pad):x + w + pad] = True
    out[zone & floor] = color
    return out


def project(xyz) -> tuple:
    x, y, z = xyz
    return (INTR.fx * x / z + INTR.cx, INTR.fy * y / z + INTR.cy)


def find_at(detections, uv):
    u, v = uv
    for det in detections:
        x, y, w, h = det.bbox
        if x <= u < x + w and y <= v < y + h:
            if det.mask is not None and det.mask[int(v), int(u)]:
                return det
    return None


def depth_config(**overrides) -> DetectorConfig:
    cfg = DetectorConfig(
        detection_mode='depth',
        cube_sizes=SIZES,
        depth=DEPTH_CFG,
        min_area_px=150,
    )
    for key, value in overrides.items():
        setattr(cfg, key, value)
    return cfg


# ================================================================ 支撑平面
def test_support_model_heights_two_levels():
    """两层支撑面（地面 0.5m、L1 0.9m）上点的高度应相对各自层面计算。"""
    up = np.array([0.0, -1.0, 0.0])
    model = SupportPlaneModel(up=up, planes=[
        SupportPlane(normal=up, d=-0.5),     # 地面 y=0.5
        SupportPlane(normal=up, d=-0.9),     # L1  y=0.9
    ])
    points = np.array([
        [0.0, 0.50, 2.0],    # 地面 -> 0
        [0.0, 0.90, 2.0],    # L1   -> 0
        [0.0, 0.15, 2.0],    # 地面上 0.35m 的方块顶
        [0.0, 0.55, 2.0],    # L1 上 0.35m
    ])
    heights = model.heights(points)
    assert heights[0] == pytest.approx(0.0, abs=1e-6)
    assert heights[1] == pytest.approx(0.0, abs=1e-6)
    assert heights[2] == pytest.approx(0.35, abs=1e-6)
    assert heights[3] == pytest.approx(0.35, abs=1e-6)


def test_support_model_none_without_floor():
    """只有竖直墙面时不应误判为支撑面。"""
    from rgbd_shape_detector.depth_first import fit_support_model
    # 一堵竖直的“墙”，法向水平
    rng = np.random.default_rng(0)
    x = rng.uniform(-1, 1, 4000)
    y = rng.uniform(-0.5, 0.5, 4000)
    z = np.full(4000, 2.0) + rng.normal(0, 0.002, 4000)
    points = np.stack([x, y, z], axis=1)
    model = fit_support_model(points, DEPTH_CFG, np.random.default_rng(1))
    assert model is None


# ================================================================ 尺寸判类
def test_cube_size_spec():
    spec = CubeSizeSpec(red=0.35, blue=0.35, mixed=0.20, tolerance=0.25)
    color, err, matched = spec.classify(0.35)
    assert color == ColorClass.UNKNOWN          # 红蓝同尺寸，尺寸无法区分
    assert sorted(matched) == ['blue', 'red'] and err == pytest.approx(0.0)
    color, err, matched = spec.classify(0.20)
    assert color == ColorClass.MIXED and matched == ['mixed']
    color, err, matched = spec.classify(0.50)
    assert color == ColorClass.UNKNOWN and matched == []
    assert spec.classify(0.0)[0] == ColorClass.UNKNOWN


# ================================================================ 端到端
def test_field_color_confuses_color_mode():
    """反例：蓝方块紧挨着红色场地时，纯颜色模式会把它染成双色/丢掉。"""
    scene = robocon_scene()
    rgb, depth_mm = render_scene(scene, INTR, seed=21)
    depth_m = depth_mm.astype(np.float32) / 1000.0
    blue_obj = scene.objects[1]
    blue_px = project(blue_obj.xyz)
    painted = paint_field_colors(rgb, depth_m)
    # 在蓝方块周围的地面上再涂一块场地红
    bbox = (int(blue_px[0]) - 60, int(blue_px[1]) - 60, 120, 120)
    painted = paint_zone_next_to(painted, depth_m, bbox, (223, 34, 34))

    dets = DetectorCore(DetectorConfig(detection_mode='color')).detect(
        painted, depth_m, INTR)
    blue_det = find_at(dets, blue_px)
    assert blue_det is None or blue_det.color != ColorClass.BLUE, (
        '颜色模式下蓝方块本应被旁边的场地红污染，实际仍然判成蓝色：'
        f'{[d.color.value for d in dets]}')


def test_depth_mode_sees_only_blocks_on_colored_floor():
    """深度优先：同样的画面只报 3 个方块，颜色/尺寸都对。"""
    scene = robocon_scene()
    rgb, depth_mm = render_scene(scene, INTR, seed=21)
    depth_m = depth_mm.astype(np.float32) / 1000.0
    blue_px = project(scene.objects[1].xyz)
    painted = paint_field_colors(rgb, depth_m)
    painted = paint_zone_next_to(
        painted, depth_m,
        (int(blue_px[0]) - 60, int(blue_px[1]) - 60, 120, 120), (223, 34, 34))

    core = DetectorCore(depth_config())
    dets = core.detect(painted, depth_m, INTR)
    assert core.last_status == 'ok'
    assert len(dets) == 3, [(d.shape.value, d.color.value, d.bbox) for d in dets]

    for obj in scene.objects:
        det = find_at(dets, project(obj.xyz))
        assert det is not None, f'未找到 {obj.color} 方块 {obj.xyz}'
        assert det.shape == ShapeClass.CUBE
        assert det.color == ColorClass(obj.color), \
            f'{obj.color}: 颜色判成 {det.color.value} ' \
            f'(red={det.red_ratio:.2f}, blue={det.blue_ratio:.2f})'
        assert det.cube_size_m == pytest.approx(obj.size, rel=0.15), \
            f'{obj.color}: 估出边长 {det.cube_size_m:.3f}，真实 {obj.size}'
        if obj.color == 'mixed':
            assert det.size_class == ColorClass.MIXED
        else:
            # 红蓝同尺寸时尺寸无法区分，交给 RGB
            assert det.size_class == ColorClass.UNKNOWN
            assert sorted(det.size_matches) == ['blue', 'red']


def test_depth_mode_size_gate_rejects_wrong_sized_box():
    """边长对不上任何一类的方块（0.28m，容差 10%）应被丢弃。"""
    scene = Scene(objects=[
        SceneObject('cube', 'red', (-0.50, 0.36, 2.10), 0.28, (0.0, 0.3, 0.0)),
        SceneObject('cube', 'mixed', (0.55, 0.40, 1.60), 0.20, (0.0, 0.2, 0.0)),
    ], ground=True, ground_y=GROUND_Y)
    rgb, depth_mm = render_scene(scene, INTR, seed=5)
    depth_m = depth_mm.astype(np.float32) / 1000.0

    strict = depth_config()
    strict.cube_sizes = CubeSizeSpec(red=0.35, blue=0.35, mixed=0.20,
                                     tolerance=0.10, require_match=True)
    dets = DetectorCore(strict).detect(rgb, depth_m, INTR)
    assert len(dets) == 1, [(d.color.value, round(d.cube_size_m, 3)) for d in dets]
    assert dets[0].color == ColorClass.MIXED
    assert dets[0].cube_size_m == pytest.approx(0.20, rel=0.12)

    # 关掉尺寸门槛，0.28m 的方块也会留在结果里
    loose = depth_config()
    loose.cube_sizes = CubeSizeSpec(red=0.35, blue=0.35, mixed=0.20,
                                    tolerance=0.10, require_match=False)
    dets = DetectorCore(loose).detect(rgb, depth_m, INTR)
    assert len(dets) == 2, [(d.color.value, round(d.cube_size_m, 3)) for d in dets]


def test_depth_mode_detects_sphere_without_size_gate():
    """五色石（球）不受方块尺寸门槛影响。"""
    scene = Scene(objects=[
        SceneObject('sphere', 'red', (0.0, 0.30, 1.60), 0.20),
    ], ground=True, ground_y=GROUND_Y)
    rgb, depth_mm = render_scene(scene, INTR, seed=8)
    depth_m = depth_mm.astype(np.float32) / 1000.0
    dets = DetectorCore(depth_config()).detect(rgb, depth_m, INTR)
    assert len(dets) == 1
    assert dets[0].shape == ShapeClass.SPHERE
    assert dets[0].cube_size_m == 0.0


def test_depth_mode_reports_no_support_plane():
    """看不到地面时明确报状态，而不是硬凑结果。"""
    scene = Scene(objects=[
        SceneObject('cube', 'red', (0.0, 0.0, 1.2), 0.20),
    ], ground=False)
    rgb, depth_mm = render_scene(scene, INTR, seed=9)
    depth_m = depth_mm.astype(np.float32) / 1000.0
    core = DetectorCore(depth_config())
    assert core.detect(rgb, depth_m, INTR) == []
    assert core.last_status == 'no_support_plane'


def test_geometry_first_20cm_red_becomes_mixed():
    """200mm 只匹配 mixed：几何优先把它判成混色塔顶（报告 L-003）。"""
    scene = Scene(objects=[
        SceneObject('cube', 'red', (0.0, 0.40, 1.60), 0.20, (0.0, 0.2, 0.0)),
    ], ground=True, ground_y=GROUND_Y)
    rgb, depth_mm = render_scene(scene, INTR, seed=7)
    depth_m = depth_mm.astype(np.float32) / 1000.0
    dets = DetectorCore(depth_config()).detect(rgb, depth_m, INTR)
    assert len(dets) == 1, [(d.shape.value, d.color.value) for d in dets]
    det = dets[0]
    assert det.shape == ShapeClass.CUBE
    assert det.cube_size_m == pytest.approx(0.20, rel=0.15)
    assert det.size_matches == ['mixed']
    assert det.color == ColorClass.MIXED
    assert det.color_conflict is True
    assert det.color_source == 'size'
