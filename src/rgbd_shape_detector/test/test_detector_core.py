"""端到端测试：合成 RGB-D -> DetectorCore -> 颜色/形状/合并。"""

import cv2
import numpy as np
import pytest

from rgbd_shape_detector.color_segmenter import ColorSegmentConfig
from rgbd_shape_detector.detection import ColorClass, ShapeClass
from rgbd_shape_detector.detector_core import DetectorConfig, DetectorCore
from rgbd_shape_detector.geometry import CameraIntrinsics
from rgbd_shape_detector.render import default_scene, render_scene

INTR = CameraIntrinsics(fx=608.45, fy=607.50, cx=316.81, cy=242.29,
                        width=640, height=480)


def project(intr, xyz):
    x, y, z = xyz
    return (intr.fx * x / z + intr.cx, intr.fy * y / z + intr.cy)


def find_at(detections, uv):
    u, v = uv
    for det in detections:
        x, y, w, h = det.bbox
        if x <= u < x + w and y <= v < y + h:
            return det
    return None


def test_default_scene_all_objects():
    """默认场景：红正方体、蓝球、红蓝双色正方体、红球。"""
    scene = default_scene()
    rgb, depth_mm = render_scene(scene, INTR, seed=11)
    depth_m = depth_mm.astype(np.float32) / 1000.0
    detections = DetectorCore(DetectorConfig()).detect(rgb, depth_m, INTR)

    assert len(detections) == len(scene.objects), \
        [(d.shape.value, d.color.value, d.bbox) for d in detections]

    for obj in scene.objects:
        det = find_at(detections, project(INTR, obj.xyz))
        assert det is not None, f'未找到 {obj.shape}/{obj.color} {obj.xyz}'
        assert det.shape == ShapeClass(obj.shape), \
            f'{obj.shape}/{obj.color}: 判成 {det.shape.value} ' \
            f'reason={det.shape_result.reason}'
        assert det.color == ColorClass(obj.color), \
            f'{obj.shape}/{obj.color}: 颜色判成 {det.color.value} ' \
            f'(red={det.red_ratio:.2f}, blue={det.blue_ratio:.2f})'


def test_tilted_cube_is_cube():
    """斜着放（两个面可见）的正方体仍应判为正方体。"""
    from rgbd_shape_detector.render import Scene, SceneObject
    scene = Scene(objects=[SceneObject('cube', 'red', (0.0, 0.10, 0.55), 0.06,
                                       (0.15, 0.10, 0.78))])
    rgb, depth_mm = render_scene(scene, INTR, seed=5)
    dets = DetectorCore(DetectorConfig()).detect(rgb, depth_mm.astype(np.float32) / 1000, INTR)
    assert len(dets) == 1
    assert dets[0].shape == ShapeClass.CUBE, dets[0].shape_result.reason
    assert dets[0].color == ColorClass.RED


def test_merge_red_blue_halves_into_mixed_cube():
    """红蓝两半之间有 8px 缝（未被形态学闭运算连上）时，靠 bbox 邻近合成一个物体。"""
    w, h = 320, 240
    intr = CameraIntrinsics(fx=300.0, fy=300.0, cx=160.0, cy=120.0,
                            width=w, height=h)
    rgb = np.full((h, w, 3), 60, dtype=np.uint8)
    rgb[90:150, 110:135] = (40, 60, 210)   # 左半蓝
    rgb[90:150, 143:168] = (220, 40, 40)   # 右半红（缝 8px）
    depth = np.full((h, w), 0.600, dtype=np.float32)

    dets = DetectorCore(DetectorConfig()).detect(rgb, depth, intr)
    assert len(dets) == 1, [(d.color.value, d.bbox) for d in dets]
    assert dets[0].color == ColorClass.MIXED
    assert dets[0].shape == ShapeClass.CUBE
    assert dets[0].merged_parts == 2


def test_touching_halves_are_one_mixed_object():
    """紧贴的红蓝两半会被形态学闭运算连成一个连通域，直接得到 mixed。"""
    w, h = 320, 240
    intr = CameraIntrinsics(fx=300.0, fy=300.0, cx=160.0, cy=120.0,
                            width=w, height=h)
    rgb = np.full((h, w, 3), 60, dtype=np.uint8)
    rgb[90:150, 110:135] = (40, 60, 210)
    rgb[90:150, 135:160] = (220, 40, 40)
    depth = np.full((h, w), 0.600, dtype=np.float32)
    dets = DetectorCore(DetectorConfig()).detect(rgb, depth, intr)
    assert len(dets) == 1
    assert dets[0].color == ColorClass.MIXED
    assert dets[0].merged_parts == 1


def test_wide_red_blue_region_not_reported_as_mixed():
    """狭长的红蓝区域（长宽比 > 1.8）不应报成双色正方体。"""
    w, h = 400, 240
    intr = CameraIntrinsics(fx=300.0, fy=300.0, cx=200.0, cy=120.0,
                            width=w, height=h)
    rgb = np.full((h, w, 3), 60, dtype=np.uint8)
    rgb[100:120, 40:240] = (40, 60, 210)
    rgb[122:142, 40:240] = (220, 40, 40)
    depth = np.full((h, w), 0.600, dtype=np.float32)
    dets = DetectorCore(DetectorConfig()).detect(rgb, depth, intr)
    assert len(dets) == 1
    assert dets[0].color != ColorClass.MIXED


def test_wide_red_blue_pair_with_gap_not_merged():
    """有缝隙的狭长红蓝两块不应被 bbox 邻近逻辑合成一个双色物体。"""
    w, h = 420, 240
    intr = CameraIntrinsics(fx=300.0, fy=300.0, cx=210.0, cy=120.0,
                            width=w, height=h)
    rgb = np.full((h, w, 3), 60, dtype=np.uint8)
    rgb[100:120, 40:200] = (40, 60, 210)
    rgb[100:110, 208:368] = (220, 40, 40)
    depth = np.full((h, w), 0.600, dtype=np.float32)
    dets = DetectorCore(DetectorConfig()).detect(rgb, depth, intr)
    assert len(dets) == 2, [(d.color.value, d.bbox) for d in dets]


def test_no_merge_when_apart():
    w, h = 320, 240
    intr = CameraIntrinsics(fx=300.0, fy=300.0, cx=160.0, cy=120.0,
                            width=w, height=h)
    rgb = np.full((h, w, 3), 60, dtype=np.uint8)
    rgb[90:150, 20:45] = (40, 60, 210)
    rgb[90:150, 240:265] = (220, 40, 40)
    depth = np.full((h, w), 0.600, dtype=np.float32)
    dets = DetectorCore(DetectorConfig()).detect(rgb, depth, intr)
    assert len(dets) == 2
    assert {d.color for d in dets} == {ColorClass.RED, ColorClass.BLUE}


def test_merge_can_be_disabled():
    w, h = 320, 240
    intr = CameraIntrinsics(fx=300.0, fy=300.0, cx=160.0, cy=120.0,
                            width=w, height=h)
    rgb = np.full((h, w, 3), 60, dtype=np.uint8)
    rgb[90:150, 110:135] = (40, 60, 210)
    rgb[90:150, 143:168] = (220, 40, 40)
    depth = np.full((h, w), 0.600, dtype=np.float32)
    cfg = DetectorConfig(merge_mixed=False)
    dets = DetectorCore(cfg).detect(rgb, depth, intr)
    assert len(dets) == 2


def test_depth_size_mismatch_raises():
    rgb = np.zeros((480, 640, 3), dtype=np.uint8)
    depth = np.full((240, 320), 0.5, dtype=np.float32)
    with pytest.raises(ValueError):
        DetectorCore().detect(rgb, depth, INTR)


def test_no_color_returns_empty():
    rgb = np.full((480, 640, 3), 120, dtype=np.uint8)
    depth = np.full((480, 640), 0.5, dtype=np.float32)
    assert DetectorCore().detect(rgb, depth, INTR) == []


def test_depth_image_to_meters_16uc1():
    from sensor_msgs.msg import Image
    msg = Image()
    msg.height, msg.width = 4, 5
    msg.encoding = '16UC1'
    msg.step = msg.width * 2
    data = np.arange(20, dtype=np.uint16).reshape(4, 5)
    data[0, 0] = 0
    msg.data = data.tobytes()
    from rgbd_shape_detector.geometry import depth_image_to_meters
    z = depth_image_to_meters(msg)
    assert z.shape == (4, 5)
    assert np.isnan(z[0, 0])            # 0 表示无效
    assert z[1, 2] == pytest.approx(0.007)  # 7mm


def test_depth_image_to_meters_32fc1():
    from sensor_msgs.msg import Image
    msg = Image()
    msg.height, msg.width = 2, 3
    msg.encoding = '32FC1'
    msg.step = msg.width * 4
    msg.data = np.array([[0.5, 0.0, 1.2], [np.nan, 0.7, 2.0]],
                        dtype=np.float32).tobytes()
    from rgbd_shape_detector.geometry import depth_image_to_meters
    z = depth_image_to_meters(msg)
    assert np.isnan(z[0, 1]) and np.isnan(z[1, 0])
    assert z[0, 0] == pytest.approx(0.5)


def test_annotator_and_markers_smoke():
    from builtin_interfaces.msg import Time
    from rgbd_shape_detector.annotator import Annotator
    from rgbd_shape_detector.markers import build_markers
    scene = default_scene()
    rgb, depth_mm = render_scene(scene, INTR, seed=3)
    dets = DetectorCore(DetectorConfig()).detect(rgb, depth_mm.astype(np.float32) / 1000, INTR)
    img = Annotator().draw(rgb, dets, header='smoke test')
    assert img.shape == (rgb.shape[0], rgb.shape[1], 3)
    markers = build_markers(dets, 'camera_color_optical_frame', Time())
    assert len(markers.markers) == 1 + 2 * len(dets)


def test_scene_from_json_accepts_file_path(tmp_path):
    import json
    from rgbd_shape_detector.render import scene_from_json_or_default
    path = tmp_path / 'scene.json'
    path.write_text(json.dumps({
        'ground': True, 'ground_y': 0.5,
        'objects': [{'shape': 'cube', 'color': 'red',
                     'xyz': [0.0, 0.3, 1.5], 'size': 0.2}],
    }), encoding='utf-8')
    scene = scene_from_json_or_default(str(path))
    assert len(scene.objects) == 1
    assert scene.ground_y == pytest.approx(0.5)
    assert scene.objects[0].size == pytest.approx(0.2)


def test_color_config_override():
    """min_area_px 调大后，小物体应被过滤掉。"""
    scene = default_scene()
    rgb, depth_mm = render_scene(scene, INTR, seed=11)
    cfg = DetectorConfig(color=ColorSegmentConfig(min_area_px=100000),
                         min_area_px=100000)
    dets = DetectorCore(cfg).detect(rgb, depth_mm.astype(np.float32) / 1000, INTR)
    assert dets == []


def test_split_by_jump_separates_far_background():
    """相邻像素三维距离超过阈值 -> 切成两个连通域（报告 L-001）。"""
    grid = np.zeros((60, 80, 3), dtype=np.float32)
    grid[..., 2] = 1.0
    grid[:, 40:, 2] = 2.0                   # 右半在 2m，1m 的跳变
    mask = np.ones((60, 80), dtype=bool)
    out = DetectorCore._split_by_jump(mask, grid, 0.02)
    n, _ = cv2.connectedComponents(out.astype(np.uint8), connectivity=8)
    assert n - 1 == 2
    # 门限关掉时保持一整块
    assert DetectorCore._split_by_jump(mask, grid, 0.0).all()


def test_cube_size_aspect_rejects_elongated_face():
    """0.35 x 0.10 的长条面：长宽比远大于 1，不能当立方体（报告 L-002）。"""
    xs, ys = np.meshgrid(np.linspace(0, 0.35, 40), np.linspace(0, 0.10, 20))
    pts = np.stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)], axis=1)
    facets = [(np.array([0.0, 0.0, 1.0]), 0.0, 1.0)]
    size, aspect = DetectorCore._estimate_cube_size(pts, facets)
    assert size == pytest.approx(0.35, rel=0.05)
    assert aspect > 2.5
