"""形状分类器单元测试：用解析生成的球面/平面点云验证 cube / sphere 判别。"""

import numpy as np

from rgbd_shape_detector.detection import ShapeClass
from rgbd_shape_detector.geometry import CameraIntrinsics
from rgbd_shape_detector.shape_classifier import ShapeClassifier, ShapeConfig

INTR = CameraIntrinsics(fx=608.45, fy=607.50, cx=316.81, cy=242.29,
                        width=640, height=480)


def grid_from_points(points: np.ndarray, intr: CameraIntrinsics = INTR) -> np.ndarray:
    """把三维点按针孔投影写进 (H,W,3) 网格，得到"合成深度图"。"""
    grid = np.full((intr.height, intr.width, 3), np.nan)
    z = points[:, 2]
    ok_z = z > 1e-6
    pts = points[ok_z]
    z = z[ok_z]
    u = np.rint(intr.fx * pts[:, 0] / z + intr.cx).astype(int)
    v = np.rint(intr.fy * pts[:, 1] / z + intr.cy).astype(int)
    ok = (u >= 0) & (u < intr.width) & (v >= 0) & (v < intr.height)
    grid[v[ok], u[ok]] = pts[ok]
    return grid


def sphere_points(radius: float, center, n: int = 15000,
                  max_theta_deg: float = 75.0, noise_m: float = 0.0015,
                  seed: int = 0) -> np.ndarray:
    """球面朝相机一侧的可见点（相机在原点，光轴 +Z）。"""
    rng = np.random.default_rng(seed)
    theta = np.arccos(1.0 - rng.random(n) * (1.0 - np.cos(np.radians(max_theta_deg))))
    phi = rng.random(n) * 2.0 * np.pi
    normals = np.stack([np.sin(theta) * np.cos(phi),
                        np.sin(theta) * np.sin(phi),
                        -np.cos(theta)], axis=1)
    pts = np.asarray(center, dtype=float)[None, :] + radius * normals
    pts[:, 2] += rng.normal(0.0, noise_m, n)
    return pts


def plane_points(z: float, half_w: float, half_h: float, n: int = 20000,
                 noise_m: float = 0.0015, seed: int = 0) -> np.ndarray:
    """正对相机的平面片点云。"""
    rng = np.random.default_rng(seed)
    x = rng.uniform(-half_w, half_w, n)
    y = rng.uniform(-half_h, half_h, n)
    zz = z + rng.normal(0.0, noise_m, n)
    return np.stack([x, y, zz], axis=1)


def test_sphere_is_detected_as_sphere():
    pts = sphere_points(0.030, (0.0, 0.0, 0.50))
    clf = ShapeClassifier(ShapeConfig())
    res = clf.classify(grid_from_points(pts))
    assert res.shape == ShapeClass.SPHERE, (res.shape, res.reason, res.features)
    assert 0.02 < res.sphere.radius < 0.045
    assert res.confidence > 0.5


def test_flat_plane_is_cube_not_sphere():
    pts = plane_points(0.50, 0.030, 0.030)
    clf = ShapeClassifier(ShapeConfig())
    res = clf.classify(grid_from_points(pts))
    assert res.shape == ShapeClass.CUBE, (res.shape, res.reason, res.features)


def test_plane_is_not_mistaken_for_sphere_even_with_wide_patch():
    """大平面片（含噪声）不能被当成大半径球体。"""
    pts = plane_points(0.60, 0.055, 0.055, noise_m=0.003)
    clf = ShapeClassifier(ShapeConfig())
    res = clf.classify(grid_from_points(pts))
    assert res.shape == ShapeClass.CUBE
    # 拟合半径应远大于物体视在半径
    if res.sphere.valid:
        assert res.features.sphere_plane_ratio > 0.6 or \
            res.sphere.radius > 2.2 * 0.5 * max(res.features.width, res.features.height)


def test_small_sphere_still_sphere():
    pts = sphere_points(0.022, (0.05, 0.0, 0.70))
    clf = ShapeClassifier(ShapeConfig())
    res = clf.classify(grid_from_points(pts))
    assert res.shape == ShapeClass.SPHERE, (res.shape, res.reason, res.features)


def test_too_few_points_unknown():
    pts = sphere_points(0.03, (0.0, 0.0, 0.5), n=40, seed=3)
    clf = ShapeClassifier(ShapeConfig())
    res = clf.classify(grid_from_points(pts))
    assert res.shape == ShapeClass.UNKNOWN
    assert res.reason == 'too_few_points'


def test_degenerate_points_unknown():
    grid = np.full((480, 640, 3), np.nan)
    clf = ShapeClassifier(ShapeConfig())
    res = clf.classify(grid)
    assert res.shape == ShapeClass.UNKNOWN


def test_empty_valid_mask_unknown():
    pts = sphere_points(0.03, (0.0, 0.0, 0.5))
    grid = grid_from_points(pts)
    res = ShapeClassifier(ShapeConfig()).classify(grid, np.zeros(grid.shape[:2], bool))
    assert res.shape == ShapeClass.UNKNOWN
