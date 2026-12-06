"""Regression cases for the shape and RGB/size audit findings."""

from rgbd_shape_detector.depth_first import CubeSizeSpec
from rgbd_shape_detector.detection import PlaneFit, ShapeClass, ShapeFeatures, SphereFit
from rgbd_shape_detector.detector_core import DetectorConfig, DetectorCore
from rgbd_shape_detector.geometry import CameraIntrinsics
from rgbd_shape_detector.object_matrix import TYPE_CODES, object_type_code
from rgbd_shape_detector.render import Scene, SceneObject, render_scene
from rgbd_shape_detector.shape_classifier import ShapeClassifier


def test_sphere_fallback_obeys_hard_limits():
    # L-002: votes alone can override the radius, residual and point limits.
    features = ShapeFeatures(
        n_points=120, width=0.58, height=0.62, thickness=0.21,
        facet_coverage=0.5, facet_p90=0.04, plane_inlier_ratio=0.3,
        plane_global_rms=0.05, sphere_rms=0.009, sphere_inlier_ratio=0.92,
    )
    sphere = SphereFit(valid=True, radius=0.35, rms=0.009, inlier_ratio=0.92)
    shape, _, _, reason = ShapeClassifier()._decide(features, PlaneFit(), sphere)

    assert shape != ShapeClass.SPHERE, reason


def test_mixed_cube_type_requires_matching_mixed_size():
    # L-003: a 35 cm red/blue cube cannot be the configured 20 cm mixed type.
    intr = CameraIntrinsics(fx=608.45, fy=607.50, cx=316.81, cy=242.29,
                            width=640, height=480)
    scene = Scene([SceneObject('cube', 'mixed', (0, 0.325, 1.55), 0.35,
                               (0, 0.20, 0))], ground=True, ground_y=0.5)
    rgb, depth = render_scene(scene, intr, seed=21)
    config = DetectorConfig(detection_mode='depth',
                            cube_sizes=CubeSizeSpec(red=0.35, blue=0.35, mixed=0.20))
    detections = DetectorCore(config).detect(rgb, depth, intr)
    mixed_cube = next(code for (shape, color), code in TYPE_CODES.items()
                      if shape == ShapeClass.CUBE and color.value == 'mixed')

    assert all(object_type_code(det) != mixed_cube or 'mixed' in det.size_matches
               for det in detections)
