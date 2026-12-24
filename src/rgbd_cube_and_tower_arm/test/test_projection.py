from types import SimpleNamespace

import numpy as np
import pytest
from geometry_msgs.msg import TransformStamped

from rgbd_cube_and_tower_arm.camera import Camera
from rgbd_cube_and_tower_arm.config import load
from rgbd_cube_and_tower_arm.dashboard_model import detail_text
from rgbd_cube_and_tower_arm.detector import Detector
from rgbd_cube_and_tower_arm.projection import PoseBuffer, ground_rows
from rgbd_cube_and_tower_arm.synthetic import base_pose, render, scene


def test_pose_selection_and_invalid_samples():
    poses = PoseBuffer('base', 'optical', .05)
    msg = TransformStamped(child_frame_id='optical')
    msg.header.frame_id = 'base'
    msg.header.stamp.sec = 1
    msg.transform.rotation.w = 0.  # Explicit zero quaternion, ROS defaults to identity.
    poses.add(msg)
    assert poses.match(10**9, 'optical')[1] == 'no_pose'
    msg.transform.rotation.w = 1.
    poses.add(msg)
    msg.header.stamp.nanosec = 40_000_000
    msg.transform.translation.x = .3
    poses.add(msg)
    msg.header.stamp.nanosec = 41_000_000
    msg.transform.translation.x = float('nan')
    poses.add(msg)
    assert poses.match(1_005_000_000, 'optical')[0][1][0] == 0.
    pose, status, delta = poses.match(1_041_000_000, 'optical')
    assert pose[1][0] == .3 and status == 'ok' and delta == -1.
    assert poses.match(1_100_000_000, 'optical')[1] == 'pose_out_of_sync'
    assert poses.match(1_040_000_000, 'wrong')[1] == 'frame_mismatch'
    assert poses.match(0, 'optical')[1] == 'invalid_stamp'
    assert '未标定' in detail_text({'stats': {'matrix_status': 'uncalibrated'}})


def test_height_is_removed_and_bearing_uses_base_axes():
    # Deliberately make the nearest-to-camera object farthest from J1.
    pose = np.eye(3), np.array([4., 0., 1.])
    objects = [SimpleNamespace(code=i, centroid=np.array(p) - pose[1]) for i, p in enumerate(
        [(4., 0., 1.), (0., 3., .2), (0., -3., 1.), (0., 0., .8)])]
    rows, status = ground_rows(objects, [(0, 0, 1, -1)], pose, load(angle_in_degrees=True))
    assert status == 'ok'
    np.testing.assert_allclose(rows, [(3, 0, 0), (1, 3, 90), (2, 3, -90), (0, 4, 0)])


def test_tilted_ground_and_axis_intersection():
    n = np.array([0., .1, np.sqrt(.99)])
    tangent = np.array([0., n[2], -n[1]])
    origin = np.array([0., 0., .04])
    pose = np.eye(3), np.array([.2, .4, 1.])
    plane = [*n, n @ (origin - pose[1])]
    objects = [SimpleNamespace(code=2, centroid=origin + tangent + h*n - pose[1])
               for h in (.1, .85)]
    platform = [0., 0., 1., -.65]
    assert ground_rows(objects, [platform], pose, load()) == ([], 'no_ground')
    assert ground_rows(objects, [], pose, load()) == ([], 'no_ground')
    rows, _ = ground_rows(objects, [platform, plane], pose, load())
    np.testing.assert_allclose(rows, [[2, 1, np.pi/2]] * 2, atol=1e-8)


@pytest.mark.parametrize('phase', [0., .8, 2.4, 4.1, 5.4])
def test_fixed_target_moving_camera(phase):
    core = Detector()
    rgb, depth = render(scene('red', -.45), phase, noise_mm=2, holes=.01)
    objects = core.detect(rgb, depth, Camera())
    rows, status = ground_rows(objects, core.last_supports, base_pose(phase), core.cfg)
    assert status == 'ok'
    np.testing.assert_allclose(rows, [[1, np.hypot(1.95, .45), np.arctan2(.45, 1.95)]], atol=.02)
    core.detect(rgb, np.zeros_like(depth), Camera())
    assert not core.last_supports
