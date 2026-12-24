"""Four-axis arm feedback, calibration and optical-frame transforms."""

from dataclasses import replace
import json
from math import pi
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from sensor_msgs.msg import JointState

from rgbd_cube_and_tower_arm.arm import camera_pose, joint_angles, load_arm
from rgbd_cube_and_tower_arm.arm_node import ArmStateNode


@pytest.fixture
def config(tmp_path):
    path = tmp_path / 'arm.json'
    path.write_text(json.dumps({
        'joint_names': ['turn', 'shoulder', 'elbow', 'wrist'],
        'H_m': .15, 'L1_m': .30, 'L2_m': .20, 'L3_m': .05,
        'camera_xyz_m': [.01, .02, .03], 'camera_rpy_rad': [0, 0, 0],
    }))
    return load_arm(path)


@pytest.mark.parametrize('field, value', [
    ('H_m', -1), ('L1_m', 0), ('L2_m', True), ('L3_m', float('inf')),
    ('direction', [1, 0, 1, 1]), ('zero_rad', [0, 0, 0]),
    ('camera_xyz_m', [0, 0, float('nan')]), ('camera_rpy_rad', [1, 2]),
    ('joint_names', ['x', 'y', 'x', 'z']), ('joint_names', ['x', 'y']),
    ('joint_topic', ''), ('base_frame', 'camera_color_optical_frame'), ('typo', 1),
])
def test_invalid_config(tmp_path, field, value):
    path = tmp_path / 'bad.json'
    path.write_text(json.dumps({field: value}))
    with pytest.raises(ValueError):
        load_arm(path)


@pytest.mark.parametrize('names, positions', [
    (['turn', 'shoulder', 'elbow'], [1, 2, 3]),
    (['turn', 'shoulder', 'elbow', 'elbow'], [1, 2, 3, 4]),
    (['turn', 'shoulder', 'elbow', 'wrist'], [1, 2, 3]),
    (['turn', 'shoulder', 'elbow', 'wrist'], [1, 2, 3, float('nan')]),
])
def test_bad_samples(config, names, positions):
    with pytest.raises(ValueError):
        joint_angles(names, positions, config)


def test_partial_calibration_still_reads_angles(config):
    cfg = replace(config, camera_rpy_rad=None)
    assert not cfg.calibrated
    with pytest.raises(ValueError):
        camera_pose((0, 0, 0, 0), cfg)
    target = SimpleNamespace(cfg=cfg, angles=Mock(), pose=None)
    ArmStateNode.receive(target, JointState(name=list(cfg.joint_names), position=[0.]*4))
    target.angles.publish.assert_called_once()


def test_joint_message_and_timestamp(config):
    target = SimpleNamespace(cfg=config, angles=Mock(), pose=Mock(), get_logger=Mock())
    msg = JointState(name=['wrist', 'gripper', 'turn', 'elbow', 'shoulder'],
                     position=[.4, 50., .1, .3, .2])
    msg.header.stamp.sec = 12
    msg.header.stamp.nanosec = 34
    ArmStateNode.receive(target, msg)
    ordered = target.angles.publish.call_args.args[0]
    transform = target.pose.publish.call_args.args[0]
    assert ordered.name == list(config.joint_names)
    assert list(ordered.position) == [.1, .2, .3, .4]
    assert ordered.header.stamp == transform.header.stamp == msg.header.stamp
    assert transform.header.frame_id == config.base_frame
    assert transform.child_frame_id == config.camera_frame
    msg.name.pop()
    msg.position.pop()
    ArmStateNode.receive(target, msg)
    target.angles.publish.assert_called_once()
    target.pose.publish.assert_called_once()


@pytest.mark.parametrize('angles, expected', [
    ((0, 0, 0, 0), (.56, .02, .18)),
    ((pi/2, 0, 0, 0), (-.02, .56, .18)),
    ((0, pi/2, 0, 0), (-.03, .02, .71)),
    ((0, 0, pi/2, 0), (.27, .02, .41)),
    ((0, 0, 0, pi/2), (.47, .02, .21)),
    ((0, pi/2, -pi/2, 0), (.26, .02, .48)),
])
def test_axis_and_lever_arms(config, angles, expected):
    xyz, rotation = camera_pose(angles, config)
    assert xyz == pytest.approx(expected)
    assert np.linalg.norm(rotation) == pytest.approx(1.)


def test_joint_calibration_and_optical_frame(config):
    cfg = replace(config, direction=(-1, 1, -1, 1), zero_rad=(.1, .2, .3, .4),
                  camera_rpy_rad=(-pi/2, 0., -pi/2))
    xyz, q = camera_pose(cfg.zero_rad, cfg)
    assert xyz == pytest.approx((.56, .02, .18))
    assert q == pytest.approx((-.5, .5, -.5, .5))
    xyz, q = camera_pose((.1-pi/2, .2, .3-pi/2, .4), cfg)
    assert xyz == pytest.approx((-.02, .27, .41))
    assert q == pytest.approx((0, 0, 0, 1))
