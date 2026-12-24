"""四轴关节配置和正运动学，无 ROS 或相机依赖。"""

from dataclasses import dataclass
import json
import math
from pathlib import Path


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


@dataclass(frozen=True)
class ArmConfig:
    joint_topic: str
    joint_names: tuple
    direction: tuple
    zero_rad: tuple
    H_m: float | None
    L1_m: float | None
    L2_m: float | None
    L3_m: float | None
    camera_xyz_m: tuple | None
    camera_rpy_rad: tuple | None
    base_frame: str
    camera_frame: str

    @property
    def calibrated(self):
        return None not in (self.H_m, self.L1_m, self.L2_m, self.L3_m,
                            self.camera_xyz_m, self.camera_rpy_rad)


def _read(path):
    data = json.loads(Path(path).expanduser().read_text(encoding='utf-8'))
    if not isinstance(data, dict):
        raise ValueError('arm.json 顶层必须是对象')
    return {key: value for key, value in data.items() if not key.startswith('_')}


def load_arm(path=None):
    default = Path(__file__).resolve().parents[1] / 'config' / 'arm.json'
    if not default.is_file():
        from ament_index_python.packages import get_package_share_directory
        default = Path(get_package_share_directory('rgbd_cube_and_tower_arm')) / 'config/arm.json'
    data = _read(default)
    if path:
        data.update(_read(path))
    unknown = data.keys() - ArmConfig.__annotations__.keys()
    if unknown:
        raise ValueError(f'未知机械臂参数 {sorted(unknown)}')
    for key in ('base_frame', 'camera_frame', 'joint_topic'):
        if not isinstance(data[key], str) or not data[key].strip():
            raise ValueError(f'{key} 必须为非空字符串')
    if data['base_frame'] == data['camera_frame']:
        raise ValueError('底座和相机坐标系不能相同')
    names = data['joint_names']
    if (not isinstance(names, list) or len(names) != 4 or
            not all(isinstance(n, str) and n.strip() for n in names) or len(set(names)) != 4):
        raise ValueError('joint_names 必须包含四个不同的非空关节名')
    data['joint_names'] = tuple(names)
    for key, count in [('direction', 4), ('zero_rad', 4), ('camera_xyz_m', 3), ('camera_rpy_rad', 3)]:
        values = data[key]
        if values is None and count == 3:
            continue
        if not isinstance(values, list) or len(values) != count or not all(map(_finite, values)):
            raise ValueError(f'{key} 需要 {count} 个有限数值')
        data[key] = tuple(values)
    if any(d not in (-1, 1) for d in data['direction']):
        raise ValueError('direction 必须为 1 或 -1')
    for key in ('H_m', 'L1_m', 'L2_m', 'L3_m'):
        length = data[key]
        if length is None:
            continue
        if not _finite(length) or length < 0 or (key in ('L1_m', 'L2_m') and length == 0):
            raise ValueError(f'{key} 长度非法')
    return ArmConfig(**data)


def joint_angles(names, positions, config):
    """从同一帧中按轴名提取原始角度。缺轴时不拼接历史样本。"""
    if len(names) != len(positions) or len(set(names)) != len(names):
        raise ValueError('关节名重复或与位置数量不符')
    by_name = dict(zip(names, positions))
    missing = [name for name in config.joint_names if name not in by_name]
    if missing:
        raise ValueError(f'缺少关节 {missing}')
    values = tuple(by_name[name] for name in config.joint_names)
    if not all(map(_finite, values)):
        raise ValueError('关节角必须为有限数值')
    return values


def _multiply(a, b):
    """Hamilton product in ROS (x, y, z, w) order."""
    x, y, z, w = a
    i, j, k, s = b
    return (w*i + x*s + y*k - z*j, w*j - x*k + y*s + z*i,
            w*k + x*j - y*i + z*s, w*s - x*i - y*j - z*k)


def _rpy(roll, pitch, yaw):
    """Fixed-axis roll, pitch, yaw: Rz(yaw) Ry(pitch) Rx(roll)."""
    x = (math.sin(roll/2), 0., 0., math.cos(roll/2))
    y = (0., math.sin(pitch/2), 0., math.cos(pitch/2))
    z = (0., 0., math.sin(yaw/2), math.cos(yaw/2))
    return _multiply(z, _multiply(y, x))


def camera_pose(positions, config):
    """Return the optical frame in base coordinates as (xyz in metres, xyzw)."""
    if not config.calibrated:
        raise ValueError('需要先填写机械臂尺寸和相机外参')
    if len(positions) != 4 or not all(map(_finite, positions)):
        raise ValueError('需要四个有限的关节角')
    yaw, shoulder, elbow, wrist = (
        sign * (raw - zero) for raw, sign, zero in
        zip(positions, config.direction, config.zero_rad))
    # Base +X forward, +Y left, +Z up. Positive elevation turns about local -Y.
    forearm = shoulder + elbow
    end = forearm + wrist
    dx, dy, dz = config.camera_xyz_m
    radial = (config.L1_m * math.cos(shoulder) + config.L2_m * math.cos(forearm)
              + (config.L3_m + dx) * math.cos(end) - dz * math.sin(end))
    height = (config.H_m + config.L1_m * math.sin(shoulder) + config.L2_m * math.sin(forearm)
              + (config.L3_m + dx) * math.sin(end) + dz * math.cos(end))
    xyz = (radial * math.cos(yaw) - dy * math.sin(yaw),
           radial * math.sin(yaw) + dy * math.cos(yaw), height)
    orientation = _multiply(_rpy(0., -end, yaw), _rpy(*config.camera_rpy_rad))
    return xyz, orientation
