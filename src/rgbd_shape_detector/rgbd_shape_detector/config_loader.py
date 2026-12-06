"""JSON 配置文件：检测节点的全部参数都从一个 JSON 文件传入。

设计
----
* 节点参数 ``config_file`` 指向 JSON 文件；留空时自动在包的 ``share/config/`` 下
  找 ``detector_config.json``，再找不到就用本模块里的默认值；
* JSON 是**扁平**的键值对，键名 = 参数名；
* 以 ``_`` 开头的键当作注释忽略（JSON 不支持注释，用它来写说明）；
* 类型按默认值的类型强制转换（``5.0`` 也能当 int 用），未知参数直接报错，
  避免把 ``hsv_sat_minn`` 这种拼写错误静默吞掉；
* 优先级：**ROS 参数覆盖（-p / --params-file） > JSON 文件 > 代码默认值**。

示例::

    {
      "_comment": "只写想改的参数也行，没写的用默认值",
      "hsv_sat_min": 110,
      "max_extent_m": 0.15,
      "sphere_facet_ratio_max": 0.5
    }
"""

from __future__ import annotations

import json
import os
from typing import Any, Dict, List, Optional

__all__ = [
    'ConfigError', 'DEFAULT_CONFIG', 'DEFAULT_COLOR_TOPIC', 'DEFAULT_DEPTH_TOPIC',
    'DEFAULT_INFO_TOPIC', 'load_config_file', 'merge_with_defaults',
    'default_config_path', 'validate_config',
]

DEFAULT_COLOR_TOPIC = '/camera/camera/color/image_raw'
DEFAULT_DEPTH_TOPIC = '/camera/camera/aligned_depth_to_color/image_raw'
DEFAULT_INFO_TOPIC = '/camera/camera/color/camera_info'

#: 全部参数及默认值（顺序与 config/detector_config.json 一致）。
DEFAULT_CONFIG: Dict[str, Any] = {
    # ---------------- 话题 ----------------
    'color_topic': DEFAULT_COLOR_TOPIC,
    'depth_topic': DEFAULT_DEPTH_TOPIC,
    'camera_info_topic': DEFAULT_INFO_TOPIC,
    'depth_scale': 0.0,                 # 0 = 自动（16UC1 按 0.001m 解释）
    # ---------------- 同步与节流 ----------------
    'sync_queue': 5,
    'sync_slop_s': 0.06,
    'processing_rate_hz': 10.0,
    # ---------------- 发布 ----------------
    'publish_annotated_image': True,
    'publish_detections': True,
    'publish_markers': True,
    'publish_debug_mask': False,
    'log_detections': True,
    # 物体矩阵话题：N x 3 = [类型码, 距离m, 相对右侧面正方向的角度]
    'publish_object_matrix': True,
    # 可视化界面：false 时 dashboard 节点不创建窗口（无显示器的机器人上设 false）
    'enable_dashboard': True,
    'angle_reference_deg': 0.0,
    'angle_in_degrees': False,
    # ---------------- 深度 ----------------
    'depth_min_m': 0.05,
    'depth_max_m': 3.0,
    'depth_window_m': 0.30,
    'depth_front_margin_m': 0.02,
    # ---------------- 颜色（OpenCV HSV: H 0..180, S/V 0..255） ----------------
    'red_hue_ranges': [0, 12, 165, 180],
    'blue_hue_ranges': [95, 135],
    'hsv_sat_min': 90,
    'hsv_val_min': 40,
    'morph_open': 3,
    'morph_close': 5,
    'min_area_px': 150,
    'max_extent_m': 0.60,
    'mixed_ratio_min': 0.10,
    'min_color_fraction': 0.15,   # 彩色像素占候选总像素下限，低于则颜色未知
    'mixed_max_aspect': 1.8,
    # ---------------- 红蓝双色合并 ----------------
    'merge_mixed': True,
    'merge_gap_px': 12,
    'merge_depth_tol_m': 0.06,
    'merge_overlap_ratio': 0.55,
    'merge_require_same_shape': True,
    # ---------------- 形状判别 ----------------
    'min_shape_points': 80,
    'min_extent_m': 0.020,
    'ransac_iterations': 120,
    'adaptive_thresholds': True,
    'noise_threshold_scale': 2.5,
    'plane_threshold_min_m': 0.0025,
    'plane_threshold_max_m': 0.012,
    'sphere_threshold_scale': 3.0,
    'sphere_threshold_min_m': 0.005,
    'sphere_threshold_max_m': 0.016,
    'random_seed': 12345,
    'plane_inlier_threshold_m': 0.004,
    'facet_min_inlier_ratio': 0.10,
    'facet_coverage_cube': 0.85,
    'sphere_inlier_threshold_m': 0.006,
    'sphere_rms_max_m': 0.008,
    'sphere_radius_min_m': 0.008,
    'sphere_radius_max_m': 0.30,
    'radius_scale_min': 0.75,
    'radius_scale_max': 1.40,
    'sphere_inlier_ratio_min': 0.80,
    'sphere_min_points': 400,
    'sphere_facet_ratio_max': 0.50,
    'cube_plane_global_rms_max_m': 0.0055,
    'cube_plane_inlier_ratio_min': 0.80,
    'cube_thickness_ratio_max': 0.35,
    'normal_max_neighbor_diff_m': 0.030,
    'max_objects': 20,
    'min_confidence': 0.20,        # 低于该置信度的候选不发布
    # ---------------- 检测模式与方块尺寸 ----------------
    # color = 先按颜色分割（旧流程）；depth = 先用深度找物体再 RGB 取色
    'detection_mode': 'depth',
    # 三种正方体的边长（米），0 = 该类未配置
    'red_cube_size_m': 0.0,
    'blue_cube_size_m': 0.0,
    'mixed_cube_size_m': 0.0,
    'cube_size_tolerance': 0.25,
    'cube_require_size_match': False,
    'cube_size_aspect_max': 1.5,  # 主面片最小外接矩形长宽比上限（正方形面≈1）
    # ---------------- 深度优先：支撑平面与物体点 ----------------
    'support_plane_max_count': 4,
    'support_plane_threshold_m': 0.02,
    'support_plane_min_ratio': 0.05,
    'support_plane_min_extent_m': 0.8,
    'support_plane_parallel_deg': 12.0,
    'support_plane_max_tilt_deg': 70.0,
    'object_min_height_m': 0.02,
    'object_max_height_m': 1.0,
    'split_jump_m': 0.02,   # 相邻像素三维距离超过该值就切断连通
    'plane_region_margin_m': 0.15,  # 每层支撑面有效区域的外扩量
    'depth_morph_kernel': 3,
    'color_sample_erode_px': 4,
    # ---------------- 绘图 ----------------
    'annotate_text_chinese': False,
    'annotate_font_scale': 0.48,
}

#: 参数类型，由默认值推导；bool 必须先于 int 判断（bool 是 int 的子类）。
_KIND_BOOL = 'bool'
_KIND_INT = 'int'
_KIND_FLOAT = 'float'
_KIND_STR = 'str'
_KIND_INT_LIST = 'int_list'
_KIND_FLOAT_LIST = 'float_list'


class ConfigError(ValueError):
    """配置文件不存在 / 不是合法 JSON / 键或类型不对 / 取值越界。"""


def _kind(value: Any) -> str:
    if isinstance(value, bool):
        return _KIND_BOOL
    if isinstance(value, int):
        return _KIND_INT
    if isinstance(value, float):
        return _KIND_FLOAT
    if isinstance(value, str):
        return _KIND_STR
    if isinstance(value, (list, tuple)):
        if all(isinstance(v, bool) for v in value):
            return _KIND_BOOL
        if all(isinstance(v, int) or (isinstance(v, float) and float(v).is_integer())
               for v in value):
            return _KIND_INT_LIST
        return _KIND_FLOAT_LIST
    raise ConfigError(f'无法识别默认值类型: {value!r}')


def _type_name(kind: str) -> str:
    return {
        _KIND_BOOL: 'bool（true/false）',
        _KIND_INT: 'int',
        _KIND_FLOAT: 'float',
        _KIND_STR: 'str',
        _KIND_INT_LIST: 'int 数组',
        _KIND_FLOAT_LIST: 'float 数组',
    }[kind]


def _coerce(name: str, value: Any, kind: str) -> Any:
    def bad(hint: str = '') -> ConfigError:
        got = type(value).__name__
        return ConfigError(
            f'参数 "{name}" 类型错误：期望 {_type_name(kind)}，实际 {value!r}（{got}）'
            + (f'，{hint}' if hint else ''))

    if kind == _KIND_BOOL:
        if isinstance(value, bool):
            return value
        if isinstance(value, int) and value in (0, 1):
            return bool(value)
        raise bad('JSON 里写 true / false')
    if kind == _KIND_INT:
        if isinstance(value, bool):
            raise bad()
        if isinstance(value, int):
            return value
        if isinstance(value, float) and value.is_integer():
            return int(value)
        raise bad('整数不要带小数点')
    if kind == _KIND_FLOAT:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise bad('例如 0.05')
        return float(value)
    if kind == _KIND_STR:
        if not isinstance(value, str):
            raise bad()
        return value
    if kind in (_KIND_INT_LIST, _KIND_FLOAT_LIST):
        if not isinstance(value, (list, tuple)) or len(value) == 0:
            raise bad('例如 [95, 135]')
        out: List[Any] = []
        for i, item in enumerate(value):
            if isinstance(item, bool) or not isinstance(item, (int, float)):
                raise ConfigError(
                    f'参数 "{name}" 第 {i} 个元素类型错误：实际 {item!r}，'
                    f'期望 {"int" if kind == _KIND_INT_LIST else "float"}')
            if kind == _KIND_INT_LIST:
                if isinstance(item, float) and not item.is_integer():
                    raise ConfigError(f'参数 "{name}" 第 {i} 个元素应为整数，实际 {item!r}')
                out.append(int(item))
            else:
                out.append(float(item))
        return out
    raise ConfigError(f'参数 "{name}" 的内部类型未实现: {kind}')


# =================================================================== 校验
#: 取值必须在 [0, 1] 的比例类参数
_RATIO_KEYS = (
    'merge_overlap_ratio', 'facet_min_inlier_ratio', 'facet_coverage_cube',
    'sphere_inlier_ratio_min', 'cube_plane_inlier_ratio_min',
    'cube_size_tolerance', 'support_plane_min_ratio', 'min_color_fraction',
    'min_confidence',
)
#: 角度（度），0..90
_ANGLE_KEYS = ('support_plane_parallel_deg', 'support_plane_max_tilt_deg')
#: 必须严格大于 0
_POSITIVE_KEYS = (
    'processing_rate_hz', 'depth_min_m', 'depth_max_m', 'depth_window_m',
    'min_area_px', 'min_shape_points', 'min_extent_m', 'ransac_iterations',
    'plane_inlier_threshold_m', 'sphere_inlier_threshold_m', 'sphere_rms_max_m',
    'sphere_radius_min_m', 'sphere_radius_max_m', 'radius_scale_min',
    'radius_scale_max', 'sphere_facet_ratio_max', 'cube_plane_global_rms_max_m',
    'cube_thickness_ratio_max', 'normal_max_neighbor_diff_m', 'max_objects',
    'annotate_font_scale', 'sync_queue', 'noise_threshold_scale',
    'plane_threshold_min_m', 'plane_threshold_max_m', 'sphere_threshold_scale',
    'sphere_threshold_min_m', 'sphere_threshold_max_m',
    'support_plane_max_count', 'support_plane_threshold_m',
    'object_max_height_m', 'cube_size_aspect_max', 'sphere_min_points',
)
#: 必须 >= 0
_NON_NEGATIVE_KEYS = (
    'depth_scale', 'sync_slop_s', 'depth_front_margin_m', 'morph_open',
    'morph_close', 'max_extent_m', 'merge_gap_px', 'merge_depth_tol_m',
    'random_seed', 'red_cube_size_m', 'blue_cube_size_m', 'mixed_cube_size_m',
    'support_plane_min_extent_m', 'object_min_height_m', 'color_sample_erode_px',
    'depth_morph_kernel', 'split_jump_m', 'plane_region_margin_m',
)
#: (小者, 大者) 必须 小 < 大
_PAIR_KEYS = (
    ('depth_min_m', 'depth_max_m'),
    ('sphere_radius_min_m', 'sphere_radius_max_m'),
    ('radius_scale_min', 'radius_scale_max'),
    ('plane_threshold_min_m', 'plane_threshold_max_m'),
    ('sphere_threshold_min_m', 'sphere_threshold_max_m'),
    ('object_min_height_m', 'object_max_height_m'),
)


def validate_config(config: Dict[str, Any]) -> Dict[str, Any]:
    """检查参数取值是否合理，返回原字典；有问题抛 ``ConfigError``（一次列全）。"""
    errors: List[str] = []

    for key, value in config.items():
        if key == 'detection_mode':
            if value not in ('color', 'depth'):
                errors.append(
                    f'"{key}" 只能是 "color" 或 "depth"，实际 {value!r}')
            continue

        if key in _ANGLE_KEYS:
            if not (0.0 <= value <= 90.0):
                errors.append(f'"{key}" 必须在 0..90 度，实际 {value}')
            continue

        if key in ('color_topic', 'depth_topic', 'camera_info_topic'):
            if not str(value).strip():
                errors.append(f'"{key}" 不能是空字符串')
            continue

        if key in ('red_hue_ranges', 'blue_hue_ranges'):
            if len(value) % 2 != 0:
                errors.append(f'"{key}" 必须是偶数个数字（(lo, hi) 成对），实际 {value}')
                continue
            for lo, hi in zip(value[::2], value[1::2]):
                if not (0 <= lo <= 180 and 0 <= hi <= 180):
                    errors.append(f'"{key}" 的色相必须在 0..180，实际 ({lo}, {hi})')
                elif lo > hi:
                    errors.append(f'"{key}" 的区间必须 lo <= hi，实际 ({lo}, {hi})')
            continue

        if key in _RATIO_KEYS:
            if not (0.0 <= value <= 1.0):
                errors.append(f'"{key}" 必须在 0..1，实际 {value}')
            continue

        if key == 'mixed_ratio_min':
            if not (0.0 <= value < 0.5):
                errors.append(f'"{key}" 必须在 [0, 0.5)，实际 {value}')
            continue

        if key == 'mixed_max_aspect':
            if value < 1.0:
                errors.append(f'"{key}" 必须 >= 1.0，实际 {value}')
            continue

        if key in _POSITIVE_KEYS:
            if value <= 0:
                errors.append(f'"{key}" 必须 > 0，实际 {value}')
            continue

        if key in _NON_NEGATIVE_KEYS:
            if value < 0:
                errors.append(f'"{key}" 必须 >= 0，实际 {value}')
            continue

        if key in ('hsv_sat_min', 'hsv_val_min'):
            if not (0 <= value <= 255):
                errors.append(f'"{key}" 必须在 0..255，实际 {value}')
            continue

    for lo_key, hi_key in _PAIR_KEYS:
        if lo_key in config and hi_key in config:
            if config[lo_key] >= config[hi_key]:
                errors.append(
                    f'"{lo_key}"({config[lo_key]}) 必须小于 "{hi_key}"({config[hi_key]})')

    if errors:
        raise ConfigError('配置取值有问题：\n  - ' + '\n  - '.join(errors))
    return config


# =================================================================== 加载
def load_config_file(path: str, strict: bool = True) -> Dict[str, Any]:
    """读取并校验 JSON 配置，返回**只包含文件里写了的**键。

    ``strict=True`` 时，出现未知键直接报错（防拼写错误）；
    以 ``_`` 开头的键一律当注释忽略。
    """
    path = os.path.expanduser(os.path.expandvars(str(path)))
    if not os.path.isfile(path):
        raise ConfigError(f'配置文件不存在: {path}')

    try:
        with open(path, 'r', encoding='utf-8') as handle:
            raw = json.load(handle)
    except json.JSONDecodeError as exc:
        raise ConfigError(
            f'{path} 不是合法 JSON：第 {exc.lineno} 行第 {exc.colno} 列，{exc.msg}') from exc
    except OSError as exc:
        raise ConfigError(f'读不了配置文件 {path}: {exc}') from exc

    if not isinstance(raw, dict):
        raise ConfigError(f'{path} 的顶层必须是 JSON 对象（{{...}}），实际 {type(raw).__name__}')

    out: Dict[str, Any] = {}
    unknown: List[str] = []
    for key, value in raw.items():
        if not isinstance(key, str):
            continue
        if key.startswith('_'):
            continue                      # 注释
        if key not in DEFAULT_CONFIG:
            unknown.append(key)
            continue
        out[key] = _coerce(key, value, _kind(DEFAULT_CONFIG[key]))

    if unknown:
        known = ', '.join(sorted(DEFAULT_CONFIG))
        message = (f'{path} 里有未知参数: {", ".join(sorted(unknown))}。\n'
                   f'可用参数: {known}')
        if strict:
            raise ConfigError(message)

    validate_config(out)
    return out


def merge_with_defaults(user_config: Optional[Dict[str, Any]]) -> Dict[str, Any]:
    """把 JSON 配置叠加到代码默认值上，得到完整参数字典。"""
    merged = dict(DEFAULT_CONFIG)
    if user_config:
        merged.update(user_config)
    return merged


def default_config_path() -> Optional[str]:
    """包内 ``share/rgbd_shape_detector/config/detector_config.json`` 的路径，找不到返回 None。"""
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('rgbd_shape_detector'),
                            'config', 'detector_config.json')
    except Exception:  # noqa: BLE001 - 脱离 ROS 环境（纯 pytest）时走这里
        return None
    return path if os.path.isfile(path) else None
