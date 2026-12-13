"""共享一套默认参数，JSON 和 ROS 启动参数在合并后统一校验。"""

import json
import math
from pathlib import Path


def _read(path):
    raw = json.loads(Path(path).expanduser().read_text(encoding='utf-8'))
    if not isinstance(raw, dict):
        raise ValueError(f'{path} 顶层必须是 JSON 对象')
    return {k: v for k, v in raw.items() if not k.startswith('_')}


def default_path():
    path = Path(__file__).resolve().parents[1] / 'config' / 'cube_and_tower.json'
    if path.is_file():
        return path
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('rgbd_cube_and_tower_rt')) / 'config/cube_and_tower.json'


DEFAULTS = _read(default_path())


def load(path=None, **overrides):
    cfg = {**DEFAULTS, **(_read(path) if path else {}), **overrides}
    unknown = cfg.keys() - DEFAULTS.keys()
    if unknown:
        raise ValueError(f'实时包不支持下列配置项 {sorted(unknown)}')
    for key, default in DEFAULTS.items():
        val = cfg[key]
        if type(default) is float and type(val) is int:
            cfg[key] = val = float(val)
        if type(val) is not type(default):
            raise ValueError(f'{key} 应为 {type(default).__name__}')
        if isinstance(val, str) and not val.strip():
            raise ValueError(f'{key} 不能为空')
        if type(val) in (int, float) and (not math.isfinite(val) or
                                          (val < 0 and key != 'angle_reference_deg')):
            raise ValueError(f'{key} 取值非法')
    if cfg['detection_mode'] != 'depth' or not cfg['cube_require_size_match']:
        raise ValueError('实时包要求 detection_mode=depth 且 cube_require_size_match=true')
    if cfg['depth_min_m'] >= cfg['depth_max_m'] or cfg['object_min_height_m'] >= cfg['object_max_height_m']:
        raise ValueError('深度和高度下限必须小于上限')
    for key in ('red_cube_size_m', 'blue_cube_size_m', 'mixed_cube_size_m', 'sync_slop_s',
                'min_area_px', 'max_objects', 'support_plane_threshold_m',
                'plane_inlier_threshold_m', 'sphere_inlier_threshold_m'):
        if cfg[key] <= 0:
            raise ValueError(f'{key} 必须大于 0')
    bounds = {'sync_queue': (1, 100), 'support_stride': (1, 16), 'support_plane_max_count': (1, 16),
              'support_plane_max_tilt_deg': (0, 90), 'support_plane_parallel_deg': (0, 90),
              'random_seed': (0, 2147483647), 'ransac_iterations': (1, 1000),
              'depth_morph_kernel': (0, 31), 'morph_open': (0, 31), 'color_sample_erode_px': (0, 32),
              'hsv_sat_min': (0, 255), 'hsv_val_min': (0, 255), 'mixed_ratio_min': (0, 0.5)}
    for key in ('cube_size_tolerance', 'min_confidence', 'min_color_fraction',
                'support_plane_min_ratio', 'facet_min_inlier_ratio', 'facet_coverage_cube'):
        bounds[key] = (0, 1)
    for key, (low, high) in bounds.items():
        if not low <= cfg[key] <= high:
            raise ValueError(f'{key} 必须在 [{low}, {high}]')
    for key in ('red_hue_ranges', 'blue_hue_ranges'):
        hues = cfg[key]
        if (not hues or len(hues) % 2 or any(type(h) is not int for h in hues) or
                any(not 0 <= a <= b <= 180 for a, b in zip(hues[::2], hues[1::2]))):
            raise ValueError(f'{key} 必须为 0..180 的有序区间对')
    return cfg
