"""JSON 配置加载器测试：完整性、类型转换、未知键、取值校验。"""

import json
import os

import pytest

from rgbd_shape_detector.config_loader import (DEFAULT_CONFIG, ConfigError,
                                               default_config_path,
                                               load_config_file,
                                               merge_with_defaults,
                                               validate_config)

HERE = os.path.dirname(os.path.abspath(__file__))
SRC_JSON = os.path.join(HERE, '..', 'config', 'detector_config.json')


def write_json(tmp_path, payload) -> str:
    path = tmp_path / 'cfg.json'
    path.write_text(payload if isinstance(payload, str)
                    else json.dumps(payload), encoding='utf-8')
    return str(path)


# ------------------------------------------------------------------ 完整性
def test_shipped_json_is_complete():
    """部署 JSON 必须把所有参数都写全（取值可以覆盖代码默认值）。"""
    config = load_config_file(SRC_JSON)
    assert set(config) == set(DEFAULT_CONFIG)
    # 关键行为：默认部署就是“深度优先 + ROBOCON 方块尺寸”
    assert config['detection_mode'] == 'depth'
    assert config['red_cube_size_m'] == 0.35
    assert config['mixed_cube_size_m'] == 0.20


def test_demo_json_is_valid_partial_config():
    path = os.path.join(HERE, '..', 'config', 'detector_config_demo.json')
    user = load_config_file(path)
    merged = merge_with_defaults(user)
    assert merged['detection_mode'] == 'depth'
    assert merged['red_cube_size_m'] == 0.05
    assert merged['hsv_sat_min'] == DEFAULT_CONFIG['hsv_sat_min']


def test_installed_json_exists():
    """安装目录里的 JSON 也应该能找到（colcon test 时已 source install）。"""
    path = default_config_path()
    if path is None:
        pytest.skip('尚未 colcon build / source install')
    assert os.path.isfile(path)
    assert set(load_config_file(path)) == set(DEFAULT_CONFIG)


def test_partial_config_fills_defaults(tmp_path):
    path = write_json(tmp_path, {'hsv_sat_min': 111})
    user = load_config_file(path)
    merged = merge_with_defaults(user)
    assert merged['hsv_sat_min'] == 111
    assert merged['hsv_val_min'] == DEFAULT_CONFIG['hsv_val_min']
    assert len(merged) == len(DEFAULT_CONFIG)


# ------------------------------------------------------------------ 注释 / 未知键
def test_comment_keys_ignored(tmp_path):
    path = write_json(tmp_path, {'_说明': '注释', '__x': 1, 'hsv_sat_min': 100})
    assert load_config_file(path) == {'hsv_sat_min': 100}


def test_unknown_key_raises(tmp_path):
    path = write_json(tmp_path, {'hsv_sat_minn': 111})
    with pytest.raises(ConfigError, match='hsv_sat_minn'):
        load_config_file(path)


def test_unknown_key_tolerated_when_not_strict(tmp_path):
    path = write_json(tmp_path, {'hsv_sat_minn': 111, 'hsv_sat_min': 120})
    assert load_config_file(path, strict=False) == {'hsv_sat_min': 120}


# ------------------------------------------------------------------ 类型
def test_type_coercion(tmp_path):
    path = write_json(tmp_path, {
        'hsv_sat_min': 111.0,        # double -> int
        'sync_queue': 7,             # int
        'depth_front_margin_m': 0,   # int -> float
        'publish_markers': 0,        # 0/1 -> bool
        'blue_hue_ranges': [95.0, 135.0],   # float 数组 -> int 数组
    })
    cfg = load_config_file(path)
    assert cfg['hsv_sat_min'] == 111 and isinstance(cfg['hsv_sat_min'], int)
    assert cfg['sync_queue'] == 7
    assert cfg['depth_front_margin_m'] == 0.0 and isinstance(cfg['depth_front_margin_m'], float)
    assert cfg['publish_markers'] is False
    assert cfg['blue_hue_ranges'] == [95, 135]


@pytest.mark.parametrize('bad', [
    {'hsv_sat_min': '90'},          # 字符串不是数字
    {'hsv_sat_min': 90.5},          # int 参数给了小数
    {'publish_markers': 'yes'},     # bool 参数
    {'depth_min_m': True},          # bool 不是数字
    {'red_hue_ranges': 12},         # 该给数组
    {'red_hue_ranges': []},         # 空数组
    {'red_hue_ranges': [0, '12']},  # 数组元素类型
])
def test_wrong_type_raises(tmp_path, bad):
    path = write_json(tmp_path, bad)
    with pytest.raises(ConfigError):
        load_config_file(path)


# ------------------------------------------------------------------ 取值校验
@pytest.mark.parametrize('bad', [
    {'red_hue_ranges': [0, 12, 165]},        # 不是成对
    {'red_hue_ranges': [0, 200]},            # 超出 0..180
    {'blue_hue_ranges': [135, 95]},          # lo > hi
    {'depth_min_m': 2.0, 'depth_max_m': 1.0},  # 顺序反了
    {'radius_scale_min': 1.5, 'radius_scale_max': 1.4},
    {'mixed_ratio_min': 0.7},                # 必须 < 0.5
    {'mixed_max_aspect': 0.5},               # 必须 >= 1
    {'hsv_sat_min': 300},
    {'processing_rate_hz': 0},
    {'min_area_px': 0},
    {'color_topic': '  '},
])
def test_invalid_values_raise(tmp_path, bad):
    path = write_json(tmp_path, bad)
    with pytest.raises(ConfigError):
        load_config_file(path)


def test_validate_defaults_ok():
    assert validate_config(dict(DEFAULT_CONFIG)) is not None


# ------------------------------------------------------------------ 文件错误
def test_missing_file_raises(tmp_path):
    with pytest.raises(ConfigError, match='不存在'):
        load_config_file(str(tmp_path / 'nope.json'))


def test_broken_json_raises(tmp_path):
    path = write_json(tmp_path, '{"hsv_sat_min": 100,,}')
    with pytest.raises(ConfigError, match='不是合法 JSON'):
        load_config_file(path)


def test_top_level_must_be_object(tmp_path):
    path = write_json(tmp_path, '[1, 2, 3]')
    with pytest.raises(ConfigError, match='顶层'):
        load_config_file(path)


# ------------------------------------------------------- 可视化界面开关
def test_enable_dashboard_default_true():
    assert DEFAULT_CONFIG['enable_dashboard'] is True
    assert merge_with_defaults({})['enable_dashboard'] is True


def test_enable_dashboard_can_be_disabled(tmp_path):
    path = write_json(tmp_path, {'enable_dashboard': False})
    assert load_config_file(path)['enable_dashboard'] is False
    # 0/1 也接受（和现有 bool 参数一致）
    path = write_json(tmp_path, {'enable_dashboard': 0})
    assert load_config_file(path)['enable_dashboard'] is False


def test_enable_dashboard_rejects_non_bool(tmp_path):
    path = write_json(tmp_path, {'enable_dashboard': 'yes'})
    with pytest.raises(ConfigError):
        load_config_file(path)


def test_shipped_json_has_enable_dashboard():
    with open(SRC_JSON, encoding='utf-8') as f:
        data = json.load(f)
    assert data.get('enable_dashboard') is True
