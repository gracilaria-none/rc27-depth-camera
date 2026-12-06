"""节点级测试：JSON 配置真的被节点读取并生效。"""

import json

import pytest

from rgbd_shape_detector.config_loader import ConfigError, default_config_path


@pytest.fixture(scope='module', autouse=True)
def ros_context():
    import rclpy
    if not rclpy.ok():
        rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def make_node(config_path=None, node_name='rgbd_shape_detector_test'):
    from rclpy.parameter import Parameter
    from rgbd_shape_detector.detector_node import RgbdShapeDetector
    overrides = []
    if config_path is not None:
        overrides.append(Parameter('config_file', value=str(config_path)))
    return RgbdShapeDetector(node_name=node_name, parameter_overrides=overrides)


def test_node_reads_json_values(tmp_path):
    path = tmp_path / 'cfg.json'
    path.write_text(json.dumps({
        'hsv_sat_min': 111,
        'processing_rate_hz': 3.0,
        'max_extent_m': 0.15,
        'radius_scale_max': 1.25,
        'publish_debug_mask': True,
        'adaptive_thresholds': False,
        'noise_threshold_scale': 4.0,
        'angle_in_degrees': True,
        'angle_reference_deg': 15.0,
    }), encoding='utf-8')

    node = make_node(path)
    try:
        assert node.detector_config.color.sat_min == 111
        assert node.processing_rate_hz == pytest.approx(3.0)
        assert node.detector_config.max_extent_m == pytest.approx(0.15)
        assert node.detector_config.shape.radius_scale_max == pytest.approx(1.25)
        assert node.publish_debug_mask is True
        assert node.detector_config.shape.adaptive_thresholds is False
        assert node.detector_config.shape.noise_threshold_scale == pytest.approx(4.0)
        # 物体矩阵话题：发布器已建立、角度参数生效
        assert node.publish_object_matrix is True
        assert node.pub_matrix is not None
        assert node.angle_in_degrees is True
        assert node.angle_reference_deg == pytest.approx(15.0)
        # 没写的参数仍然用默认值
        assert node.detector_config.color.val_min == 40
    finally:
        node.destroy_node()


def test_node_auto_loads_shipped_json():
    if default_config_path() is None:
        pytest.skip('尚未 colcon build / source install')
    node = make_node(None, node_name='rgbd_shape_detector_auto')
    try:
        assert node._config_path == default_config_path()
        assert node.detector_config.color.sat_min == 90
        assert node.detector_config.shape.sphere_facet_ratio_max == pytest.approx(0.50)
    finally:
        node.destroy_node()


def test_node_unknown_key_raises(tmp_path):
    path = tmp_path / 'bad.json'
    path.write_text('{"hsv_sat_minn": 111}', encoding='utf-8')
    with pytest.raises(ConfigError, match='hsv_sat_minn'):
        make_node(path, node_name='rgbd_shape_detector_bad')


def test_node_missing_file_raises(tmp_path):
    with pytest.raises(ConfigError, match='不存在'):
        make_node(tmp_path / 'nope.json', node_name='rgbd_shape_detector_missing')
