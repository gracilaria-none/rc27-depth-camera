"""叠放/塔高度分层与类型判定的纯函数测试。"""

from rgbd_cube_and_tower.stacking import (STACK_TYPE_CODES, classify_height,
                                          tower_type, two_layer_type)


def test_classify_height_two_layer_and_tower():
    assert classify_height(0.70, 0.35, 0.20, 0.12) == 2
    assert classify_height(0.68, 0.35, 0.20, 0.12) == 2
    assert classify_height(0.90, 0.35, 0.20, 0.12) == 3
    assert classify_height(0.88, 0.35, 0.20, 0.12) == 3
    # 0.35 + 0.20 不是规定叠放
    assert classify_height(0.55, 0.35, 0.20, 0.12) == 0
    # 单个 0.35 / 0.20 立方体
    assert classify_height(0.35, 0.35, 0.20, 0.12) == 0
    assert classify_height(0.20, 0.35, 0.20, 0.12) == 0


def test_two_layer_types_keep_order():
    assert two_layer_type('blue', 'red') == 'blue-red'
    assert two_layer_type('red', 'blue') == 'red-blue'
    assert two_layer_type('blue', 'blue') == 'blue-blue'
    assert two_layer_type('red', 'red') == 'red-red'
    assert two_layer_type('mixed', 'red') == ''
    assert two_layer_type('red', 'unknown') == ''


def test_tower_types():
    assert tower_type('red') == 'red-tower'
    assert tower_type('blue') == 'blue-tower'
    assert tower_type('mixed') == ''
    assert tower_type('unknown') == ''


def test_type_codes_cover_all_six():
    assert STACK_TYPE_CODES == {
        'blue-red': 20, 'red-blue': 21, 'blue-blue': 22,
        'red-red': 23, 'red-tower': 24, 'blue-tower': 25,
    }
