"""过滤器单元测试：只保留红色 / 蓝色 / 红蓝混色三种规定立方体。"""

import pytest

from rgbd_cube_and_tower.detection import ColorClass, Detection, ShapeClass
from rgbd_cube_and_tower.cube_filter import filter_cube_only


def make(shape=ShapeClass.CUBE, color=ColorClass.RED,
         matches=(), conflict=False, index=0):
    return Detection(index=index, shape=shape, color=color,
                     size_matches=list(matches), color_conflict=conflict)


def test_keeps_the_three_specified_cubes():
    dets = [
        make(color=ColorClass.RED, matches=['red', 'blue']),
        make(color=ColorClass.BLUE, matches=['red', 'blue'], index=1),
        make(color=ColorClass.MIXED, matches=['mixed'], index=2),
    ]
    kept = filter_cube_only(dets)
    assert [d.color for d in kept] == [ColorClass.RED, ColorClass.BLUE,
                                       ColorClass.MIXED]
    assert [d.index for d in kept] == [0, 1, 2]


def test_drops_spheres_unknown_and_wrong_sizes():
    dets = [
        make(shape=ShapeClass.SPHERE, color=ColorClass.RED, matches=[]),
        make(shape=ShapeClass.UNKNOWN, color=ColorClass.BLUE, matches=[]),
        make(color=ColorClass.UNKNOWN, matches=[]),
        make(color=ColorClass.RED, matches=[]),
        make(color=ColorClass.MIXED, matches=['red', 'blue']),
    ]
    assert filter_cube_only(dets) == []


def test_drops_mixed_coloured_wrong_size():
    """0.35 的双色物体被几何回退成红/蓝并标记 conflict -> 不是规定物体。"""
    det = make(color=ColorClass.RED, matches=['red', 'blue'], conflict=True)
    assert filter_cube_only([det]) == []


def test_keeps_20cm_red_as_mixed_by_policy():
    """200mm 红物体按几何优先判成 mixed（ROBOCON 塔顶），保留。"""
    det = make(color=ColorClass.MIXED, matches=['mixed'], conflict=True)
    kept = filter_cube_only([det])
    assert len(kept) == 1 and kept[0].color == ColorClass.MIXED


def test_reindexes_after_filtering():
    dets = [
        make(shape=ShapeClass.SPHERE),
        make(color=ColorClass.BLUE, matches=['blue'], index=1),
        make(color=ColorClass.MIXED, matches=['mixed'], index=2),
    ]
    kept = filter_cube_only(dets)
    assert [d.index for d in kept] == [0, 1]


def test_package_is_independent_of_the_old_package():
    """新包不 import、也不按包名找旧包（完全独立）。"""
    import pathlib
    import re
    pkg = pathlib.Path(__file__).resolve().parents[1] / 'rgbd_cube_and_tower'
    pattern = re.compile(r'^\s*(from|import)\s+rgbd_shape_detector\b', re.M)
    for path in sorted(pkg.glob('*.py')):
        text = path.read_text(encoding='utf-8')
        assert not pattern.search(text), path.name
        assert "get_package_share_directory('rgbd_shape_detector')" not in text, path.name


def test_keeps_stack_detections():
    det = make(color=ColorClass.MIXED, matches=[])
    det.stack_type = 'red-tower'
    det.tower_color = 'red'
    assert filter_cube_only([det]) == [det]
    bad = make(color=ColorClass.MIXED, matches=[])
    bad.stack_type = 'unknown-stack'
    assert filter_cube_only([bad]) == []
