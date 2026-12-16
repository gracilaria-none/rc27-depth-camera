"""Full RGB-D pipeline, from rendered geometry to strict type codes."""

import math

import numpy as np
import pytest

from rgbd_cube_and_tower_free.camera import Camera
from rgbd_cube_and_tower_free.detector import Detector, object_center
from rgbd_cube_and_tower_free.synthetic import Box, PALETTE, pose, render, scene


@pytest.fixture
def core():
    return Detector()


@pytest.mark.parametrize('kind, code', [
    ('red', 1), ('blue', 2), ('mixed', 3), ('blue-red', 20), ('red-blue', 21),
    ('blue-blue', 22), ('red-red', 23), ('red-tower', 24), ('blue-tower', 25),
])
def test_moving_camera(core, kind, code):
    boxes = scene(kind)
    center = np.mean([(b.x, -b.bottom - b.size/2, b.z) for b in boxes], axis=0)
    for i, phase in enumerate((0., 1.2, -1.4, 5*math.pi/6, 11*math.pi/6)):
        eye, rotation = pose(phase)
        rgb, depth = render(boxes, phase, noise_mm=2, holes=0.02, seed=i)
        obj, = core.detect(rgb, depth, Camera())
        assert obj.code == code
        assert core.last_status == 'ok'
        # Validate both the changing orientation and the camera-relative centre.
        assert core.last_up == pytest.approx(-rotation[1], abs=0.04)
        assert obj.centroid == pytest.approx(rotation.T @ (center-eye), abs=0.03)
        assert obj.distance_m == pytest.approx(np.linalg.norm(center-eye), abs=0.025)
        if code in (24, 25):
            assert obj.stack['layers'] == ['red', 'blue']
            assert obj.stack['tower_color'] == kind.split('-')[0]
            assert obj.stack['height_m'] == pytest.approx(0.9, abs=0.02)


def test_misaligned_layers_have_separate_centers(core):
    rgb, depth = render(scene('blue-red', offset=0.15))
    obj, = core.detect(rgb, depth, Camera())
    eye, rotation = pose(0.)
    assert obj.code == 20
    assert rotation @ obj.centroid + eye == pytest.approx((0.075, -0.35, 1.95), abs=0.025)


@pytest.mark.parametrize('boxes', [
    [Box(0., 1.95, 0.35, 'blue/red')], [Box(0., 1.95, 0.49, 'red')],
    [Box(0., 1.95, 0.35, 'gray')], [Box(0., 1.95, 0.2, 'gray')],
    scene('red-tower')[:2] + [Box(0., 1.95, 0.2, 'blue/gray', 0.7)],
])
def test_rejected_objects_and_colored_floor(core, boxes):
    assert core.detect(*render(boxes), Camera()) == []
    assert core.last_status == 'ok'


def test_geometry_override_only_for_small_colored_cap(core):
    obj, = core.detect(*render([Box(0., 1.95, 0.20, 'red')]), Camera())
    assert obj.code == 3 and obj.color_conflict and obj.color_source == 'size'


def test_sphere_with_depth_noise_is_not_a_cube(core):
    camera = Camera()
    rgb, depth = render([])
    eye, rotation = pose(0.)
    xx, yy = np.meshgrid(np.arange(camera.width), np.arange(camera.height))
    rays = np.stack([(xx-camera.cx)/camera.fx, (yy-camera.cy)/camera.fy, np.ones_like(xx)], axis=-1)
    center = rotation.T @ (np.array([0., -0.175, 1.95]) - eye)
    a, b, c = np.sum(rays**2, axis=2), rays @ center, center @ center - 0.175**2
    disc = b*b - a*c
    hit = disc >= 0
    depth[hit] = (b[hit] - np.sqrt(disc[hit])) / a[hit]
    depth[hit] += np.random.default_rng(42).normal(0., 0.002, hit.sum())
    rgb[hit] = PALETTE['red']
    assert core.detect(rgb, depth, camera) == []
    assert core.last_stats['discarded'].get('sphere') == 1


def test_lost_depth_does_not_reuse_results(core):
    rgb, depth = render(scene('blue'))
    assert len(core.detect(rgb, depth, Camera())) == 1
    for value, status in [(0, 'not_enough_depth'), (np.inf, 'not_enough_depth'),
                          (np.nan, 'not_enough_depth')]:
        assert core.detect(rgb, np.full_like(depth, value), Camera()) == []
        assert core.last_up is None and core.last_status == status
    assert len(core.detect(rgb, depth, Camera())) == 1


@pytest.mark.parametrize('count', [3, 4, 5])
def test_reject_piles_of_small_blocks(core, count):
    boxes = [Box(0., 1.95, 0.2, 'red', index * 0.2) for index in range(count)]
    assert not core.detect(*render(boxes), Camera())


def test_empty_background_and_visible_floor(core):
    for visible in (False, True):
        assert not core.detect(*render([], floor_visible=visible), Camera())
        assert core.last_up is None
        obj, = core.detect(*render(scene('red-tower'), floor_visible=visible), Camera())
        assert obj.code == 24


@pytest.mark.parametrize('kind, code', [('red', 1), ('mixed', 3), ('blue-red', 20),
                                         ('red-tower', 24), ('blue-tower', 25)])
def test_level_camera_with_distant_wall(core, monkeypatch, kind, code):
    from rgbd_cube_and_tower_free import synthetic

    eye = np.array([0., -0.5, 0.], np.float32)
    monkeypatch.setattr(synthetic, 'pose', lambda phase: (eye, np.eye(3, dtype=np.float32)))
    boxes = scene(kind)
    rgb, depth = render(boxes, noise_mm=2, holes=0.01)
    depth[np.all(rgb == (44, 49, 58), axis=2)] = 2.8
    obj, = core.detect(rgb, depth, Camera())
    center = np.mean([(box.x, -box.bottom-box.size/2, box.z) for box in boxes], axis=0)
    assert obj.code == code
    assert obj.centroid == pytest.approx(center-eye, abs=0.03)


def test_paint_on_wall_is_not_an_object(core):
    rgb, depth = render([])
    rgb[200:290, 200:290] = PALETTE['red']
    depth.fill(2.)
    assert core.detect(rgb, depth, Camera()) == []
    assert core.last_status == 'ok'


def test_depth_discontinuity_separates_adjacent_colors(core):
    rgb, depth = render([])
    rgb[180:272, 200:292] = PALETTE['blue']
    depth[180:272, 200:292] = 2.
    rgb[180:301, 292:413] = PALETTE['red']
    depth[180:301, 292:413] = 1.5
    assert sorted(obj.code for obj in core.detect(rgb, depth, Camera())) == [1, 2]


def test_center_with_two_faces_and_duplicate_plane():
    fit = {'median': (0.28, 0, 1.02), 'facets': [
        ((0, 0, -1), -1, 0.6), ((-1, 0, 0), -0.15, 0.3), ((0, 0, 1), 1, 0.1)]}
    assert object_center(fit, 0.35) == pytest.approx((0.325, 0, 1.175), abs=0.003)


def test_misaligned_inputs(core):
    rgb, depth = render(scene('blue'))
    with pytest.raises(ValueError):
        core.detect(rgb, depth[:-1], Camera())
    with pytest.raises(ValueError):
        core.detect(rgb[:, :-1], depth, Camera())
