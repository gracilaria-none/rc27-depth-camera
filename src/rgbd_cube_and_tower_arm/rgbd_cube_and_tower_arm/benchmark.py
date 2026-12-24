"""Compare full-frame detection, without ROS transport, rendering, or frame skipping."""

import argparse
from collections import Counter
from dataclasses import asdict
import math
from time import perf_counter_ns

import cv2
import numpy as np

from .camera import Camera
from .detector import Detector, SINGLE_CODES
from .stacking import STACK_TYPE_CODES
from .synthetic import pose, render, scene


def reference(camera):
    # Optional baseline. No imports from the original package in the ARM node.
    from rgbd_cube_and_tower.config_loader import default_config_path, load_config_file
    from rgbd_cube_and_tower.cube_filter import filter_cube_only
    from rgbd_cube_and_tower.depth_first import CubeSizeSpec, DepthFirstConfig
    from rgbd_cube_and_tower.detector_core import DetectorConfig, DetectorCore
    from rgbd_cube_and_tower.geometry import CameraIntrinsics
    from rgbd_cube_and_tower.object_matrix import object_type_code

    cfg = load_config_file(default_config_path())
    core = DetectorCore(DetectorConfig(
        detection_mode=cfg['detection_mode'],
        cube_sizes=CubeSizeSpec(cfg['red_cube_size_m'], cfg['blue_cube_size_m'],
                                cfg['mixed_cube_size_m'], cfg['cube_size_tolerance'],
                                cfg['cube_require_size_match']),
        depth=DepthFirstConfig(object_min_height_m=cfg['object_min_height_m'])))
    intr = CameraIntrinsics(**asdict(camera))
    return (lambda rgb, z: filter_cube_only(core.detect(rgb, z, intr))), object_type_code


def frames(count, camera):
    cases = list(SINGLE_CODES) + list(STACK_TYPE_CODES) + ['offset', 'multi', 'empty']
    for i in range(count):
        name = cases[i % len(cases)]
        phase = math.tau*i/count
        if name == 'multi':
            group = [('red', -0.52), ('blue-tower', 0.), ('mixed', 0.50)]
        elif name == 'empty':
            group = []
        else:
            group = [('blue-red' if name == 'offset' else name, 0.)]
        boxes, expected = [], {}
        eye, _ = pose(phase)
        for kind, x in group:
            obj = scene(kind, x, offset=0.15 if name == 'offset' else 0.)
            boxes.extend(obj)
            center = np.mean([(b.x, -b.bottom - b.size/2, b.z) for b in obj], axis=0)
            code = (SINGLE_CODES | STACK_TYPE_CODES)[kind]
            expected[code] = float(np.linalg.norm(center-eye))
        rgb, z = render(boxes, phase, camera, noise_mm=2.0, holes=0.01, seed=i)
        yield name, rgb, z, expected


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--frames', type=int, default=60, help='number of frames, at least 12')
    parser.add_argument('--compare', action='store_true', help='also run the installed original package')
    parser.add_argument('--check', action='store_true', help='enforce class, distance and timing goals')
    opts = parser.parse_args(args)
    if opts.frames < 12:
        parser.error('--frames must be >= 12')
    camera = Camera()
    core = Detector()
    methods = {'arm': (lambda rgb, z: core.detect(rgb, z, camera), lambda d: d.code)}
    if opts.compare:
        try:
            methods['original'] = reference(camera)
        except (ImportError, FileNotFoundError) as exc:
            parser.error(f'请先构建并 source 原包 rgbd_cube_and_tower。{exc}')
    print(f'{camera.width}x{camera.height}, {opts.frames} frames, OpenCV threads={cv2.getNumThreads()}')
    print('2 mm Gaussian depth noise, 1% holes, 9 types + offset + multi + empty')
    times = {name: [] for name in methods}
    misses = {name: Counter() for name in methods}
    errors = {name: [] for name in methods}
    for kind in ('red', 'blue-red', 'red-tower'):
        rgb, z = render(scene(kind))
        for detect, _ in methods.values():
            detect(rgb, z)
    for i, (case, rgb, z, expected) in enumerate(frames(opts.frames, camera)):
        # Alternate the order to avoid a systematic warm-cache advantage.
        for name in list(methods)[::1 if i % 2 else -1]:
            detect, code = methods[name]
            start = perf_counter_ns()
            objects = detect(rgb, z)
            times[name].append((perf_counter_ns() - start) / 1e6)
            if sorted(map(code, objects)) != sorted(expected):
                misses[name][case] += 1
            for obj in objects:
                if code(obj) in expected:
                    errors[name].append(abs(obj.distance_m - expected[code(obj)]))
    for name, ms in times.items():
        median, p95 = np.percentile(ms, [50, 95])
        correct = len(ms) - misses[name].total()
        print(f'{name}: mean={np.mean(ms):.2f} ms, p50={median:.2f} ms, p95={p95:.2f} ms, '
              f'exact classes={correct}/{len(ms)}, max matched distance error='
              f'{max(errors[name], default=float("inf"))*1000:.1f} mm')
        if misses[name]:
            print(f'  class/count mismatches: {dict(misses[name])}')
    passed = (not misses['arm'] and max(errors['arm'], default=math.inf) <= 0.05 and
              np.percentile(times['arm'], 95) < 1000/30)
    if opts.compare:
        speedup = sum(times['original']) / sum(times['arm'])
        print(f'speedup (total detector time): {speedup:.2f}x')
        passed = passed and speedup >= 10
    if opts.check and not passed:
        return 1
    return 0
