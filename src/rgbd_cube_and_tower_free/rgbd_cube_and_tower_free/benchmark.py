"""Compare full-frame detection, without ROS transport, rendering, or frame skipping."""

import argparse
from collections import Counter
import math
from time import perf_counter_ns

import cv2
import numpy as np

from .camera import Camera
from .detector import Detector, SINGLE_CODES
from .stacking import STACK_TYPE_CODES
from .synthetic import pose, render, scene


def frames(count, camera, floor_visible=False):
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
        rgb, z = render(boxes, phase, camera, noise_mm=2.0, holes=0.01, seed=i, floor_visible=floor_visible)
        yield name, rgb, z, expected


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--frames', type=int, default=60, help='number of frames, at least 12')
    parser.add_argument('--floor', action='store_true', help='include a colored floor')
    parser.add_argument('--check', action='store_true', help='enforce class, distance and timing goals')
    opts = parser.parse_args(args)
    if opts.frames < 12:
        parser.error('--frames must be >= 12')
    camera = Camera()
    core = Detector()
    print(f'{camera.width}x{camera.height}, {opts.frames} frames, OpenCV threads={cv2.getNumThreads()}')
    print('2 mm Gaussian depth noise, 1% holes, 9 types + offset + multi + empty')
    times, misses, errors = [], Counter(), []
    for kind in ('red', 'blue-red', 'red-tower'):
        core.detect(*render(scene(kind), floor_visible=opts.floor), camera)
    for case, rgb, depth, expected in frames(opts.frames, camera, opts.floor):
        start = perf_counter_ns()
        objects = core.detect(rgb, depth, camera)
        times.append((perf_counter_ns() - start) / 1e6)
        if sorted(obj.code for obj in objects) != sorted(expected):
            misses[case] += 1
        for obj in objects:
            if obj.code in expected:
                errors.append(abs(obj.distance_m - expected[obj.code]))
    median, p95 = np.percentile(times, [50, 95])
    worst = max(errors, default=math.inf)
    print(f'floor={opts.floor}, mean={np.mean(times):.2f} ms, p50={median:.2f} ms, '
          f'p95={p95:.2f} ms, exact classes={len(times)-misses.total()}/{len(times)}, '
          f'max distance error={worst*1000:.1f} mm')
    if misses:
        print(f'  class/count mismatches: {dict(misses)}')
    passed = not misses and worst <= 0.05 and p95 < 1000/30
    if opts.check and not passed:
        return 1
    return 0
