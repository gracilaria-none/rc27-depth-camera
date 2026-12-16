"""基于目标自身三维轮廓的 RGB-D 检测。输入为 RGB8、对齐的米制深度和本帧内参。"""

from dataclasses import dataclass, field
from math import cos, radians
from time import perf_counter

import cv2
import numpy as np

from _rgbd_free_geometry import Geometry
from .config import load
from .stacking import STACK_TYPE_CODES, classify_height, tower_type, two_layer_type

SINGLE_CODES = {'red': 1, 'blue': 2, 'mixed': 3}


@dataclass
class Detection:
    color: str
    centroid: list
    extent: list
    confidence: float
    cube_size_m: float
    red_ratio: float
    blue_ratio: float
    color_source: str = 'rgb'
    color_conflict: bool = False
    size_matches: list = field(default_factory=list)
    size_class: str = 'unknown'
    size_error: float = 0.0
    cube_size_aspect: float = 1.0
    shape_debug: dict = field(default_factory=dict)
    stack: dict = field(default_factory=lambda: {
        'type': '', 'layers': [], 'tower_color': '', 'height_m': 0.0})
    id: int = 0
    area_px: int = 0
    bbox: tuple = ()
    centroid_px: tuple = ()
    distance_m: float = field(init=False)
    shape: str = 'cube'
    merged_parts: int = 1

    def __post_init__(self):
        self.distance_m = float(np.linalg.norm(self.centroid))

    @property
    def code(self):
        return STACK_TYPE_CODES.get(self.stack['type'], SINGLE_CODES[self.color])


def object_center(fit, size):
    """向内平移已知半边长，多面共同约束中心。切向用可见点中位数稳定。"""
    median = np.asarray(fit['median'])
    planes = []
    for normal, offset, *_ in fit['facets']:
        n = np.asarray(normal)
        if offset > 0:
            n, offset = -n, -offset
        if not any(abs(n @ prior) > cos(radians(15)) for prior, _ in planes):
            planes.append((n, offset))
    if not planes or size <= 0:
        return median
    matrix, rhs = 0.01 * np.eye(3), 0.01 * median
    for n, d in planes:
        matrix += np.outer(n, n)
        rhs += (d - size/2) * n
    return np.linalg.solve(matrix, rhs)


class Detector:
    def __init__(self, config=None):
        self.cfg = c = load(**(config or {}))
        self.geometry = Geometry(c)
        self.sizes = {name: c[f'{name}_cube_size_m'] for name in SINGLE_CODES}
        self.base = max(self.sizes['red'], self.sizes['blue'])
        self.cap = self.sizes['mixed']
        self.erode = np.ones((2*c['color_sample_erode_px'] + 1,)*2, np.uint8)
        self.last_up = None
        self.last_status = 'waiting'
        self.last_stats = {}

    def color_labels(self, rgb):
        return self.geometry.colors(cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV))

    def _color(self, labels, mask, min_pixels=1):
        total = np.count_nonzero(mask)
        if total < min_pixels:
            return 'unknown', 0.0, 0.0
        red = np.count_nonzero((labels == 1) & mask) / total
        blue = np.count_nonzero((labels == 2) & mask) / total
        if not (red or blue) or red + blue < self.cfg['min_color_fraction']:
            name = 'unknown'
        elif min(red, blue) >= self.cfg['mixed_ratio_min']:
            name = 'mixed'
        else:
            name = 'red' if red > blue else 'blue'
        return name, red, blue

    def _single(self, fit, mask, label):
        c = self.cfg
        if fit['n_points'] < 8 or not fit['facets']:
            return None, 'other'
        if c['max_extent_m'] and max(fit['extent']) > c['max_extent_m']:
            return None, 'too_large'
        # Prefer a well-supported sphere over the size fallback for a round silhouette.
        radius = fit['sphere_radius']
        apparent = max(fit['extent'][:2])/2
        if (fit['n_points'] >= 400 and 0.008 <= radius <= 0.30 and
                0.75*apparent <= radius <= 1.4*apparent and
                fit['sphere_rms'] <= 0.008 and fit['sphere_inlier_ratio'] >= 0.80 and
                (fit['sphere_rms'] <= fit['facet_p90']*0.50 or fit['sphere_inlier_ratio'] >= 0.9)):
            return None, 'sphere'
        size = fit['size']
        if fit['aspect'] > c['cube_size_aspect_max']:
            return None, 'not_square'
        errors = sorted((abs(size - side)/side, name) for name, side in self.sizes.items())
        matches = [name for err, name in errors if err <= c['cube_size_tolerance']]
        if not matches:
            return None, 'size_mismatch'
        sample = mask
        if c['color_sample_erode_px']:
            eroded = cv2.erode(mask.view(np.uint8), self.erode, borderType=cv2.BORDER_CONSTANT,
                               borderValue=0).view(bool)
            if eroded.any():
                sample = eroded
        color, red, blue = self._color(label, sample)
        if color == 'unknown':
            return None, 'other'
        if color == 'mixed' and max(mask.shape) > min(mask.shape)*c['mixed_max_aspect']:
            color = 'red' if red >= blue else 'blue'
        conflict = len(matches) == 1 and color != matches[0]
        if conflict:
            color = matches[0]
        # A 20 cm cap can expose just one color. A two-color 35 cm block is invalid.
        if color not in matches or (conflict and color != 'mixed'):
            return None, 'size_mismatch'
        normal, d, ratio, rms = fit['facets'][0]
        coverage = sum(p[2] for p in fit['facets'])
        if len(fit['facets']) >= 2 and coverage >= c['facet_coverage_cube'] - 0.10:
            reason, shape_conf = 'multifacet', min(0.93, 0.62 + 0.31*(coverage-0.75)/0.25)
        elif ratio >= 0.80 and fit['plane_global_rms'] <= 0.0055:
            reason, shape_conf = 'flat_facet', 0.96
        elif ratio >= 0.85:
            reason, shape_conf = 'votes_cube', 0.65
        else:
            reason, shape_conf = 'size_rescue', 0.55
        color_conf = 2*min(red, blue) if color == 'mixed' else max(red, blue)
        if conflict:
            color_conf = max(color_conf, min(0.95, 1-errors[0][0]))
        confidence = 0.5 * (color_conf + shape_conf)
        if confidence < c['min_confidence']:
            return None, 'low_confidence'
        center = object_center(fit, self.sizes[color])
        debug = {'shape': 'cube', 'reason': reason, 'confidence': shape_conf,
                 'plane': {'normal': normal, 'offset': d, 'inlier_ratio': ratio, 'rms': rms},
                 'features': {**fit, 'facet_coverage': coverage}}
        return Detection(color, center.tolist(), fit['extent'], confidence, size, red, blue,
                         color_source='size' if conflict else 'rgb', color_conflict=conflict,
                         size_matches=matches, size_class=matches[0] if len(matches) == 1 else 'unknown',
                         size_error=errors[0][0], cube_size_aspect=fit['aspect'], shape_debug=debug), ''

    def _stack(self, z, mask, label, intr, height, top, up):
        n = classify_height(top, self.base, self.cap, self.cfg['stack_height_tolerance_m'])
        if not n:
            return None, 'other'

        def band(lo, hi):
            return mask & (height >= lo) & (height < hi)

        mid = self.base
        layers = [band(0, mid), band(mid + 0.02, top + 0.02) if n == 2 else band(mid, 2*mid)]
        colors = [self._color(label, layer, 40)[0] for layer in layers]
        kind = two_layer_type(*colors)
        if not kind:
            return None, 'other'
        color = colors[0] if colors[0] == colors[1] else 'mixed'
        tower = ''
        if n == 3:
            upper = band(2*mid + self.cap/2, top + 0.02)
            tower, r, b = self._color(label, upper, 40)
            if tower == 'mixed':
                tower = 'red' if r >= b else 'blue'
            kind = tower_type(tower)
            if not kind:
                return None, 'other'
            color = tower
            # The 0.70 m shoulder belongs to the middle cube. A few mm of
            # noise can otherwise make it look like the cap's upper face.
            layers.append(band(2*mid + 0.012, top + 0.02))
        centers, lows, highs = [], [], []
        for layer, size in zip(layers, (self.base, self.base, self.cap)):
            fit = self.geometry.measure(z, layer.view(np.uint8), intr, up)
            if fit['n_points'] < 20 or not fit['facets']:
                return None, 'other'
            width = fit['horizontal_extent']
            if not size * 0.72 <= width <= size * 1.55:
                return None, 'size_mismatch'
            centers.append(object_center(fit, size))
            lows.append(fit['low'])
            highs.append(fit['high'])
        extent = np.max(highs, axis=0) - np.min(lows, axis=0)
        center = np.mean(centers, axis=0)
        _, red, blue = self._color(label, mask)
        confidence = min(1., red + blue) * (1 - abs(top - (2*self.base + (self.cap if n == 3 else 0))) / top)
        if confidence < self.cfg['min_confidence']:
            return None, 'low_confidence'
        return Detection(color, center.tolist(), extent.tolist(), confidence, top, red, blue,
                         color_source='stack', stack={'type': kind, 'layers': colors,
                                                      'tower_color': tower, 'height_m': top}), ''

    def detect(self, rgb, depth_m, camera):
        start = perf_counter()
        if rgb.dtype != np.uint8 or rgb.shape != (camera.height, camera.width, 3):
            raise ValueError('需要与相机内参同分辨率的 RGB8 图像')
        if depth_m.shape != rgb.shape[:2]:
            raise ValueError('深度图必须对齐到彩色图')
        z = np.ascontiguousarray(depth_m, dtype=np.float32)
        colors = self.color_labels(rgb)
        status, small, regions, labels = self.geometry.segment(z, colors)
        self.last_status = status
        self.last_up = None
        best_area = 0
        discarded = {'too_small': small}
        objects = []
        for key, x, y, w, h, area, px, py in regions:
            x, y, w, h = map(int, (x, y, w, h))
            roi = np.s_[y:y+h, x:x+w]
            mask = labels[roi] == int(key)
            intr = camera.roi(x, y)
            depth = z[roi]
            fit = self.geometry.measure(depth, mask.view(np.uint8), intr, (0, 0, 0))
            if not fit['facets']:
                discarded['no_face'] = discarded.get('no_face', 0) + 1
                continue
            up = np.asarray(fit['up'])
            if fit['size'] >= 2*self.base - self.cfg['stack_height_tolerance_m']:
                fx, fy, cx, cy = intr
                columns = (np.arange(w, dtype=np.float32) - cx) * (up[0]/fx)
                rows = (np.arange(h, dtype=np.float32) - cy) * (up[1]/fy)
                height = depth * (rows[:, None] + columns + up[2])
                bottom, peak = np.percentile(height[mask], [0.5, 99.5])
                height -= bottom
                det, reason = self._stack(depth, mask, colors[roi], intr, height, peak-bottom, up)
            else:
                det, reason = self._single(fit, mask, colors[roi])
            if det is None:
                discarded[reason] = discarded.get(reason, 0) + 1
                continue
            det.bbox, det.area_px, det.centroid_px = (x, y, w, h), int(area), (px, py)
            if area > best_area:
                self.last_up = up
                best_area = area
            objects.append(det)
        objects.sort(key=lambda det: (int(det.centroid_px[1]) // 40, det.centroid_px[0]))
        objects = objects[:self.cfg['max_objects']]
        for i, det in enumerate(objects):
            det.id = i
        self.last_stats = {'candidates': len(regions), 'discarded': discarded,
                           'total_ms': round((perf_counter()-start)*1e3, 3)}
        return objects
