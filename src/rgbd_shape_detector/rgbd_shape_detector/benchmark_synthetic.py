"""合成场景批测：没有实物也能量化形状/颜色识别准确率。

用法::

    ros2 run rgbd_shape_detector benchmark_synthetic --trials 40
    ros2 run rgbd_shape_detector benchmark_synthetic --trials 20 --save-dir /tmp/bench

它会随机生成已知答案的 RGB-D 场景（球/正方体、红/蓝/双色、不同距离和姿态），
跑完整检测流程并与真值比对，输出混淆矩阵和失败原因。
既是自测手段，也是换真实物体后重新标定阈值的工具。
"""

from __future__ import annotations

import argparse
import os
import sys
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

from .annotator import Annotator
from .detection import ColorClass, Detection, ShapeClass
from .detector_core import DetectorConfig, DetectorCore
from .geometry import CameraIntrinsics
from .render import Scene, SceneObject, render_scene

DEFAULT_INTR = CameraIntrinsics(fx=608.45, fy=607.50, cx=316.81, cy=242.29,
                                width=640, height=480)
GROUND_Y = 0.18


@dataclass
class Trial:
    scene: Scene
    objects_gt: List[Tuple[SceneObject, Tuple[float, float]]]  # (物体, 投影中心像素)


def _project(xyz, intr: CameraIntrinsics) -> Optional[Tuple[float, float]]:
    x, y, z = xyz
    if z <= 1e-3:
        return None
    u = intr.fx * x / z + intr.cx
    v = intr.fy * y / z + intr.cy
    if not (0.0 <= u < intr.width and 0.0 <= v < intr.height):
        return None
    return float(u), float(v)


def make_trial(rng: np.random.Generator, intr: CameraIntrinsics,
               with_ground: bool, n_objects: int = 2) -> Optional[Trial]:
    """随机生成一个场景，物体保证完整落在画面内且互不重叠。"""
    shapes = ['cube', 'sphere']
    colors = ['red', 'blue', 'mixed']
    objects: List[SceneObject] = []
    used_px: List[Tuple[float, float, float]] = []   # (u, v, 像素半径)

    for _ in range(n_objects * 8):
        if len(objects) >= n_objects:
            break
        shape = shapes[int(rng.integers(0, len(shapes)))]
        color = colors[int(rng.integers(0, len(colors)))]
        size = float(rng.uniform(0.042, 0.070))
        z = float(rng.uniform(0.45, 1.00))

        if shape == 'cube':
            # 绕 Y 轴的大角度 = 在桌面上转了个角度（能看到两个面）；
            # 另外两个轴给一点扰动，模拟摆放不规整
            rpy = (float(rng.uniform(-0.22, 0.22)),
                   float(rng.uniform(-1.05, 1.05)),
                   float(rng.uniform(-0.60, 0.60)))
        else:
            rpy = (0.0, 0.0, 0.0)

        if with_ground:
            y = GROUND_Y - 0.5 * size
        else:
            y = float(rng.uniform(-0.10, GROUND_Y - 0.5 * size))

        max_x = 0.72 * (intr.cx - 45.0) * z / intr.fx
        x = float(rng.uniform(-max_x, max_x))

        obj = SceneObject(shape, color, (x, y, z), size, rpy)
        center = _project(obj.xyz, intr)
        if center is None:
            continue
        radius_px = 0.5 * size * intr.fx / z
        if not (45 + radius_px < center[0] < intr.width - 45 - radius_px
                and 45 + radius_px < center[1] < intr.height - 45 - radius_px):
            continue
        # 两个物体的投影圆不能重叠，否则颜色连通域会粘在一起（这是分割的固有限制）
        if any(np.hypot(center[0] - px, center[1] - py) < 1.8 * (radius_px + pr)
               for px, py, pr in used_px):
            continue
        objects.append(obj)
        used_px.append((center[0], center[1], radius_px))

    if not objects:
        return None
    scene = Scene(objects=objects, ground=with_ground, ground_y=GROUND_Y)
    gts = [(o, _project(o.xyz, intr)) for o in objects]
    return Trial(scene=scene, objects_gt=[(o, c) for o, c in gts if c is not None])


def match_detections(detections: List[Detection],
                     trial: Trial) -> List[Tuple[Optional[Detection], SceneObject]]:
    """按投影中心点是否落在检测 mask 内做匹配（每个检测最多用一次）。"""
    used = set()
    pairs: List[Tuple[Optional[Detection], SceneObject]] = []
    for obj, (u, v) in trial.objects_gt:
        best_idx = None
        for k, det in enumerate(detections):
            if k in used:
                continue
            x, y, w, h = det.bbox
            if not (x <= u < x + w and y <= v < y + h):
                continue
            inside_mask = det.mask is not None and det.mask[int(v), int(u)]
            if best_idx is None or inside_mask:
                best_idx = k
                if inside_mask:
                    break
        if best_idx is None:
            pairs.append((None, obj))
        else:
            used.add(best_idx)
            pairs.append((detections[best_idx], obj))
    return pairs


def run(trials: int, seed: int, save_dir: Optional[str], intr: CameraIntrinsics,
        config: Optional[DetectorConfig] = None, verbose: bool = False,
        noise_std_mm: float = 2.0, dropout: float = 0.01,
        n_objects: int = 2, mode: str = 'color') -> int:
    rng = np.random.default_rng(seed)
    config = config or DetectorConfig()
    # 深度优先模式必须有支撑面（地面），否则测不出东西
    config.detection_mode = mode
    detector = DetectorCore(config)
    annotator = Annotator()

    stats: Dict[str, int] = {
        'objects': 0, 'detected': 0, 'shape_ok': 0, 'color_ok': 0,
        'both_ok': 0, 'false_positive': 0, 'unknown_shape': 0,
    }
    confusion: Dict[Tuple[str, str], int] = {}
    failures: List[str] = []
    if save_dir:
        os.makedirs(save_dir, exist_ok=True)

    for t in range(trials):
        with_ground = True if mode == 'depth' else bool(rng.integers(0, 2) == 0)
        trial = make_trial(rng, intr, with_ground=with_ground,
                           n_objects=int(rng.integers(1, n_objects + 1)))
        if trial is None:
            continue
        rgb, depth_mm = render_scene(trial.scene, intr, seed=seed + t,
                                     noise_std_mm=noise_std_mm,
                                     dropout=dropout)
        depth_m = depth_mm.astype(np.float32) / 1000.0
        detections = detector.detect(rgb, depth_m, intr)
        pairs = match_detections(detections, trial)
        matched = sum(1 for d, _ in pairs if d is not None)

        for det, obj in pairs:
            stats['objects'] += 1
            if det is None:
                failures.append(f'[trial {t}] 漏检 {obj.shape}/{obj.color} '
                                f'{obj.size * 100:.0f}cm @ {obj.xyz[2]:.2f}m')
                continue
            stats['detected'] += 1
            gt_shape = ShapeClass(obj.shape)
            gt_color = ColorClass(obj.color)
            shape_ok = det.shape == gt_shape
            color_ok = det.color == gt_color
            if det.shape == ShapeClass.UNKNOWN:
                stats['unknown_shape'] += 1
            stats['shape_ok'] += int(shape_ok)
            stats['color_ok'] += int(color_ok)
            stats['both_ok'] += int(shape_ok and color_ok)
            key = (gt_shape.value, det.shape.value)
            confusion[key] = confusion.get(key, 0) + 1
            if not (shape_ok and color_ok) or verbose:
                failures.append(
                    f'[trial {t}] GT={obj.shape}/{obj.color} '
                    f'pred={det.shape.value}/{det.color.value} '
                    f'{det.distance_m:.2f}m conf={det.confidence:.2f} '
                    f'reason={det.shape_result.reason} '
                    f'features={det.shape_result.features.to_dict()}')
        stats['false_positive'] += len(detections) - matched

        if save_dir:
            header = f'trial {t} gt={[(o.shape, o.color) for o, _ in trial.objects_gt]}'
            img = annotator.draw(rgb, detections, header=header)
            for obj, (u, v) in trial.objects_gt:
                cv2.drawMarker(img, (int(u), int(v)), (255, 255, 255),
                               cv2.MARKER_TILTED_CROSS, 10, 1)
            cv2.imwrite(os.path.join(save_dir, f'trial_{t:03d}.png'), img)

    _report(stats, confusion, failures, save_dir)
    total = max(1, stats['objects'])
    combined = stats['both_ok'] / total
    return 0 if combined >= 0.85 else 1


def _report(stats: Dict[str, int], confusion: Dict[Tuple[str, str], int],
            failures: List[str], save_dir: Optional[str]) -> None:
    total = max(1, stats['objects'])
    detected = max(1, stats['detected'])
    print('\n================ 合成场景批测结果 ================')
    print(f"目标数        : {stats['objects']}")
    print(f"检出数        : {stats['detected']}  "
          f"(漏检率 {(stats['objects'] - stats['detected']) / total * 100:.1f}%)")
    print(f"误检数        : {stats['false_positive']}")
    print(f"形状正确      : {stats['shape_ok']}/{detected} "
          f"= {stats['shape_ok'] / detected * 100:.1f}%")
    print(f"颜色正确      : {stats['color_ok']}/{detected} "
          f"= {stats['color_ok'] / detected * 100:.1f}%")
    print(f"形状+颜色都对 : {stats['both_ok']}/{total} "
          f"= {stats['both_ok'] / total * 100:.1f}%")
    print(f"形状判为未知  : {stats['unknown_shape']}")
    print('混淆矩阵 (真值 -> 预测):')
    for (gt, pred), n in sorted(confusion.items()):
        flag = '' if gt == pred else '   <-- 错'
        print(f'  {gt:6s} -> {pred:6s} : {n}{flag}')
    if failures:
        print('\n---- 失败 / 明细 ----')
        for line in failures[:40]:
            print(line)
        if len(failures) > 40:
            print(f'... 还有 {len(failures) - 40} 条')
    if save_dir:
        print(f'\n可视化已保存到 {save_dir}')
    print('=================================================\n')


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description='RGB-D 形状/颜色识别合成场景批测')
    parser.add_argument('--trials', type=int, default=30, help='场景数量 (默认 30)')
    parser.add_argument('--seed', type=int, default=7, help='随机种子')
    parser.add_argument('--save-dir', type=str, default=None,
                        help='把标注后的图像保存到该目录')
    parser.add_argument('--fx', type=float, default=DEFAULT_INTR.fx)
    parser.add_argument('--fy', type=float, default=DEFAULT_INTR.fy)
    parser.add_argument('--cx', type=float, default=DEFAULT_INTR.cx)
    parser.add_argument('--cy', type=float, default=DEFAULT_INTR.cy)
    parser.add_argument('--width', type=int, default=DEFAULT_INTR.width)
    parser.add_argument('--height', type=int, default=DEFAULT_INTR.height)
    parser.add_argument('--noise-std-mm', type=float, default=2.0,
                        help='深度噪声标准差（毫米），真机约 2')
    parser.add_argument('--dropout', type=float, default=0.01,
                        help='深度丢点比例')
    parser.add_argument('--objects', type=int, default=2,
                        help='每个场景最多几个物体')
    parser.add_argument('--mode', choices=('color', 'depth'), default='depth',
                        help='检测模式（默认 depth，与部署配置一致）')
    parser.add_argument('--verbose', action='store_true', help='打印全部明细')
    args = parser.parse_args(argv)

    intr = CameraIntrinsics(fx=args.fx, fy=args.fy, cx=args.cx, cy=args.cy,
                            width=args.width, height=args.height)
    print(f'检测模式: {args.mode}')
    return run(args.trials, args.seed, args.save_dir, intr, verbose=args.verbose,
               noise_std_mm=args.noise_std_mm, dropout=args.dropout,
               n_objects=max(1, args.objects), mode=args.mode)


if __name__ == '__main__':
    sys.exit(main())
