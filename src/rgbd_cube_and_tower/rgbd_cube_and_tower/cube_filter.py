"""发布前的严格过滤：三类规定单立方体 + 六类叠放/塔。

允许的三类（边长由 JSON 里的 ``red/blue/mixed_cube_size_m`` 决定）：

* 红色立方体：颜色 ``red``，且边长命中 ``red`` 档；
* 蓝色立方体：颜色 ``blue``，且边长命中 ``blue`` 档；
* 红蓝混色立方体：颜色 ``mixed``，且边长命中 ``mixed`` 档。

球体、未知形状、未知颜色、边长不匹配任何档位的候选一律丢弃。
另外，如果一个物体“原本是双色、但尺寸只命中红/蓝档”（``color_conflict`` 且颜色被
几何回退成红/蓝），它也不属于任何一类规定物体，丢弃。
"""

from typing import List, Sequence

from .detection import ColorClass, Detection, ShapeClass
from .stacking import STACK_TYPES

#: 允许的颜色类别 -> ``CubeSizeSpec.classify`` 返回的类名
_ALLOWED = {
    ColorClass.RED: 'red',
    ColorClass.BLUE: 'blue',
    ColorClass.MIXED: 'mixed',
}


def filter_cube_only(detections: Sequence[Detection]) -> List[Detection]:
    """只保留三类规定立方体，并重新编号。"""
    kept: List[Detection] = []
    for det in detections:
        if det.stack_type:
            if det.stack_type in STACK_TYPES:
                kept.append(det)
            continue
        if det.shape != ShapeClass.CUBE:
            continue
        expected = _ALLOWED.get(det.color)
        if expected is None:
            continue
        if expected not in det.size_matches:
            continue
        # 双色物体被几何回退成红/蓝（尺寸只命中 0.35 档）——不是规定物体
        if det.color_conflict and det.color in (ColorClass.RED, ColorClass.BLUE):
            continue
        kept.append(det)
    for index, det in enumerate(kept):
        det.index = index
    return kept
