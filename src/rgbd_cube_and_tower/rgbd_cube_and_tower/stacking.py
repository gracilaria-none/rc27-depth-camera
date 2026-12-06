"""叠放 / 塔的高度分层与类型判定（纯函数，方便单测）。"""

#: 允许输出的叠放类型
STACK_TYPES = (
    'blue-red', 'red-blue', 'blue-blue', 'red-red',
    'red-tower', 'blue-tower',
)

#: 叠放类型 -> 矩阵类型码
STACK_TYPE_CODES = {
    'blue-red': 20,
    'red-blue': 21,
    'blue-blue': 22,
    'red-red': 23,
    'red-tower': 24,
    'blue-tower': 25,
}

#: 叠放类型 -> 中文名
STACK_TYPE_NAMES = {
    'blue-red': '蓝红叠放（蓝下红上）',
    'red-blue': '红蓝叠放（红下蓝上）',
    'blue-blue': '蓝蓝叠放',
    'red-red': '红红叠放',
    'red-tower': '红塔',
    'blue-tower': '蓝塔',
}


def classify_height(height_m: float, base_h: float, top_h: float,
                    tolerance: float) -> int:
    """按总高度判断是两层叠放（2）、完整塔（3）还是都不是（0）。

    两层 = 2×base_h；完整塔 = 2×base_h + top_h。测量高度落在容差内时，
    两个范围可能重叠（例如 0.80 m），取更近的那一类。
    """
    two = 2.0 * base_h
    tower = two + top_h
    if abs(height_m - two) <= tolerance and abs(height_m - tower) <= tolerance:
        return 2 if abs(height_m - two) <= abs(height_m - tower) else 3
    if abs(height_m - two) <= tolerance:
        return 2
    if abs(height_m - tower) <= tolerance:
        return 3
    return 0


def two_layer_type(bottom: str, top: str) -> str:
    """两层叠放：底层/顶层颜色 -> 类型名；不是纯红/蓝返回空串。"""
    if bottom in ('red', 'blue') and top in ('red', 'blue'):
        return f'{bottom}-{top}'
    return ''


def tower_type(upper_half: str) -> str:
    """完整塔：小立方体上半颜色 -> 红塔/蓝塔；不是纯红/蓝返回空串。"""
    if upper_half in ('red', 'blue'):
        return f'{upper_half}-tower'
    return ''
