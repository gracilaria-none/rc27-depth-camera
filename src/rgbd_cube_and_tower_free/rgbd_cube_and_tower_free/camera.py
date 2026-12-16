"""对齐 RGB-D 的针孔内参与深度解码。"""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class Camera:
    width: int = 640
    height: int = 480
    fx: float = 520.0
    fy: float = 520.0
    cx: float = 319.5
    cy: float = 239.5

    def __post_init__(self):
        if (min(self.width, self.height, self.fx, self.fy) <= 0 or
                not all(map(math.isfinite, self.roi()))):
            raise ValueError('非法相机内参')

    @classmethod
    def from_info(cls, msg):
        if msg.p[0] > 0 and msg.p[5] > 0:
            return cls(msg.width, msg.height, msg.p[0], msg.p[5], msg.p[2], msg.p[6])
        return cls(msg.width, msg.height, msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def roi(self, x=0, y=0):
        return self.fx, self.fy, self.cx - x, self.cy - y

    def scaled(self, w, h):
        sx, sy = w / self.width, h / self.height
        return Camera(w, h, self.fx*sx, self.fy*sy, self.cx*sx, self.cy*sy)


def depth_meters(msg, scale=0.0):
    encoding = msg.encoding.lower()
    if encoding in ('16uc1', 'mono16'):
        primitive, default = 'u2', 0.001
    elif encoding in ('32fc1', '32fc'):
        primitive, default = 'f4', 1.0
    else:
        raise ValueError(f'不支持的深度编码 {encoding}')
    dtype = np.dtype(('>' if msg.is_bigendian else '<') + primitive)
    if msg.step < msg.width * dtype.itemsize or len(msg.data) < msg.height * msg.step:
        raise ValueError('深度图数据长度或步长错误')
    raw = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                     strides=(msg.step, dtype.itemsize))
    factor = scale or default
    if factor == 1 and raw.dtype == np.float32 and raw.flags.c_contiguous:
        return raw
    return np.multiply(raw, factor, dtype=np.float32)
