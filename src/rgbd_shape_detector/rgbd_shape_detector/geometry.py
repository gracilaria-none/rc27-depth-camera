"""相机内参与「深度图 -> 三维点」的几何工具（纯 numpy）。"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np


@dataclass
class CameraIntrinsics:
    """针孔相机内参（光学坐标系：X 右、Y 下、Z 前）。"""

    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    def __post_init__(self) -> None:
        if self.fx <= 0.0 or self.fy <= 0.0:
            raise ValueError(f'非法内参 fx={self.fx}, fy={self.fy}')

    # ------------------------------------------------------------------ 构造
    @classmethod
    def from_camera_info(cls, msg) -> 'CameraIntrinsics':
        """从 sensor_msgs/CameraInfo 构造；优先用 p[]，退化时用 k[]。"""
        k = list(msg.k)
        p = list(msg.p)
        fx, cx = (p[0], p[2]) if len(p) >= 3 and p[0] > 0.0 else (k[0], k[2])
        fy, cy = (p[5], p[6]) if len(p) >= 7 and p[5] > 0.0 else (k[4], k[5])
        return cls(fx=float(fx), fy=float(fy), cx=float(cx), cy=float(cy),
                   width=int(msg.width), height=int(msg.height))

    @classmethod
    def from_dict(cls, d: dict) -> 'CameraIntrinsics':
        return cls(fx=float(d['fx']), fy=float(d['fy']), cx=float(d['cx']),
                   cy=float(d['cy']), width=int(d['width']), height=int(d['height']))

    def scaled(self, width: int, height: int) -> 'CameraIntrinsics':
        """按分辨率线性缩放内参（图像被 resize 时用）。"""
        sx = float(width) / float(self.width)
        sy = float(height) / float(self.height)
        return CameraIntrinsics(fx=self.fx * sx, fy=self.fy * sy,
                                cx=self.cx * sx, cy=self.cy * sy,
                                width=int(width), height=int(height))

    # ------------------------------------------------------------- 坐标变换
    def pixel_to_camera(self, u: float, v: float, z: float) -> np.ndarray:
        """单个像素 + 深度(米) -> 相机坐标(米)。"""
        return np.array([(u - self.cx) / self.fx * z,
                         (v - self.cy) / self.fy * z,
                         z], dtype=float)

    def point_grid(
        self,
        depth_m: np.ndarray,
        depth_min_m: float = 0.05,
        depth_max_m: float = 3.0,
    ) -> np.ndarray:
        """整幅深度图(米) -> (H, W, 3) 点云网格，无效深度填 NaN。

        无效深度包括：nan / inf / 0 / 超出 [depth_min_m, depth_max_m]。
        """
        z = np.asarray(depth_m, dtype=np.float32)
        if z.shape[:2] != (self.height, self.width):
            raise ValueError(
                f'深度图尺寸 {z.shape[:2]} 与内参 {(self.height, self.width)} 不一致；'
                '本包要求深度图已对齐到彩色图（aligned_depth_to_color）。')
        valid = np.isfinite(z) & (z > depth_min_m) & (z < depth_max_m)
        z = np.where(valid, z, np.float32('nan'))
        u = np.arange(self.width, dtype=np.float32)
        v = np.arange(self.height, dtype=np.float32)
        x = (u[None, :] - np.float32(self.cx)) * (np.float32(1.0) / self.fx) * z
        y = (v[:, None] - np.float32(self.cy)) * (np.float32(1.0) / self.fy) * z
        return np.stack([x, y, z], axis=-1)

    def to_dict(self) -> dict:
        return {'fx': self.fx, 'fy': self.fy, 'cx': self.cx, 'cy': self.cy,
                'width': self.width, 'height': self.height}

    @property
    def fov_deg(self) -> tuple[float, float]:
        import math
        return (math.degrees(2.0 * math.atan(self.width / (2.0 * self.fx))),
                math.degrees(2.0 * math.atan(self.height / (2.0 * self.fy))))


def depth_image_to_meters(msg, depth_scale: Optional[float] = None) -> np.ndarray:
    """把 sensor_msgs/Image 深度图转成 float32 米制深度图。

    支持 ``16UC1``（毫米，RealSense 默认）、``32FC1``（米）、``mono16``。
    ``depth_scale`` 非空时，对整数编码按 ``raw * depth_scale`` 处理
    （例如深度以 0.001 m 为单位时传 0.001；RealSense 的 16UC1 传 0.001 也等价）。
    """
    h, w = int(msg.height), int(msg.width)
    enc = str(msg.encoding).lower()
    step = int(msg.step)
    data = bytes(msg.data)
    if len(data) < h * step:
        raise ValueError(f'深度数据长度 {len(data)} < height*step={h * step}')

    if enc in ('16uc1', 'mono16'):
        # 按 uint16 直接视图，兼容 step 里有 padding 的情况
        cols = step // 2
        raw = np.frombuffer(data, dtype=np.uint16, count=h * cols).reshape(h, cols)[:, :w]
        if depth_scale is None:
            depth_scale = 0.001
        z = raw.astype(np.float32) * np.float32(depth_scale)
    elif enc in ('32fc1', '32fc'):
        cols = step // 4
        raw = np.frombuffer(data, dtype=np.float32, count=h * cols).reshape(h, cols)[:, :w]
        z = raw.astype(np.float32)
        if depth_scale is not None:
            z = z * np.float32(depth_scale)
    else:
        raise ValueError(f'不支持的深度编码: {msg.encoding}（期望 16UC1 / 32FC1）')

    z = z.reshape(h, w)
    z[~np.isfinite(z)] = np.nan
    z[z <= 0.0] = np.nan
    return z
