"""合成场景仿真节点：没有实物时也能验证整条链路。

发布与 D435 命名一致的三路话题（话题名可通过参数改）：

* ``~/color/image_raw``                    sensor_msgs/Image  rgb8
* ``~/aligned_depth_to_color/image_raw``   sensor_msgs/Image  16UC1（毫米）
* ``~/color/camera_info``                  sensor_msgs/CameraInfo

默认内参就是本机 D435 彩色 640x480 的实测值。
"""

from __future__ import annotations

import json
from typing import Optional

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from .geometry import CameraIntrinsics
from .render import render_scene, scene_from_json_or_default


class SceneSimulator(Node):
    """用解析渲染生成 RGB-D 帧并发布。"""

    def __init__(self) -> None:
        super().__init__('scene_simulator')

        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('fx', 608.45)
        self.declare_parameter('fy', 607.50)
        self.declare_parameter('cx', 316.81)
        self.declare_parameter('cy', 242.29)
        self.declare_parameter('frame_id', 'camera_color_optical_frame')
        self.declare_parameter('fps', 10.0)
        self.declare_parameter('noise_std_mm', 2.0)
        self.declare_parameter('dropout', 0.01)
        self.declare_parameter('color_noise', 4.0)
        self.declare_parameter('random_seed', 0)
        self.declare_parameter('animate', False)   # 物体缓慢左右移动
        self.declare_parameter('scene_json', '')   # 留空 = 默认场景

        p = self.get_parameter
        self.intr = CameraIntrinsics(
            fx=float(p('fx').value), fy=float(p('fy').value),
            cx=float(p('cx').value), cy=float(p('cy').value),
            width=int(p('width').value), height=int(p('height').value))
        self.frame_id = str(p('frame_id').value)
        self.fps = max(0.5, float(p('fps').value))
        self.noise_std_mm = float(p('noise_std_mm').value)
        self.dropout = float(p('dropout').value)
        self.color_noise = float(p('color_noise').value)
        self.seed = int(p('random_seed').value)
        self.animate = bool(p('animate').value)
        self.scene = scene_from_json_or_default(str(p('scene_json').value))

        self.pub_color = self.create_publisher(
            Image, '~/color/image_raw', qos_profile_sensor_data)
        self.pub_depth = self.create_publisher(
            Image, '~/aligned_depth_to_color/image_raw', qos_profile_sensor_data)
        self.pub_info = self.create_publisher(
            CameraInfo, '~/color/camera_info', 5)

        self._frame = 0
        self._base_objects = [o.to_dict() for o in self.scene.objects]
        self.timer = self.create_timer(1.0 / self.fps, self._on_timer)
        self.get_logger().info(
            f'场景仿真启动: {self.intr.width}x{self.intr.height} '
            f'{self.fps:.1f} Hz, {len(self.scene.objects)} 个物体')
        self.get_logger().info('场景: ' + json.dumps(self.scene.to_dict(), ensure_ascii=False))

    # ------------------------------------------------------------------ 发布
    def _on_timer(self) -> None:
        stamp = self.get_clock().now().to_msg()
        if self.animate:
            self._update_positions(self._frame)

        rgb, depth_mm = render_scene(
            self.scene, self.intr,
            noise_std_mm=self.noise_std_mm,
            dropout=self.dropout,
            seed=self.seed + self._frame,
            color_noise=self.color_noise)

        color_msg = Image()
        color_msg.header.stamp = stamp
        color_msg.header.frame_id = self.frame_id
        color_msg.height, color_msg.width = rgb.shape[0], rgb.shape[1]
        color_msg.encoding = 'rgb8'
        color_msg.is_bigendian = 0
        color_msg.step = rgb.shape[1] * 3
        color_msg.data = rgb.tobytes()
        self.pub_color.publish(color_msg)

        depth_msg = Image()
        depth_msg.header.stamp = stamp
        depth_msg.header.frame_id = self.frame_id
        depth_msg.height, depth_msg.width = depth_mm.shape[0], depth_mm.shape[1]
        depth_msg.encoding = '16UC1'
        depth_msg.is_bigendian = 0
        depth_msg.step = depth_mm.shape[1] * 2
        depth_msg.data = depth_mm.tobytes()
        self.pub_depth.publish(depth_msg)
        self.pub_info.publish(self._camera_info(stamp))

        self._frame += 1

    def _update_positions(self, frame: int) -> None:
        phase = frame * 0.05
        for obj, base in zip(self.scene.objects, self._base_objects):
            x = base['xyz'][0] + 0.06 * np.sin(phase + 0.7 * base['xyz'][2])
            obj.xyz = (float(x), float(base['xyz'][1]), float(base['xyz'][2]))

    def _camera_info(self, stamp) -> CameraInfo:
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = self.frame_id
        info.width, info.height = self.intr.width, self.intr.height
        info.distortion_model = 'plumb_bob'
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        k = [self.intr.fx, 0.0, self.intr.cx,
             0.0, self.intr.fy, self.intr.cy,
             0.0, 0.0, 1.0]
        info.k = k
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [self.intr.fx, 0.0, self.intr.cx, 0.0,
                  0.0, self.intr.fy, self.intr.cy, 0.0,
                  0.0, 0.0, 1.0, 0.0]
        return info


def main(args: Optional[list] = None) -> None:
    rclpy.init(args=args)
    node = SceneSimulator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
