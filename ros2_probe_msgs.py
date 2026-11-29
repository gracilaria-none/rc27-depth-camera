#!/usr/bin/env python3
"""
订阅 D435 的各类话题各一帧，打印消息结构（不打印 data 大数组）
配合 ros2_probe_d435.sh 使用
"""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as QOS
from sensor_msgs.msg import CameraInfo, Image, PointCloud2

WANTED = {
    '/camera/camera/color/image_raw': Image,
    '/camera/camera/depth/image_rect_raw': Image,
    '/camera/camera/aligned_depth_to_color/image_raw': Image,
    '/camera/camera/depth/camera_info': CameraInfo,
    '/camera/camera/depth/color/points': PointCloud2,
}

TYPE_NAMES = {Image: 'sensor_msgs/msg/Image',
              CameraInfo: 'sensor_msgs/msg/CameraInfo',
              PointCloud2: 'sensor_msgs/msg/PointCloud2'}


def show_image(topic: str, m: Image) -> None:
    bpp = m.step // m.width if m.width else 0
    print(f'\n[{topic}]')
    print(f'  type            : sensor_msgs/msg/Image')
    print(f'  header.frame_id : {m.header.frame_id}')
    print(f'  header.stamp    : {m.header.stamp.sec}.{m.header.stamp.nanosec:09d}')
    print(f'  width x height  : {m.width} x {m.height}')
    print(f'  encoding        : "{m.encoding}"')
    print(f'  is_bigendian    : {m.is_bigendian}')
    print(f'  step            : {m.step} 字节/行  ({bpp} 字节/像素)')
    print(f'  len(data)       : {len(m.data)}  (应为 step*height = {m.step * m.height})')
    if m.encoding in ('16UC1', 'mono16'):
        print(f'  → 每像素 uint16，单位毫米')


def show_info(topic: str, m: CameraInfo) -> None:
    k = list(m.k)
    d = list(m.d)
    print(f'\n[{topic}]')
    print(f'  type             : sensor_msgs/msg/CameraInfo')
    print(f'  header.frame_id  : {m.header.frame_id}')
    print(f'  width x height   : {m.width} x {m.height}')
    print(f'  distortion_model : "{m.distortion_model}"')
    print(f'  d[]              : {len(d)} 个 -> {[round(x, 6) for x in d]}')
    print(f'  k[] 内参矩阵     : fx={k[0]:.4f}  0  cx={k[2]:.4f}')
    print(f'                     fy={k[4]:.4f}  cy={k[5]:.4f}')
    print(f'  p[] 投影矩阵     : fx={m.p[0]:.4f} fy={m.p[5]:.4f} '
          f'cx={m.p[2]:.4f} cy={m.p[6]:.4f} Tx={m.p[3]:.4f}')
    print(f'  binning          : {m.binning_x} x {m.binning_y}')
    print(f'  roi              : {m.roi.x_offset},{m.roi.y_offset} '
          f'{m.roi.width}x{m.roi.height} do_rectify={m.roi.do_rectify}')


def show_points(topic: str, m: PointCloud2) -> None:
    print(f'\n[{topic}]')
    print(f'  type            : sensor_msgs/msg/PointCloud2')
    print(f'  header.frame_id : {m.header.frame_id}')
    print(f'  height x width  : {m.height} x {m.width}  (点总数 {m.height * m.width})')
    print(f'  point_step      : {m.point_step} 字节/点')
    print(f'  row_step        : {m.row_step}')
    print(f'  is_dense        : {m.is_dense}')
    print(f'  is_bigendian    : {m.is_bigendian}')
    print(f'  len(data)       : {len(m.data)}')
    print(f'  fields          :')
    for f in m.fields:
        print(f'      {f.name:6s} offset={f.offset:<3} datatype={f.datatype} '
              f'(7=FLOAT32) count={f.count}')


class Probe(Node):
    def __init__(self):
        super().__init__('d435_struct_probe')
        self.seen = set()
        for topic, typ in WANTED.items():
            self.create_subscription(
                typ, topic,
                lambda msg, t=topic: self.on_msg(t, msg), QOS)
        self.deadline = time.time() + 20.0
        self.timer = self.create_timer(1.0, self.check)

    def on_msg(self, topic, msg):
        if topic in self.seen:
            return
        self.seen.add(topic)
        if isinstance(msg, Image):
            show_image(topic, msg)
        elif isinstance(msg, CameraInfo):
            show_info(topic, msg)
        elif isinstance(msg, PointCloud2):
            show_points(topic, msg)

    def check(self):
        missing = set(WANTED) - self.seen
        if not missing:
            raise SystemExit(0)
        if time.time() > self.deadline:
            print(f'\n[提示] 以下话题 20 秒内没收到数据（可能未启用对应功能）:')
            for t in sorted(missing):
                print(f'    - {t}')
            raise SystemExit(0)


def main():
    rclpy.init()
    node = Probe()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
