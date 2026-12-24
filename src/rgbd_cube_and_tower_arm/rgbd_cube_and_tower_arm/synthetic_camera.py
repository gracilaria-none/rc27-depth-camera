"""无相机演示源。预先生成环形轨迹，定时器只负责加时间戳和发布。"""

import math

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from .camera import Camera
from .config import load
from .synthetic import base_pose, render, scene


class SyntheticCamera(Node):
    def __init__(self):
        super().__init__('rgbd_cube_and_tower_arm_synthetic_camera')
        cfg = load(self.declare_parameter('config_file', '').value)
        fps = self.declare_parameter('fps', 30.0).value
        self.pose_pub = self.create_publisher(
            TransformStamped, '/rgbd_cube_and_tower_arm/sim/camera_transform', 1)
        self.info_pub = self.create_publisher(CameraInfo, cfg['camera_info_topic'], 1)
        self.color_pub = self.create_publisher(Image, cfg['color_topic'], 1)
        self.depth_pub = self.create_publisher(Image, cfg['depth_topic'], 1)
        camera = Camera()
        self.info = CameraInfo(width=camera.width, height=camera.height)
        self.info.k = [camera.fx, 0., camera.cx, 0., camera.fy, camera.cy, 0., 0., 1.]
        self.info.header.frame_id = 'synthetic_color_optical_frame'
        bridge = CvBridge()
        boxes = scene('red', -0.52) + scene('blue-tower') + scene('mixed', 0.5)
        self.frames = []
        for i in range(60):
            phase = math.tau*i/60
            rotation, eye = base_pose(phase)
            pose = TransformStamped(child_frame_id=self.info.header.frame_id)
            pose.header.frame_id = 'sim_base'
            t, q = pose.transform.translation, pose.transform.rotation
            t.x, t.y, t.z = map(float, eye)
            vector = cv2.Rodrigues(rotation)[0].ravel()
            half = np.linalg.norm(vector) / 2
            q.x, q.y, q.z = map(float, vector * (0.5 * np.sinc(half / math.pi)))
            q.w = math.cos(half)
            rgb, z = render(boxes, phase=phase, noise_mm=2, holes=0.01, seed=i)
            raw = np.rint(z / (cfg['depth_scale'] or 0.001)).astype(np.uint16)
            self.frames.append((bridge.cv2_to_imgmsg(rgb, 'rgb8'), bridge.cv2_to_imgmsg(raw, '16UC1'), pose))
        self.index = 0
        self.create_timer(1/fps, self._publish)
        self.get_logger().info(f'合成相机已就绪，640×480 @ {fps:g} Hz')

    def _publish(self):
        color, depth, pose = self.frames[self.index]
        self.info.header.stamp = self.get_clock().now().to_msg()
        color.header = depth.header = self.info.header
        pose.header.stamp = self.info.header.stamp
        self.pose_pub.publish(pose)
        self.info_pub.publish(self.info)
        self.color_pub.publish(color)
        self.depth_pub.publish(depth)
        self.index = (self.index + 1) % len(self.frames)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SyntheticCamera()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
