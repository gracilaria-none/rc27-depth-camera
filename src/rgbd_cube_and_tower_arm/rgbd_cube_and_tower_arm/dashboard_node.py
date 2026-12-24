"""独立只读监控：ROS 线程只缓存消息，Qt 定时采样，在本进程画框。"""

from collections import deque
from functools import partial
import os
import signal
import sys
from threading import Lock, Thread
from time import monotonic
from types import SimpleNamespace

import cv2
from cv_bridge import CvBridge
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import QApplication
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Float64MultiArray, String

from .camera import depth_meters
from .config import load
from .dashboard_model import matrix_from_msg, parse_detections
from .dashboard_ui import DashboardWindow
from .outputs import annotate


STREAMS = {'color': '彩色', 'depth': '深度', 'detections': '检测', 'matrix': '矩阵'}


def stamp_ns(image):
    stamp = image.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class Monitor:
    def __init__(self, slop):
        self.slop_ns = slop * 1e9
        self.lock = Lock()
        self.messages = {key: deque(maxlen=5 if key in ('color', 'depth') else 1)
                         for key in STREAMS}
        self.arrivals = {key: deque(maxlen=240) for key in STREAMS}

    def receive(self, key, message):
        with self.lock:
            self.messages[key].append(message)
            self.arrivals[key].append(monotonic())

    def snapshot(self):
        with self.lock:
            now = monotonic()
            rates = []
            recent = {}
            for key, name in STREAMS.items():
                times = self.arrivals[key]
                while times and now - times[0] > 1.0:
                    times.popleft()
                if not times:
                    rates.append(f'{name} 等待数据')
                    self.messages[key].clear()
                else:
                    rates.append(f'{name} {len(times)} Hz')
                recent[key] = tuple(self.messages[key])
        colors, depths = recent['color'], recent['depth']
        payload = parse_detections(recent['detections'][-1].data) if recent['detections'] else None
        matrix = matrix_from_msg(recent['matrix'][-1]) if recent['matrix'] else (0, 3, [])
        color = colors[-1] if colors else None
        depth = depths[-1] if depths else None
        matched = False
        if payload and colors:
            stamp = payload.get('stamp') or {}
            target = stamp.get('sec', 0) * 1_000_000_000 + stamp.get('nanosec', 0)
            exact = next((frame for frame in reversed(colors) if stamp_ns(frame) == target), None)
            if exact is not None:
                color, matched = exact, True
            else:
                rates.append('标注未匹配')
        if color is not None and depths:
            target = stamp_ns(color)
            nearest = min(depths, key=lambda frame: abs(stamp_ns(frame) - target))
            if abs(stamp_ns(nearest) - target) <= self.slop_ns:
                depth = nearest
            else:
                rates.append('深度未同步')
        return color, depth, payload, matrix, matched, ' · '.join(rates)


class DashboardNode(Node):
    def __init__(self):
        super().__init__('rgbd_cube_and_tower_arm_dashboard')
        self.cfg = load(self.declare_parameter('config_file', '').value)
        self.monitor = Monitor(self.cfg['sync_slop_s'])
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        reliable = self.declare_parameter('reliable_input', self.cfg['reliable_input']).value
        image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE) if reliable else qos
        prefix = '/rgbd_cube_and_tower_arm/'
        for key, kind, topic in (
                ('color', Image, self.cfg['color_topic']),
                ('depth', Image, self.cfg['depth_topic']),
                ('detections', String, prefix + 'detections'),
                ('matrix', Float64MultiArray, prefix + 'object_matrix')):
            self.create_subscription(kind, topic, partial(self.monitor.receive, key),
                                     image_qos if kind is Image else qos)


class DashboardApp:
    def __init__(self, node, window):
        self.node = node
        self.window = window
        self.bridge = CvBridge()
        self.last_color = self.last_depth = None
        self.last_overlay = False
        self.last_payload = self.last_matrix = None
        self.ready = False
        self.timer = QTimer(window)
        self.timer.timeout.connect(self.tick)
        self.timer.start(67)

    def tick(self):
        try:
            self.refresh()
            if not self.ready and self.last_overlay and self.last_depth is not None:
                self.node.get_logger().info('已显示彩色标注与深度图')
                self.ready = True
        except Exception as exc:
            self.window.set_status(f'显示数据异常：{exc}')
            self.node.get_logger().warning(str(exc), throttle_duration_sec=3.)

    def refresh(self):
        color, depth, payload, matrix, matched, status = self.node.monitor.snapshot()
        window = self.window
        window.set_status(status)
        if window.paused:
            return
        overlay = matched and window.overlay_box.isChecked()
        if color is None:
            if self.last_color is not None:
                window.clear_color()
            self.last_color = None
            self.last_overlay = False
        elif color is not self.last_color or overlay != self.last_overlay:
            rgb = self.bridge.imgmsg_to_cv2(color, desired_encoding='rgb8')
            if overlay:
                objects = [SimpleNamespace(**obj) for obj in payload['objects']]
                bgr = annotate(rgb, objects, payload['status'], payload['stats']['total_ms'])
            else:
                bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            window.update_image(bgr)
            self.last_color, self.last_overlay = color, overlay
        if depth is None:
            if self.last_depth is not None:
                window.clear_depth()
        elif depth is not self.last_depth:
            window.update_depth(depth_meters(depth, self.node.cfg['depth_scale']))
        self.last_depth = depth
        if payload != self.last_payload:
            window.update_detections(payload)
            self.last_payload = payload
        if matrix != self.last_matrix:
            window.update_matrix(*matrix)
            self.last_matrix = matrix


def spin(node):
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


def main(args=None):
    if not any(os.environ.get(key) for key in ('DISPLAY', 'WAYLAND_DISPLAY', 'QT_QPA_PLATFORM')):
        print('无图形桌面，跳过监控窗口；可用 dashboard:=false 关闭。', file=sys.stderr)
        return 0
    if hasattr(os, 'nice'):
        os.nice(10)
    cv2.setNumThreads(1)
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    app = QApplication([sys.argv[0]])
    rclpy.init(args=args)
    node = DashboardNode()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: app.quit())
    cfg = node.cfg
    window = DashboardWindow('deg' if cfg['angle_in_degrees'] else 'rad',
                             cfg['depth_min_m'], cfg['depth_max_m'])
    dashboard = DashboardApp(node, window)
    thread = Thread(target=spin, args=(node,), daemon=True)
    thread.start()
    window.show()
    try:
        return app.exec_()
    finally:
        dashboard.timer.stop()
        rclpy.try_shutdown()
        thread.join(timeout=2.)
        node.destroy_node()
