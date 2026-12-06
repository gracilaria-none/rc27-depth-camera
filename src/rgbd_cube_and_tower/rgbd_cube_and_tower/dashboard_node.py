"""可视化界面节点：订阅检测结果，用 PyQt5 窗口显示。

设计
----
* ROS 回调在单独的线程里 spin，只把最新数据放进带锁的 ``_state``；
* Qt 主线程用 QTimer 定时取快照刷新界面（跨线程不碰 Qt 对象）；
* 只读：不发布任何话题，不改检测参数。

运行::

    ros2 run rgbd_cube_and_tower dashboard
    ros2 launch rgbd_cube_and_tower dashboard.launch.py
    ros2 launch rgbd_cube_and_tower dashboard.launch.py demo:=true   # 同时起仿真
"""

from __future__ import annotations

import signal
import sys
import threading
import time
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import rclpy
from cv_bridge import CvBridge
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import QApplication
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float64MultiArray, String

from .config_loader import (ConfigError, default_config_path,
                            load_config_file, merge_with_defaults)
from .dashboard_model import matrix_from_msg, parse_detections
from .dashboard_ui import DashboardWindow

DEFAULT_ANNOTATED = '/rgbd_cube_and_tower/annotated_image'
DEFAULT_DETECTIONS = '/rgbd_cube_and_tower/detections'
DEFAULT_MATRIX = '/rgbd_cube_and_tower/object_matrix'
DEFAULT_DEPTH = '/camera/camera/aligned_depth_to_color/image_raw'
#: 图像与深度配对的左右容差（秒）：两路来自不同话题，时间戳不会完全相同
DEPTH_MATCH_TOLERANCE_S = 0.05


@dataclass
class DashboardSnapshot:
    image: Optional[np.ndarray] = None
    depth: Optional[np.ndarray] = None
    image_stamp: Tuple[int, int] = (0, 0)
    detections: Optional[Dict[str, Any]] = None
    matrix: Optional[Tuple[int, int, List[float]]] = None
    image_count: int = 0
    depth_count: int = 0
    detection_count: int = 0
    matrix_count: int = 0
    last_image_wall: float = 0.0
    last_depth_wall: float = 0.0
    last_detection_wall: float = 0.0
    last_matrix_wall: float = 0.0


class DashboardNode(Node):
    """只订阅、不发布的监控节点。"""

    def __init__(self) -> None:
        super().__init__('rgbd_dashboard')
        self.declare_parameter('config_file', '')
        config_path = str(self.get_parameter('config_file').value or '') \
            or (default_config_path() or '')
        json_config = {}
        if config_path:
            try:
                json_config = merge_with_defaults(load_config_file(config_path))
                self.get_logger().info(f'可视化界面配置: {config_path}')
            except ConfigError as exc:
                self.get_logger().warn(
                    f'可视化界面读取配置失败（用内置默认值）: {exc}')
        # JSON 里的开关作为参数默认值；ROS 覆盖（-p）仍然优先
        self.declare_parameter('enable_dashboard',
                               bool(json_config.get('enable_dashboard', True)))
        self.enable_dashboard = bool(
            self.get_parameter('enable_dashboard').value)
        self.declare_parameter('annotated_topic', DEFAULT_ANNOTATED)
        self.declare_parameter('detections_topic', DEFAULT_DETECTIONS)
        self.declare_parameter('matrix_topic', DEFAULT_MATRIX)
        self.declare_parameter('depth_topic', '')
        self.declare_parameter(
            'depth_min_m', float(json_config.get('depth_min_m', 0.05)))
        self.declare_parameter(
            'depth_max_m', float(json_config.get('depth_max_m', 3.0)))
        self.declare_parameter('angle_unit', '')
        self.declare_parameter('refresh_hz', 15.0)

        self.annotated_topic = str(self.get_parameter('annotated_topic').value)
        self.detections_topic = str(self.get_parameter('detections_topic').value)
        self.matrix_topic = str(self.get_parameter('matrix_topic').value)
        depth_param = str(self.get_parameter('depth_topic').value or '')
        self.depth_topic = (depth_param
                            or str(json_config.get('depth_topic', '') or '')
                            or DEFAULT_DEPTH)
        self.depth_min_m = float(self.get_parameter('depth_min_m').value)
        self.depth_max_m = float(self.get_parameter('depth_max_m').value)
        angle_param = str(self.get_parameter('angle_unit').value or '')
        self.angle_unit = angle_param or (
            'deg' if bool(json_config.get('angle_in_degrees', False)) else 'rad')
        self.refresh_hz = float(self.get_parameter('refresh_hz').value)

        self._bridge = CvBridge()
        self._lock = threading.Lock()
        self._snapshot = DashboardSnapshot()
        # 深度帧先到、图像帧后到时先缓存，按时间戳配对显示（R-002）
        self._depth_buffer: Dict[Tuple[int, int], np.ndarray] = {}
        self.depth_match_tolerance_s = DEPTH_MATCH_TOLERANCE_S

        if not self.enable_dashboard:
            self.get_logger().info(
                '可视化界面已禁用（enable_dashboard=false），不创建窗口')
            return

        self.create_subscription(Image, self.annotated_topic,
                                 self._on_image, qos_profile_sensor_data)
        self.create_subscription(Image, self.depth_topic,
                                 self._on_depth, qos_profile_sensor_data)
        self.create_subscription(String, self.detections_topic,
                                 self._on_detections, 10)
        self.create_subscription(Float64MultiArray, self.matrix_topic,
                                 self._on_matrix, 10)

        self.get_logger().info(
            f'可视化界面已订阅:\n'
            f'  {self.annotated_topic}\n'
            f'  {self.depth_topic}  (depth {self.depth_min_m:.2f}-{self.depth_max_m:.2f} m)\n'
            f'  {self.detections_topic}\n'
            f'  {self.matrix_topic}')

    # ------------------------------------------------------------------ 回调
    def _on_image(self, msg: Image) -> None:
        try:
            bgr = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:  # noqa: BLE001 - 单帧失败不应杀界面
            self.get_logger().error(f'标注图转换失败: {exc}',
                                    throttle_duration_sec=5.0)
            return
        stamp = self._stamp_key(msg)
        with self._lock:
            self._snapshot.image = bgr
            self._snapshot.image_stamp = stamp
            matched = self._take_matching_depth(stamp)
            if matched is not None:
                self._snapshot.depth = matched
            self._snapshot.image_count += 1
            self._snapshot.last_image_wall = time.monotonic()

    def _on_depth(self, msg: Image) -> None:
        try:
            depth = self._bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'深度图转换失败: {exc}',
                                    throttle_duration_sec=5.0)
            return
        stamp = self._stamp_key(msg)
        with self._lock:
            self._snapshot.depth_count += 1
            self._snapshot.last_depth_wall = time.monotonic()
            if (self._snapshot.image is not None
                    and self._stamp_distance(stamp, self._snapshot.image_stamp)
                    <= self.depth_match_tolerance_s):
                self._snapshot.depth = depth
            else:
                self._depth_buffer[stamp] = depth
                while len(self._depth_buffer) > 60:
                    self._depth_buffer.pop(next(iter(self._depth_buffer)))

    # ------------------------------------------------------------ 时间戳配对
    @staticmethod
    def _stamp_key(msg: Image) -> Tuple[int, int]:
        return (int(msg.header.stamp.sec), int(msg.header.stamp.nanosec))

    def _stamp_distance(self, a: Tuple[int, int],
                        b: Tuple[int, int]) -> float:
        return abs((a[0] - b[0]) + (a[1] - b[1]) * 1e-9)

    def _take_matching_depth(self, image_stamp: Tuple[int, int]):
        """取出与这张图像时间戳最接近的缓存深度（容差内）。"""
        best_key = None
        best_dist = None
        for key in list(self._depth_buffer):
            dist = self._stamp_distance(key, image_stamp)
            if (dist <= self.depth_match_tolerance_s
                    and (best_dist is None or dist < best_dist)):
                best_key, best_dist = key, dist
        return None if best_key is None else self._depth_buffer.pop(best_key)

    def _on_detections(self, msg: String) -> None:
        payload = parse_detections(msg.data)
        with self._lock:
            self._snapshot.detections = payload
            self._snapshot.detection_count += 1
            self._snapshot.last_detection_wall = time.monotonic()

    def _on_matrix(self, msg: Float64MultiArray) -> None:
        with self._lock:
            self._snapshot.matrix = matrix_from_msg(msg)
            self._snapshot.matrix_count += 1
            self._snapshot.last_matrix_wall = time.monotonic()

    def snapshot(self) -> DashboardSnapshot:
        with self._lock:
            return DashboardSnapshot(
                image=None if self._snapshot.image is None else self._snapshot.image.copy(),
                depth=None if self._snapshot.depth is None else self._snapshot.depth.copy(),
                image_stamp=self._snapshot.image_stamp,
                detections=self._snapshot.detections,
                matrix=self._snapshot.matrix,
                image_count=self._snapshot.image_count,
                depth_count=self._snapshot.depth_count,
                detection_count=self._snapshot.detection_count,
                matrix_count=self._snapshot.matrix_count,
                last_image_wall=self._snapshot.last_image_wall,
                last_depth_wall=self._snapshot.last_depth_wall,
                last_detection_wall=self._snapshot.last_detection_wall,
                last_matrix_wall=self._snapshot.last_matrix_wall,
            )


class DashboardApp:
    """把节点快照定时刷到窗口上（只在 Qt 主线程执行）。"""

    def __init__(self, node: DashboardNode, window: DashboardWindow) -> None:
        self.node = node
        self.window = window
        self._rendered = (0, 0, 0, 0)      # 已画过 (image, depth, det, matrix)
        self._start_time = time.monotonic()
        # 必须给 timer 一个父对象（或持有 DashboardApp 引用），
        # 否则对象被 GC 后定时器停掉，界面永远不刷新
        self.timer = QTimer(window)
        self.timer.timeout.connect(self.tick)
        period_ms = int(1000.0 / max(1.0, node.refresh_hz))
        self.timer.start(max(10, period_ms))

    def tick(self) -> None:
        snapshot = self.node.snapshot()
        now = time.monotonic()
        counts = (snapshot.image_count, snapshot.depth_count,
                  snapshot.detection_count, snapshot.matrix_count)

        # 用启动以来的平均频率：稳定、不会因为某个 3 秒窗口没收到消息而闪成 0
        elapsed = max(now - self._start_time, 1e-6)
        fps_image, fps_depth, fps_det, fps_matrix = (c / elapsed for c in counts)

        # 只有来了新数据才刷新界面：否则每个 tick 都重复缩放同一帧，白烧 CPU
        if counts[0] != self._rendered[0] and snapshot.image is not None:
            self.window.update_image(snapshot.image)
        if counts[1] != self._rendered[1] and snapshot.depth is not None:
            self.window.update_depth(snapshot.depth)
        if counts[2] != self._rendered[2] and snapshot.detections is not None:
            self.window.update_detections(snapshot.detections)
        if counts[3] != self._rendered[3] and snapshot.matrix is not None:
            self.window.update_matrix(*snapshot.matrix)
        self._rendered = counts

        def _fmt(rate: float) -> str:
            return f'{rate:.1f} Hz' if rate >= 0.05 else '空闲'

        status = (f'彩色 {_fmt(fps_image)} · 深度 {_fmt(fps_depth)} · '
                  f'检测 {_fmt(fps_det)} · 矩阵 {_fmt(fps_matrix)} · '
                  f'累计 {snapshot.image_count}/{snapshot.depth_count}/'
                  f'{snapshot.detection_count}/{snapshot.matrix_count}')
        if snapshot.last_image_wall > 0.0:
            status += f' · 最近图像 {now - snapshot.last_image_wall:.1f}s 前'
        else:
            status += ' · 等待 annotated_image（先启动检测节点）'
        if self.window.paused:
            status = '已暂停 · ' + status
        self.window.set_status(status)


def _install_signal_handlers(app: QApplication) -> None:
    """Qt 事件循环里 Python 的 SIGINT 不会立刻生效，这里显式转成 app.quit()。"""
    def _handler(signum, frame):  # noqa: ARG001
        app.quit()
    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            signal.signal(sig, _handler)
        except (ValueError, OSError):
            pass


def _spin(node: Node) -> None:
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


def _shutdown(node: Node, thread: threading.Thread) -> None:
    rclpy.try_shutdown()
    thread.join(timeout=2.0)
    try:
        node.destroy_node()
    except Exception:  # noqa: BLE001 - 关闭阶段 context 可能已失效
        pass


def main(args: Optional[List[str]] = None) -> int:
    rclpy.init(args=args)
    try:
        node = DashboardNode()
    except Exception as exc:  # noqa: BLE001
        print(f'[dashboard] 节点初始化失败: {exc}', file=sys.stderr)
        rclpy.try_shutdown()
        return 2

    if not node.enable_dashboard:
        rclpy.try_shutdown()
        try:
            node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        return 0

    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    try:
        app = QApplication([sys.argv[0]])
    except Exception as exc:  # noqa: BLE001 - 没有显示环境时给出明确提示
        print(f'[dashboard] 无法创建 Qt 窗口: {exc}', file=sys.stderr)
        print('[dashboard] 需要图形桌面（DISPLAY / WAYLAND_DISPLAY）；'
              '纯 SSH 会话请先开启 X11 转发或改用 ros2 topic echo。', file=sys.stderr)
        rclpy.try_shutdown()
        try:
            node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        return 3

    _install_signal_handlers(app)
    window = DashboardWindow(angle_unit=node.angle_unit,
                             depth_min_m=node.depth_min_m,
                             depth_max_m=node.depth_max_m)
    window.app = DashboardApp(node, window)  # 挂在窗口上，避免定时器被 GC
    thread = threading.Thread(target=_spin, args=(node,), daemon=True)
    thread.start()
    app.aboutToQuit.connect(lambda: _shutdown(node, thread))
    window.show()
    try:
        return int(app.exec_())
    finally:
        if rclpy.ok():
            rclpy.try_shutdown()
        thread.join(timeout=2.0)


if __name__ == '__main__':
    sys.exit(main())
