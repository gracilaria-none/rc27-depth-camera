"""配对回调只更新单槽队列，检测和发布在同一个工作线程中顺序完成。"""

from threading import Thread
from time import monotonic_ns

from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float64MultiArray, String
from visualization_msgs.msg import MarkerArray

from .arm import load_arm
from .projection import PoseBuffer, ground_rows
from .camera import Camera, depth_meters
from .config import load
from .detector import Detector
from .latest import LatestFrame
from .outputs import annotate, detections_message, markers, object_matrix


def stamp_ns(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


class RealtimeNode(Node):
    def __init__(self, **kwargs):
        super().__init__('rgbd_cube_and_tower_arm', **kwargs)
        path = self.declare_parameter('config_file', '').value
        params = {k: self.declare_parameter(k, v).value for k, v in load(path).items()}
        self.core = Detector(params)
        self.cfg = c = self.core.cfg
        self.bridge = CvBridge()
        self.camera = None
        self.mailbox = LatestFrame()
        self.expired = 0
        self.processed = 0
        self.max_age_ns = c['max_frame_age_ms'] * 1e6
        reliability = (ReliabilityPolicy.RELIABLE if c['reliable_input']
                       else ReliabilityPolicy.BEST_EFFORT)
        sensor_qos = QoSProfile(depth=1, reliability=reliability)
        self.outputs = {}
        for name, msg_type in [('detections', String), ('object_matrix', Float64MultiArray),
                               ('annotated_image', Image), ('markers', MarkerArray),
                               ('debug_mask', Image)]:
            if c[f'publish_{name}']:
                topic = 'debug/color_mask' if name == 'debug_mask' else name
                # A reliable depth-one writer also accepts best-effort viewers.
                # This lets local consumers request fragment retransmission for RGB8.
                self.outputs[name] = self.create_publisher(msg_type, f'~/{topic}', 1)
        arm = load_arm(self.declare_parameter('arm_config', '').value)
        simulated = self.declare_parameter('synthetic_pose', False).value
        self.poses = None
        if 'object_matrix' in self.outputs and (simulated or arm.calibrated):
            if simulated:
                base, optical, topic = 'sim_base', 'synthetic_color_optical_frame', '~/sim/camera_transform'
            else:
                base, optical, topic = arm.base_frame, arm.camera_frame, '~/camera_transform'
            self.poses = PoseBuffer(base, optical, c['pose_tolerance_s'])
            self.create_subscription(TransformStamped, topic, self.poses.add, 10)
        self.create_subscription(CameraInfo, c['camera_info_topic'], self._info, sensor_qos)
        self.color = Subscriber(self, Image, c['color_topic'], sensor_qos)
        self.depth = Subscriber(self, Image, c['depth_topic'], sensor_qos)
        self.sync = ApproximateTimeSynchronizer([self.color, self.depth], c['sync_queue'], c['sync_slop_s'])
        self.sync.registerCallback(self._pair)
        self.worker = Thread(target=self._run, name='rgbd-detect')
        self.worker.start()
        self.get_logger().info(f"等待对齐 RGB-D 和内参，配对容差 {c['sync_slop_s']*1000:.1f} ms")

    def _info(self, msg):
        try:
            self.camera = Camera.from_info(msg)
        except ValueError as exc:
            self.camera = None
            self.get_logger().warning(str(exc), throttle_duration_sec=2.0)

    def _pair(self, color, depth):
        if self.camera is None:
            self.get_logger().warning('等待有效 CameraInfo', throttle_duration_sec=3.0)
            return
        self.mailbox.put(stamp_ns(color), (color, depth, self.camera))

    def _run(self):
        while (item := self.mailbox.take()) is not None:
            if not rclpy.ok(context=self.context):
                break
            try:
                self._process(*item)
            except Exception as exc:  # A malformed pair must not stop the stream.
                if rclpy.ok(context=self.context):
                    self.get_logger().error(f'跳过错误帧 {exc}', throttle_duration_sec=2.0)

    def _stale(self, start):
        # Sensor timestamps can be in a different clock domain or from a bag.
        # Use steady time for the local queue + processing deadline.
        if self.max_age_ns and monotonic_ns() - start > self.max_age_ns:
            self.expired += 1
            return True
        return False

    def _process(self, start, stamp, pair):
        if self._stale(start):
            return
        color, depth, camera = pair
        queue_ms = (monotonic_ns() - start) / 1e6
        if (color.width, color.height) != (depth.width, depth.height):
            raise ValueError('需要对齐到彩色图的深度图，请启用 align_depth.enable')
        if (camera.width, camera.height) != (color.width, color.height):
            camera = camera.scaled(color.width, color.height)
        encoding = 'passthrough' if color.encoding.lower() == 'rgb8' else 'rgb8'
        rgb = self.bridge.imgmsg_to_cv2(color, desired_encoding=encoding)
        depth_m = depth_meters(depth, self.cfg['depth_scale'])
        objects = self.core.detect(rgb, depth_m, camera)
        if self._stale(start):
            return
        self.processed += 1
        stats = dict(self.core.last_stats, queue_ms=round(queue_ms, 3),
                     pair_delta_ms=round(abs(stamp-stamp_ns(depth))/1e6, 3),
                     local_ms=round((monotonic_ns()-start)/1e6, 3), processed=self.processed,
                     overwritten=self.mailbox.overwritten, out_of_order=self.mailbox.out_of_order,
                     expired=self.expired)
        pubs = self.outputs
        if 'object_matrix' in pubs:
            rows = []
            if not self.core.last_supports:
                status = 'no_ground'
            elif self.poses is None:
                status = 'uncalibrated'
            else:
                pose, status, delta = self.poses.match(stamp, color.header.frame_id)
                stats['pose_delta_ms'] = delta
                stats['matrix_frame'] = self.poses.base
                if pose is not None:
                    rows, status = ground_rows(objects, self.core.last_supports, pose, self.cfg)
            stats['matrix_status'] = status
            pubs['object_matrix'].publish(object_matrix(rows))
        if 'detections' in pubs:
            pubs['detections'].publish(detections_message(color.header, camera, objects,
                                                          self.core.last_status, stats))
        if 'markers' in pubs and pubs['markers'].get_subscription_count():
            pubs['markers'].publish(markers(color.header, objects))
        for name, fmt in (('annotated_image', 'bgr8'), ('debug_mask', 'mono8')):
            if name not in pubs or not pubs[name].get_subscription_count():
                continue
            array = (annotate(rgb, objects, self.core.last_status, stats['total_ms'])
                     if name == 'annotated_image' else self.core.color_labels(rgb) * 100)
            msg = self.bridge.cv2_to_imgmsg(array, encoding=fmt)
            msg.header = color.header
            pubs[name].publish(msg)

    def destroy_node(self):
        self.mailbox.close()
        self.worker.join()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RealtimeNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
