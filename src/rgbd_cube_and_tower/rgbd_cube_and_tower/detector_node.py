"""RGB-D 蓝色/红色 + 正方体/球体识别 ROS 2 节点。

订阅
----
* ``~/color/...``  颜色图（默认 ``/camera/camera/color/image_raw``）
* 对齐深度图（默认 ``/camera/camera/aligned_depth_to_color/image_raw``）
* ``camera_info``（默认 ``/camera/camera/color/camera_info``）

参数
----
全部参数来自 JSON 配置文件（``config_file`` 参数指向，默认用包内
``config/detector_config.json``），详见 :mod:`rgbd_cube_and_tower.config_loader`。

发布
----
* ``~/detections``        std_msgs/String，JSON（含每个目标的全部几何特征）
* ``~/object_matrix``     std_msgs/Float64MultiArray，N x 3 矩阵：
  每行 ``[物体类型码, 距离m, 相对右侧面正方向的角度]``
* ``~/annotated_image``   sensor_msgs/Image，叠加框和标签
* ``~/markers``           visualization_msgs/MarkerArray（RViz2）
* ``~/debug/color_mask``  sensor_msgs/Image mono8（可选）
"""

from __future__ import annotations

import json
import sys
import time
import traceback
from typing import List, Optional, Tuple

import rclpy
from cv_bridge import CvBridge
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float64MultiArray, String
from visualization_msgs.msg import MarkerArray

from .annotator import Annotator, AnnotatorConfig
from .color_segmenter import ColorSegmentConfig
from .config_loader import (ConfigError, default_config_path, load_config_file,
                            merge_with_defaults)
from .detection import ColorClass, Detection, ShapeClass
from .depth_first import CubeSizeSpec, DepthFirstConfig
from .detector_core import DetectorConfig, DetectorCore
from .geometry import CameraIntrinsics, depth_image_to_meters
from .markers import build_markers
from .object_matrix import build_object_matrix
from .shape_classifier import ShapeConfig


class RgbdShapeDetector(Node):
    """检测红色/蓝色物体，并区分正方体、球体、红蓝双色正方体。"""

    #: 子类可覆盖（用于配置错误提示）
    NODE_NAME = 'rgbd_cube_and_tower'

    def __init__(self, node_name: str = 'rgbd_cube_and_tower', **kwargs) -> None:
        super().__init__(node_name, **kwargs)

        self._declare_parameters()
        self._load_parameters()

        self.core = DetectorCore(self.detector_config)
        self.annotator = Annotator(self.annotator_config)
        self.bridge = CvBridge()

        self._intrinsics: Optional[CameraIntrinsics] = None
        self._pending: Optional[Tuple[Image, Image]] = None
        self._last_stamp: Optional[Tuple[int, int]] = None
        self._fps_ema = 0.0
        self._proc_ms_ema = 0.0
        self._last_frame_time: Optional[float] = None

        # ---------------- 发布者 ----------------
        self.pub_detections = self.create_publisher(String, '~/detections', 10)
        self.pub_annotated = None
        self.pub_markers = None
        self.pub_mask = None
        self.pub_matrix = None
        if self.publish_object_matrix:
            self.pub_matrix = self.create_publisher(
                Float64MultiArray, '~/object_matrix', 10)
        if self.publish_annotated_image:
            self.pub_annotated = self.create_publisher(
                Image, '~/annotated_image', qos_profile_sensor_data)
        if self.publish_markers:
            self.pub_markers = self.create_publisher(MarkerArray, '~/markers', 10)
        if self.publish_debug_mask:
            self.pub_mask = self.create_publisher(
                Image, '~/debug/color_mask', qos_profile_sensor_data)

        # ---------------- 订阅 ----------------
        self.create_subscription(CameraInfo, self.camera_info_topic,
                                 self._on_camera_info, qos_profile_sensor_data)
        # QoS 必须用关键字传：Humble 的 message_filters.Subscriber 会把第 4 个
        # 位置参数原样转给 create_subscription(…, callback, qos_profile, …)，
        # 位置传参会变成 "callback 位置收到 qos_profile" 并报 TypeError。
        self.sub_color = Subscriber(
            self, Image, self.color_topic, qos_profile=qos_profile_sensor_data)
        self.sub_depth = Subscriber(
            self, Image, self.depth_topic, qos_profile=qos_profile_sensor_data)
        self.sync = ApproximateTimeSynchronizer(
            [self.sub_color, self.sub_depth],
            queue_size=max(1, self.sync_queue),
            slop=self.sync_slop_s,
        )
        self.sync.registerCallback(self._on_images)

        period = 1.0 / max(0.5, self.processing_rate_hz)
        self.timer = self.create_timer(period, self._on_timer)

        size_info = ''
        cube_sizes = self.detector_config.cube_sizes
        if cube_sizes.configured():
            size_info = (f'\n  正方体尺寸: 红 {cube_sizes.red:.2f} m / '
                         f'蓝 {cube_sizes.blue:.2f} m / 混色 {cube_sizes.mixed:.2f} m'
                         f'（容差 ±{cube_sizes.tolerance * 100:.0f}%）')
        unit = 'deg' if self.angle_in_degrees else 'rad'
        self.get_logger().info(
            f'{self.get_name()} 启动\n'
            f'  color: {self.color_topic}\n'
            f'  depth: {self.depth_topic}\n'
            f'  info : {self.camera_info_topic}\n'
            f'  处理频率: {self.processing_rate_hz:.1f} Hz\n'
            f'  检测模式: {self.detector_config.detection_mode}{size_info}\n'
            f'  物体矩阵: ~/object_matrix（[类型码, 距离m, 角度{unit}]，'
            f'基准 {self.angle_reference_deg:+.1f}°）')

    # ================================================================ 参数
    def _declare_parameters(self) -> None:
        """声明参数：取值 = 代码默认值 <- JSON 配置文件 <- ROS 参数覆盖。

        ``config_file`` 为空时自动使用包内 ``share/.../config/detector_config.json``。
        JSON 里的键会直接成为节点参数的默认值，所以 ``-p``/``--params-file``
        和 launch 传的参数仍然优先生效。
        """
        self.declare_parameter('config_file', '')
        requested = str(self.get_parameter('config_file').value or '').strip()
        config_path = requested or default_config_path()

        user_config = {}
        if config_path:
            try:
                user_config = load_config_file(config_path)
            except ConfigError as exc:
                self.get_logger().fatal(f'配置文件加载失败：{exc}')
                raise

        merged = merge_with_defaults(user_config)
        for name, value in merged.items():
            self.declare_parameter(name, value)

        self._config_path = config_path
        self._json_keys = set(user_config)

        # 记录实际生效的来源，方便排查「改了 JSON 却没生效」
        if config_path:
            self.get_logger().info(
                f'配置文件: {config_path}（JSON 指定 {len(user_config)} 项，'
                f'其余 {len(merged) - len(user_config)} 项用默认值）')
        else:
            self.get_logger().info('未找到 JSON 配置文件，使用代码内置默认值')
        overridden = sorted(
            name for name, value in merged.items()
            if self.get_parameter(name).value != value)
        if overridden:
            self.get_logger().info(
                f'ROS 参数覆盖 {len(overridden)} 项: ' + ', '.join(overridden))

    def _p(self, name: str):
        return self.get_parameter(name).value

    def _load_parameters(self) -> None:
        self.color_topic = str(self._p('color_topic'))
        self.depth_topic = str(self._p('depth_topic'))
        self.camera_info_topic = str(self._p('camera_info_topic'))
        scale = float(self._p('depth_scale'))
        self.depth_scale: Optional[float] = None if scale <= 0.0 else scale
        self.sync_queue = int(self._p('sync_queue'))
        self.sync_slop_s = float(self._p('sync_slop_s'))
        self.processing_rate_hz = float(self._p('processing_rate_hz'))
        self.publish_annotated_image = bool(self._p('publish_annotated_image'))
        self.publish_detections = bool(self._p('publish_detections'))
        self.publish_markers = bool(self._p('publish_markers'))
        self.publish_debug_mask = bool(self._p('publish_debug_mask'))
        self.log_detections = bool(self._p('log_detections'))
        self.publish_object_matrix = bool(self._p('publish_object_matrix'))
        self.angle_reference_deg = float(self._p('angle_reference_deg'))
        self.angle_in_degrees = bool(self._p('angle_in_degrees'))

        color_cfg = ColorSegmentConfig(
            red_hue_ranges=list(self._p('red_hue_ranges')),
            blue_hue_ranges=list(self._p('blue_hue_ranges')),
            sat_min=int(self._p('hsv_sat_min')),
            val_min=int(self._p('hsv_val_min')),
            open_kernel=int(self._p('morph_open')),
            close_kernel=int(self._p('morph_close')),
            min_area_px=int(self._p('min_area_px')),
        )
        shape_cfg = ShapeConfig(
            min_points=int(self._p('min_shape_points')),
            min_extent_m=float(self._p('min_extent_m')),
            ransac_iterations=int(self._p('ransac_iterations')),
            random_seed=int(self._p('random_seed')),
            adaptive_thresholds=bool(self._p('adaptive_thresholds')),
            noise_threshold_scale=float(self._p('noise_threshold_scale')),
            plane_threshold_min_m=float(self._p('plane_threshold_min_m')),
            plane_threshold_max_m=float(self._p('plane_threshold_max_m')),
            sphere_threshold_scale=float(self._p('sphere_threshold_scale')),
            sphere_threshold_min_m=float(self._p('sphere_threshold_min_m')),
            sphere_threshold_max_m=float(self._p('sphere_threshold_max_m')),
            plane_inlier_threshold_m=float(self._p('plane_inlier_threshold_m')),
            facet_min_inlier_ratio=float(self._p('facet_min_inlier_ratio')),
            facet_coverage_cube=float(self._p('facet_coverage_cube')),
            sphere_inlier_threshold_m=float(self._p('sphere_inlier_threshold_m')),
            sphere_rms_max_m=float(self._p('sphere_rms_max_m')),
            sphere_radius_min_m=float(self._p('sphere_radius_min_m')),
            sphere_radius_max_m=float(self._p('sphere_radius_max_m')),
            radius_scale_min=float(self._p('radius_scale_min')),
            radius_scale_max=float(self._p('radius_scale_max')),
            sphere_inlier_ratio_min=float(self._p('sphere_inlier_ratio_min')),
            sphere_min_points=int(self._p('sphere_min_points')),
            sphere_facet_ratio_max=float(self._p('sphere_facet_ratio_max')),
            cube_plane_global_rms_max_m=float(self._p('cube_plane_global_rms_max_m')),
            cube_plane_inlier_ratio_min=float(self._p('cube_plane_inlier_ratio_min')),
            cube_thickness_ratio_max=float(self._p('cube_thickness_ratio_max')),
            normal_max_neighbor_diff_m=float(self._p('normal_max_neighbor_diff_m')),
        )
        self.detector_config = DetectorConfig(
            color=color_cfg,
            shape=shape_cfg,
            depth_min_m=float(self._p('depth_min_m')),
            depth_max_m=float(self._p('depth_max_m')),
            min_area_px=int(self._p('min_area_px')),
            max_extent_m=float(self._p('max_extent_m')),
            max_objects=int(self._p('max_objects')),
            min_confidence=float(self._p('min_confidence')),
            cube_size_aspect_max=float(self._p('cube_size_aspect_max')),
            depth_window_m=float(self._p('depth_window_m')),
            depth_front_margin_m=float(self._p('depth_front_margin_m')),
            mixed_ratio_min=float(self._p('mixed_ratio_min')),
            min_color_fraction=float(self._p('min_color_fraction')),
            mixed_max_aspect=float(self._p('mixed_max_aspect')),
            merge_mixed=bool(self._p('merge_mixed')),
            merge_gap_px=int(self._p('merge_gap_px')),
            merge_depth_tol_m=float(self._p('merge_depth_tol_m')),
            merge_overlap_ratio=float(self._p('merge_overlap_ratio')),
            merge_require_same_shape=bool(self._p('merge_require_same_shape')),
            detection_mode=str(self._p('detection_mode')).lower(),
            cube_sizes=CubeSizeSpec(
                red=float(self._p('red_cube_size_m')),
                blue=float(self._p('blue_cube_size_m')),
                mixed=float(self._p('mixed_cube_size_m')),
                tolerance=float(self._p('cube_size_tolerance')),
                require_match=bool(self._p('cube_require_size_match')),
            ),
            depth=DepthFirstConfig(
                max_support_planes=int(self._p('support_plane_max_count')),
                plane_threshold_m=float(self._p('support_plane_threshold_m')),
                plane_min_inlier_ratio=float(self._p('support_plane_min_ratio')),
                plane_min_extent_m=float(self._p('support_plane_min_extent_m')),
                plane_parallel_deg=float(self._p('support_plane_parallel_deg')),
                plane_max_tilt_deg=float(self._p('support_plane_max_tilt_deg')),
                object_min_height_m=float(self._p('object_min_height_m')),
                object_max_height_m=float(self._p('object_max_height_m')),
                split_jump_m=float(self._p('split_jump_m')),
                plane_region_margin_m=float(self._p('plane_region_margin_m')),
                morph_kernel=int(self._p('depth_morph_kernel')),
                color_sample_erode_px=int(self._p('color_sample_erode_px')),
            ),
        )
        self.annotator_config = AnnotatorConfig(
            font_scale=float(self._p('annotate_font_scale')),
            text_chinese=bool(self._p('annotate_text_chinese')),
        )

    # ================================================================ 回调
    def _on_camera_info(self, msg: CameraInfo) -> None:
        try:
            intr = CameraIntrinsics.from_camera_info(msg)
        except ValueError as exc:
            self.get_logger().error(f'camera_info 非法: {exc}', throttle_duration_sec=5.0)
            return
        if self._intrinsics is None:
            self.get_logger().info(
                f'收到内参 {intr.width}x{intr.height} '
                f'fx={intr.fx:.2f} fy={intr.fy:.2f} '
                f'cx={intr.cx:.2f} cy={intr.cy:.2f}')
        self._intrinsics = intr

    def _on_images(self, color: Image, depth: Image) -> None:
        self._pending = (color, depth)

    def _on_timer(self) -> None:
        if not rclpy.ok():
            return
        try:
            self._process_latest()
        except Exception as exc:  # noqa: BLE001 - 单帧失败不应杀死节点
            self.get_logger().error(f'处理帧失败: {exc}', throttle_duration_sec=5.0)
            self.get_logger().debug(traceback.format_exc())

    def _process_latest(self) -> None:
        pending = self._pending
        self._pending = None
        if pending is None:
            return
        color_msg, depth_msg = pending

        stamp_key = (int(color_msg.header.stamp.sec), int(color_msg.header.stamp.nanosec))
        if stamp_key == self._last_stamp:
            return
        self._last_stamp = stamp_key

        if self._intrinsics is None:
            self.get_logger().warn('等待 camera_info ...', throttle_duration_sec=5.0)
            return

        t_start = time.perf_counter()
        try:
            rgb = self.bridge.imgmsg_to_cv2(color_msg, desired_encoding='rgb8')
            depth_m = depth_image_to_meters(depth_msg, self.depth_scale)
        except Exception as exc:  # noqa: BLE001 - 单帧失败不应杀死节点
            self.get_logger().error(f'图像转换失败: {exc}', throttle_duration_sec=5.0)
            return

        if depth_m.shape[:2] != rgb.shape[:2]:
            self.get_logger().error(
                f'深度图 {depth_m.shape[:2]} 与彩色图 {rgb.shape[:2]} 尺寸不一致；'
                '请启用 align_depth.enable:=true 并使用 aligned_depth_to_color',
                throttle_duration_sec=10.0)
            return

        intr = self._intrinsics
        if (intr.width, intr.height) != (rgb.shape[1], rgb.shape[0]):
            intr = intr.scaled(rgb.shape[1], rgb.shape[0])
            self.get_logger().warn(
                f'camera_info 分辨率 {self._intrinsics.width}x{self._intrinsics.height} '
                f'与图像 {rgb.shape[1]}x{rgb.shape[0]} 不一致，已按比例缩放内参',
                throttle_duration_sec=10.0)

        try:
            detections = self.core.detect(rgb, depth_m, intr)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'检测失败: {exc}', throttle_duration_sec=5.0)
            self.get_logger().debug(traceback.format_exc())
            return

        # 子类可覆盖：发布前过滤（默认原样返回）
        detections = self._filter_detections(detections)

        status = getattr(self.core, 'last_status', 'ok')
        if status == 'no_support_plane':
            self.get_logger().warn(
                '深度模式：视野里没有可用的支撑平面（地面/L1/L2），本帧跳过；'
                '请确认相机能看到地面，或调大 support_plane_max_tilt_deg',
                throttle_duration_sec=10.0)
        elif status not in ('ok',):
            self.get_logger().warn(f'深度模式状态: {status}', throttle_duration_sec=10.0)

        detections = detections[:max(1, self.detector_config.max_objects)]
        proc_ms = (time.perf_counter() - t_start) * 1000.0
        self._proc_ms_ema = 0.8 * self._proc_ms_ema + 0.2 * proc_ms if self._proc_ms_ema else proc_ms

        now = time.perf_counter()
        if self._last_frame_time is not None and now > self._last_frame_time:
            fps = 1.0 / (now - self._last_frame_time)
            self._fps_ema = 0.8 * self._fps_ema + 0.2 * fps if self._fps_ema else fps
        self._last_frame_time = now

        self._publish(color_msg, rgb, detections)

    # ================================================================ 发布
    def _filter_detections(self, detections: List[Detection]) -> List[Detection]:
        """发布前过滤检测结果；子类可覆盖（默认原样返回）。"""
        return detections

    def _publish(self, color_msg: Image, rgb, detections: List[Detection]) -> None:
        if not rclpy.ok():
            return
        try:
            self._publish_impl(color_msg, rgb, detections)
        except Exception as exc:  # noqa: BLE001 - 关闭过程中 publish 可能报 context invalid
            self.get_logger().debug(f'发布失败（可能正在关闭）: {exc}')

    def _publish_impl(self, color_msg: Image, rgb, detections: List[Detection]) -> None:
        stamp = color_msg.header.stamp
        frame_id = color_msg.header.frame_id

        if self.pub_detections is not None and self.publish_detections:
            payload = self._build_payload(detections, frame_id, stamp,
                                          rgb.shape[1], rgb.shape[0])
            msg = String()
            msg.data = json.dumps(payload, ensure_ascii=False)
            self.pub_detections.publish(msg)

        if self.pub_matrix is not None and self.publish_object_matrix:
            self.pub_matrix.publish(build_object_matrix(
                detections,
                up=self.core.last_up,
                reference_deg=self.angle_reference_deg,
                degrees=self.angle_in_degrees,
            ))

        if self.pub_annotated is not None and self.publish_annotated_image:
            header_text = (
                f'{len(detections)} obj | '
                f'cube {sum(d.shape == ShapeClass.CUBE for d in detections)} '
                f'sphere {sum(d.shape == ShapeClass.SPHERE for d in detections)} | '
                f'red {sum(d.color == ColorClass.RED for d in detections)} '
                f'blue {sum(d.color == ColorClass.BLUE for d in detections)} '
                f'mixed {sum(d.color == ColorClass.MIXED for d in detections)} | '
                f'{self._fps_ema:.1f} Hz / {self._proc_ms_ema:.0f} ms')
            annotated = self.annotator.draw(rgb, detections, header=header_text)
            img_msg = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
            img_msg.header = color_msg.header
            self.pub_annotated.publish(img_msg)

        if self.pub_markers is not None and self.publish_markers:
            self.pub_markers.publish(build_markers(detections, frame_id, stamp))

        if self.pub_mask is not None and self.publish_debug_mask:
            label = self.core.segmenter.segment(rgb).label
            debug = (label * 100).astype('uint8')
            img_msg = self.bridge.cv2_to_imgmsg(debug, encoding='mono8')
            img_msg.header = color_msg.header
            self.pub_mask.publish(img_msg)

        if self.log_detections:
            self._log(detections)

    def _build_payload(self, detections: List[Detection], frame_id: str,
                       stamp, width: int, height: int) -> dict:
        counts = {
            'total': len(detections),
            'cube': sum(d.shape == ShapeClass.CUBE for d in detections),
            'sphere': sum(d.shape == ShapeClass.SPHERE for d in detections),
            'unknown_shape': sum(d.shape == ShapeClass.UNKNOWN for d in detections),
            'red': sum(d.color == ColorClass.RED for d in detections),
            'blue': sum(d.color == ColorClass.BLUE for d in detections),
            'mixed': sum(d.color == ColorClass.MIXED for d in detections),
        }
        return {
            'stamp': {'sec': int(stamp.sec), 'nanosec': int(stamp.nanosec)},
            'frame_id': frame_id,
            'image': {'width': int(width), 'height': int(height)},
            'intrinsics': self._intrinsics.to_dict() if self._intrinsics else {},
            'counts': counts,
            'status': getattr(self.core, 'last_status', 'ok'),
            'stats': getattr(self.core, 'last_stats', {}),
            'objects': [d.to_dict() for d in detections],
        }

    def _log(self, detections: List[Detection]) -> None:
        if not detections:
            self.get_logger().info('未检测到红/蓝物体', throttle_duration_sec=2.0)
            return
        parts = []
        for det in detections:
            parts.append(f'#{det.index} {det.shape.value}/{det.color.value} '
                         f'{det.distance_m:.2f}m {det.confidence * 100:.0f}%')
        self.get_logger().info(
            f'检测到 {len(detections)} 个目标: ' + '; '.join(parts),
            throttle_duration_sec=1.0)


def main(args=None, node_cls=None) -> int:
    node_cls = node_cls or RgbdShapeDetector
    rclpy.init(args=args)
    try:
        node = node_cls()
    except ConfigError as exc:
        # 具体原因已经在 _declare_parameters 里 FATAL 打印过，
        # 这里只做干净退出（不抛 traceback），返回码 2 表示配置错误
        message = str(exc).splitlines()[0] if str(exc) else '配置错误'
        name = getattr(node_cls, 'NODE_NAME', 'rgbd_cube_and_tower')
        print(f'[{name}] 配置错误，节点退出：{message}', file=sys.stderr)
        rclpy.try_shutdown()
        return 2

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
