"""Regression case for displaying RGB and depth from different frames."""

import numpy as np
import rclpy
from cv_bridge import CvBridge

from rgbd_shape_detector.dashboard_node import DashboardNode


def test_dashboard_keeps_depth_matched_to_displayed_rgb():
    bridge = CvBridge()
    rgb = bridge.cv2_to_imgmsg(np.zeros((2, 2, 3), dtype=np.uint8), 'bgr8')
    matched_depth = bridge.cv2_to_imgmsg(np.full((2, 2), 1000, dtype=np.uint16), '16UC1')
    later_depth = bridge.cv2_to_imgmsg(np.full((2, 2), 2000, dtype=np.uint16), '16UC1')
    rgb.header.stamp.sec = matched_depth.header.stamp.sec = 10
    later_depth.header.stamp.sec = 12

    own_context = not rclpy.ok()
    if own_context:
        rclpy.init()
    node = DashboardNode()
    try:
        node._on_depth(matched_depth)
        node._on_image(rgb)
        np.testing.assert_array_equal(node.snapshot().depth, 1000)
        node._on_depth(later_depth)
        snapshot = node.snapshot()
        if snapshot.image is not None and snapshot.depth is not None:
            np.testing.assert_array_equal(snapshot.depth, 1000)
    finally:
        node.destroy_node()
        if own_context:
            rclpy.shutdown()
