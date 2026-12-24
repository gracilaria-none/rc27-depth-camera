from types import SimpleNamespace

import numpy as np
from cv_bridge import CvBridge
from PyQt5.QtWidgets import QApplication
from std_msgs.msg import Header

from rgbd_cube_and_tower_arm import dashboard_node
from rgbd_cube_and_tower_arm.camera import Camera
from rgbd_cube_and_tower_arm.config import load
from rgbd_cube_and_tower_arm.dashboard_model import depth_to_bgr
from rgbd_cube_and_tower_arm.dashboard_node import DashboardApp, Monitor
from rgbd_cube_and_tower_arm.dashboard_ui import DashboardWindow
from rgbd_cube_and_tower_arm.detector import Detector
from rgbd_cube_and_tower_arm.outputs import detections_message, object_matrix
from rgbd_cube_and_tower_arm.projection import ground_rows
from rgbd_cube_and_tower_arm.synthetic import base_pose, render, scene


def test_depth_display_units_and_invalid_pixels():
    meters = np.array([[0.05, 1.5, 3., np.nan, 0., np.inf]], dtype=np.float32)
    millimeters = np.array([[50, 1500, 3000, 0, 0, 0]], dtype=np.uint16)
    colors = depth_to_bgr(meters)
    np.testing.assert_array_equal(colors, depth_to_bgr(millimeters))
    assert not colors[0, 3:].any()
    assert colors[0, 0, 2] > colors[0, 0, 0]
    assert colors[0, 2, 0] > colors[0, 2, 2]


def test_dashboard_render_pause_and_expiry(monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    app = QApplication.instance() or QApplication([])
    clock = SimpleNamespace(now=10.)
    monkeypatch.setattr(dashboard_node, 'monotonic', lambda: clock.now)
    node = SimpleNamespace(monitor=Monitor(0.012), cfg=load())
    window = DashboardWindow()
    dashboard = DashboardApp(node, window)
    dashboard.timer.stop()
    window.show()
    app.processEvents()
    rgb, depth = render(scene('blue-tower'))
    camera, core = Camera(), Detector()
    objects = core.detect(rgb, depth, camera)
    bridge = CvBridge()
    header = Header()
    header.stamp.sec = 1
    color_msg = bridge.cv2_to_imgmsg(rgb, 'rgb8', header=header)
    depth_msg = bridge.cv2_to_imgmsg(depth, '32FC1', header=header)
    receive = node.monitor.receive
    receive('color', color_msg)
    receive('depth', depth_msg)
    receive('detections', detections_message(header, camera, objects, core.last_status, core.last_stats))
    rows, _ = ground_rows(objects, core.last_supports, base_pose(0), core.cfg)
    receive('matrix', object_matrix(rows))
    later = bridge.cv2_to_imgmsg(np.zeros_like(rgb), 'rgb8')
    later.header.stamp.sec = 2
    receive('color', later)
    dashboard.refresh()
    assert not window.image_label.pixmap().isNull()
    assert not window.depth_label.pixmap().isNull()
    assert 'ARM' in window.windowTitle()
    assert '支撑面正常' in window.summary_label.text()
    assert f"地面拟合 {core.last_stats['support_ms']:.2f} ms" in window.detail_label.text()
    assert window.table.item(0, 1).text() == '蓝塔'
    assert '检测' in window.detail_label.text() and 'ms' in window.detail_label.text()
    assert '蓝塔' in window.matrix_view.toPlainText()
    assert 'J1 水平距离' in window.matrix_view.toPlainText()
    assert '方位角' in window.matrix_view.toPlainText()
    assert '相机斜距' in window.table.horizontalHeaderItem(3).text()
    assert '彩色 2 Hz' in window.status_label.text()
    assert not np.array_equal(window._last_bgr, rgb[:, :, ::-1])
    window.overlay_box.setChecked(False)
    dashboard.refresh()
    np.testing.assert_array_equal(window._last_bgr, rgb[:, :, ::-1])
    window.pause_box.setChecked(True)
    for _ in range(8):
        receive('color', later)
    dashboard.refresh()
    assert len(node.monitor.messages['color']) == 5
    np.testing.assert_array_equal(window._last_bgr, rgb[:, :, ::-1])
    window.pause_box.setChecked(False)
    window.overlay_box.setChecked(True)
    dashboard.refresh()
    assert '标注未匹配' in window.status_label.text()
    assert not window._last_bgr.any()
    for value, expected in [(2., '未找到支撑面'), (0., '深度不足')]:
        objects = core.detect(rgb, np.full_like(depth, value), camera)
        receive('detections', detections_message(header, camera, objects, core.last_status, core.last_stats))
        receive('matrix', object_matrix([]))
        dashboard.refresh()
        assert expected in window.summary_label.text()
        assert window.table.rowCount() == 0
        assert '暂无目标' in window.matrix_view.toPlainText()
    clock.now += 2.
    dashboard.refresh()
    assert window.table.rowCount() == 0
    assert window.image_label.pixmap() is None
    assert '暂无检测数据' in window.summary_label.text()
    assert '暂无目标' in window.matrix_view.toPlainText()
    window.close()
