"""可视化界面测试：数据整理（纯函数）+ offscreen 窗口冒烟。"""

import json
import os

import numpy as np
import pytest

# 必须在 import PyQt5 之前设置：无显示环境也能建窗口
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

pytest.importorskip('PyQt5')

from PyQt5.QtWidgets import QApplication  # noqa: E402

from rgbd_shape_detector.dashboard_model import (  # noqa: E402
    TYPE_LABELS, depth_to_bgr, detail_text, matrix_from_msg, matrix_text,
    parse_detections, stamp_text, summarize, table_rows, type_label)
from rgbd_shape_detector.dashboard_ui import DashboardWindow  # noqa: E402

PAYLOAD = {
    'stamp': {'sec': 1794572918, 'nanosec': 427000000},
    'frame_id': 'camera_color_optical_frame',
    'counts': {'total': 2, 'cube': 1, 'sphere': 1, 'red': 1, 'blue': 1,
               'mixed': 0, 'unknown_shape': 0},
    'objects': [
        {'id': 0, 'shape': 'cube', 'color': 'red', 'distance_m': 1.95,
         'cube_size_m': 0.352, 'confidence': 0.92},
        {'id': 1, 'shape': 'sphere', 'color': 'blue', 'distance_m': 2.23,
         'confidence': 0.88},
    ],
}


class _Dim:
    def __init__(self, size):
        self.size = size


class _Layout:
    def __init__(self, sizes):
        self.dim = [_Dim(s) for s in sizes]


class _Msg:
    def __init__(self, sizes, data):
        self.layout = _Layout(sizes)
        self.data = data


# ================================================================ 数据整理
def test_parse_detections():
    assert parse_detections(json.dumps(PAYLOAD)) == PAYLOAD
    assert parse_detections('not json') is None
    assert parse_detections('[1,2,3]') is None


def test_summary_and_stamp():
    assert summarize(PAYLOAD) == '总计 2 · 立方 1 · 球 1 · 红 1 · 蓝 1 · 混色 0'
    assert summarize(None) == '暂无检测数据'
    assert stamp_text(PAYLOAD) == '1794572918.427'
    assert stamp_text(None) == '-'


def test_table_rows():
    rows = table_rows(PAYLOAD)
    assert len(rows) == 2
    assert rows[0] == ['0', '立方', '红', '1.95', '0.352', '92%']
    assert rows[1][1] == '球' and rows[1][2] == '蓝'
    assert rows[1][4] == '-'          # 球没有边长


def test_type_labels_complete():
    for code in range(9):
        assert code in TYPE_LABELS
    assert type_label(3) == '混色立方'
    assert type_label(99) == '未知'


def test_matrix_from_msg():
    msg = _Msg([3, 3], [3.0, 1.503, 1.574, 1.0, 1.951, 1.836, 2.0, 2.232, 1.360])
    rows, cols, data = matrix_from_msg(msg)
    assert (rows, cols) == (3, 3)
    assert data[0] == pytest.approx(3.0) and len(data) == 9


def test_matrix_text():
    text = matrix_text(3, 3, [3.0, 1.503, 1.574, 1.0, 1.951, 1.836,
                              2.0, 2.232, 1.360])
    assert '物体矩阵 3 × 3' in text
    assert '混色立方' in text
    assert '1.503' in text


def test_matrix_from_empty_msg_keeps_shape():
    rows, cols, data = matrix_from_msg(_Msg([0, 3], []))
    assert (rows, cols) == (0, 3)
    assert '0 × 3' in matrix_text(rows, cols, data)


def test_matrix_text_empty_and_units():
    assert '0 × 3' in matrix_text(0, 3, [])
    assert '角度(deg)' in matrix_text(1, 3, [1.0, 1.0, 90.0], angle_unit='deg')


def test_depth_to_bgr_uint16():
    depth = np.full((6, 8), 1000, dtype=np.uint16)   # 1.0 m
    bgr = depth_to_bgr(depth, 0.05, 3.0)
    assert bgr.shape == (6, 8, 3)
    assert bgr.sum() > 0
    depth[0, 0] = 0                                 # 0 = 无效
    assert tuple(depth_to_bgr(depth)[0, 0]) == (0, 0, 0)


def test_depth_to_bgr_float_and_nan():
    depth = np.full((4, 4), 1.0, dtype=np.float32)
    assert depth_to_bgr(depth).sum() > 0
    depth[1, 1] = np.nan
    assert tuple(depth_to_bgr(depth)[1, 1]) == (0, 0, 0)


def test_depth_to_bgr_bad_shape():
    assert depth_to_bgr(np.zeros((3,), dtype=np.float32)).shape == (2, 2, 3)


# ================================================================ 窗口冒烟
@pytest.fixture(scope='module')
def qapp():
    app = QApplication.instance() or QApplication([])
    yield app


def test_window_updates(qapp):
    window = DashboardWindow(angle_unit='rad')
    try:
        window.update_detections(PAYLOAD)
        assert window.table.rowCount() == 2
        assert window.table.item(0, 1).text() == '立方'
        assert window.table.item(0, 2).text() == '红'
        assert '总计 2' in window.summary_label.text()
        assert '1794572918.427' in window.stamp_label.text()

        window.update_matrix(2, 3, [3.0, 1.503, 1.574, 1.0, 1.951, 1.836])
        assert '物体矩阵 2 × 3' in window.matrix_view.toPlainText()

        window.update_image(np.zeros((48, 64, 3), dtype=np.uint8))
        assert window.image_label.pixmap() is not None
        window.update_depth(np.full((48, 64), 800, dtype=np.uint16))
        assert window.depth_label.pixmap() is not None
    finally:
        window.close()


def test_window_pause(qapp):
    window = DashboardWindow()
    try:
        window.update_detections(PAYLOAD)
        assert window.table.rowCount() == 2
        window.pause_box.setChecked(True)
        assert window.paused is True
        # 暂停后数据不再刷新
        window.update_detections({'counts': {'total': 9}, 'objects': []})
        assert window.table.rowCount() == 2
        window.pause_box.setChecked(False)
        assert window.paused is False
        window.update_detections({'counts': {'total': 0}, 'objects': []})
        assert window.table.rowCount() == 0
    finally:
        window.close()


def test_window_empty_state(qapp):
    window = DashboardWindow()
    try:
        window.update_detections(None)
        assert window.table.rowCount() == 0
        assert window.summary_label.text() == '暂无检测数据'
        assert '0 × 3' in window.matrix_view.toPlainText()
    finally:
        window.close()


def test_depth_to_bgr_near_is_warm():
    """近处偏红（暖）、远处偏蓝（冷），与界面标注一致（报告 R-002）。"""
    near = depth_to_bgr(np.full((4, 4), 300, dtype=np.uint16))   # 0.3 m
    far = depth_to_bgr(np.full((4, 4), 3000, dtype=np.uint16))   # 3.0 m
    # BGR：index 0 = B，index 2 = R
    assert near[..., 2].mean() > near[..., 0].mean()
    assert far[..., 0].mean() > far[..., 2].mean()


def test_summarize_and_detail_with_status():
    payload = {'status': 'no_support_plane', 'counts': {'total': 0},
               'stats': {'support_ms': 82.0, 'total_ms': 190.0,
                         'discarded': {'too_large': 2, 'size_mismatch': 1}}}
    assert summarize(payload).startswith('[无支撑面]')
    text = detail_text(payload)
    assert '支撑 82 ms' in text and '总 190 ms' in text
    assert '过大 2' in text and '尺寸 1' in text
    assert summarize({'counts': {'total': 0}}) == '总计 0 · 立方 0 · 球 0 · 红 0 · 蓝 0 · 混色 0'
