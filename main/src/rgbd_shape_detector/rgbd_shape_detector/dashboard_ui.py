"""只读监控窗口（PyQt5）。

只负责“显示”：
* 左：检测节点发布的标注图；
* 右：目标表格（来自 ``~/detections`` 的 JSON）、N×3 物体矩阵、状态栏。

ROS 相关逻辑在 :mod:`dashboard_node`，本模块可在 offscreen 模式下单独测试。
"""

from __future__ import annotations

from typing import Any, Dict, List, Optional, Sequence

import numpy as np
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QColor, QFont, QImage, QPixmap
from PyQt5.QtWidgets import (QAbstractItemView, QCheckBox, QHBoxLayout, QLabel,
                             QMainWindow, QPlainTextEdit, QSizePolicy,
                             QTableWidget, QTableWidgetItem, QVBoxLayout,
                             QWidget)

from .dashboard_model import (TYPE_LEGEND, depth_to_bgr, detail_text,
                              matrix_text, stamp_text, summarize,
                              table_rows)

_DARK_QSS = """
QMainWindow, QWidget { background: #1e1f22; color: #dcdcdc; }
QLabel { color: #dcdcdc; }
QTableWidget {
    background: #25262a; alternate-background-color: #2b2c31;
    gridline-color: #3a3b40; border: 1px solid #3a3b40;
    selection-background-color: #3a3b40;
}
QHeaderView::section {
    background: #303136; color: #cfcfcf; border: 0; padding: 4px;
}
QPlainTextEdit {
    background: #16171a; color: #c8f0c8; border: 1px solid #3a3b40;
}
QCheckBox { color: #dcdcdc; }
QStatusBar { color: #9aa0a6; }
"""

_COLOR_FG = {
    '红': '#ff6b6b',
    '蓝': '#6ba7ff',
    '混色': '#d38cff',
}


class DashboardWindow(QMainWindow):
    """监控窗口：图像 + 目标表 + 矩阵 + 状态。"""

    def __init__(self, angle_unit: str = 'rad',
                 depth_min_m: float = 0.05, depth_max_m: float = 3.0,
                 parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.angle_unit = angle_unit
        self.depth_min_m = float(depth_min_m)
        self.depth_max_m = float(depth_max_m)
        self._last_bgr: Optional[np.ndarray] = None
        self._last_depth_bgr: Optional[np.ndarray] = None
        self._paused = False

        self.setWindowTitle('RGB-D 方块识别监控')
        self.resize(1280, 760)
        self._build()
        self.setStyleSheet(_DARK_QSS)

    # ------------------------------------------------------------------ 构建
    def _build(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root = QHBoxLayout(central)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(8)

        # ---- 左：标注图 + 深度图（上下两栏）----
        left = QVBoxLayout()
        left.setSpacing(3)
        color_caption = QLabel('标注图（彩色）')
        color_caption.setStyleSheet('color:#9aa0a6; font-size:11px;')
        left.addWidget(color_caption)
        self.image_label = QLabel(
            '等待标注图 …\n（启动检测节点后显示 annotated_image）')
        self.image_label.setAlignment(Qt.AlignCenter)
        self.image_label.setMinimumSize(560, 200)
        self.image_label.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.image_label.setStyleSheet(
            'background:#111; color:#7a7f87; border:1px solid #3a3b40;')
        left.addWidget(self.image_label, 1)

        depth_caption = QLabel('深度图（伪彩色：近=暖色，远=冷色）')
        depth_caption.setStyleSheet('color:#9aa0a6; font-size:11px;')
        left.addWidget(depth_caption)
        self.depth_label = QLabel('等待深度图 …\n（订阅 depth_topic）')
        self.depth_label.setAlignment(Qt.AlignCenter)
        self.depth_label.setMinimumSize(560, 200)
        self.depth_label.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.depth_label.setStyleSheet(
            'background:#111; color:#7a7f87; border:1px solid #3a3b40;')
        left.addWidget(self.depth_label, 1)

        controls = QHBoxLayout()
        self.pause_box = QCheckBox('暂停画面（数据继续接收）')
        self.pause_box.stateChanged.connect(self._on_pause)
        controls.addWidget(self.pause_box)
        controls.addStretch(1)
        self.stamp_label = QLabel('帧 -')
        self.stamp_label.setStyleSheet('color:#9aa0a6;')
        controls.addWidget(self.stamp_label)
        left.addLayout(controls)
        root.addLayout(left, 1)

        # ---- 右：摘要 + 表格 + 矩阵 ----
        side = QWidget()
        side.setFixedWidth(520)
        right = QVBoxLayout(side)
        right.setContentsMargins(0, 0, 0, 0)

        self.summary_label = QLabel('暂无检测数据')
        self.summary_label.setWordWrap(True)
        self.summary_label.setStyleSheet(
            'font-size:15px; font-weight:600; color:#e8e8e8;')
        right.addWidget(self.summary_label)
        self.detail_label = QLabel('')
        self.detail_label.setWordWrap(True)
        self.detail_label.setStyleSheet('color:#9aa0a6; font-size:11px;')
        right.addWidget(self.detail_label)

        self.table = QTableWidget(0, 6)
        self.table.setHorizontalHeaderLabels(
            ['编号', '形状', '颜色', '距离(m)', '边长(m)', '置信度'])
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setSelectionMode(QAbstractItemView.NoSelection)
        self.table.setAlternatingRowColors(True)
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.setColumnWidth(0, 48)
        self.table.setColumnWidth(1, 70)
        self.table.setColumnWidth(2, 70)
        self.table.setColumnWidth(3, 92)
        self.table.setColumnWidth(4, 92)
        right.addWidget(self.table, 1)

        matrix_title = QLabel('物体矩阵 object_matrix（N×3，近→远）')
        matrix_title.setStyleSheet('color:#cfcfcf; font-weight:600;')
        right.addWidget(matrix_title)
        self.matrix_view = QPlainTextEdit()
        self.matrix_view.setReadOnly(True)
        font = QFont('DejaVu Sans Mono')
        font.setStyleHint(QFont.Monospace)
        font.setPointSize(9)
        self.matrix_view.setFont(font)
        self.matrix_view.setFixedHeight(170)
        self.matrix_view.setPlainText('物体矩阵 0 × 3\n（暂无目标）')
        right.addWidget(self.matrix_view)

        self.legend = QLabel(TYPE_LEGEND)
        self.legend.setWordWrap(True)
        self.legend.setStyleSheet('color:#8b919a; font-size:11px;')
        right.addWidget(self.legend)

        root.addWidget(side)

        self.status_label = QLabel('等待数据 …')
        self.statusBar().addWidget(self.status_label, 1)

    # ------------------------------------------------------------------ 交互
    def _on_pause(self, state: int) -> None:
        self._paused = bool(state)
        if self._paused:
            self.statusBar().showMessage('已暂停显示（后台仍在接收数据）')
        else:
            self.statusBar().clearMessage()
            self._render_image()
            self._render_depth()

    @property
    def paused(self) -> bool:
        return self._paused

    def resizeEvent(self, event) -> None:  # noqa: N802 - Qt 命名
        super().resizeEvent(event)
        self._render_image()
        self._render_depth()

    # ------------------------------------------------------------------ 更新
    def update_image(self, bgr: np.ndarray) -> None:
        """接收一帧 BGR 图像（来自 cv_bridge）。"""
        if bgr is None or bgr.size == 0:
            return
        self._last_bgr = np.ascontiguousarray(bgr)
        if not self._paused:
            self._render_image()

    def _render_image(self) -> None:
        if self._last_bgr is None:
            return
        bgr = self._last_bgr
        height, width = bgr.shape[:2]
        image = QImage(bgr.data, width, height, int(bgr.strides[0]),
                       QImage.Format_BGR888).copy()
        pixmap = QPixmap.fromImage(image)
        target = self.image_label.size()
        if target.width() > 2 and target.height() > 2:
            pixmap = pixmap.scaled(target, Qt.KeepAspectRatio,
                                   Qt.SmoothTransformation)
        self.image_label.setPixmap(pixmap)

    def update_depth(self, depth: np.ndarray) -> None:
        """接收一帧深度图（16UC1 毫米 / 32FC1 米）。"""
        if depth is None or depth.size == 0:
            return
        self._last_depth_bgr = depth_to_bgr(depth, self.depth_min_m,
                                            self.depth_max_m)
        if not self._paused:
            self._render_depth()

    def _render_depth(self) -> None:
        if self._last_depth_bgr is None:
            return
        bgr = np.ascontiguousarray(self._last_depth_bgr)
        height, width = bgr.shape[:2]
        image = QImage(bgr.data, width, height, int(bgr.strides[0]),
                       QImage.Format_BGR888).copy()
        pixmap = QPixmap.fromImage(image)
        target = self.depth_label.size()
        if target.width() > 2 and target.height() > 2:
            pixmap = pixmap.scaled(target, Qt.KeepAspectRatio,
                                   Qt.SmoothTransformation)
        self.depth_label.setPixmap(pixmap)

    def update_detections(self, payload: Optional[Dict[str, Any]]) -> None:
        """接收 ``~/detections`` 的 JSON。"""
        if self._paused:
            return
        self.summary_label.setText(summarize(payload))
        self.detail_label.setText(detail_text(payload))
        self.stamp_label.setText(f'帧 {stamp_text(payload)}')
        rows: List[List[str]] = table_rows(payload)
        self.table.setRowCount(len(rows))
        for r, row in enumerate(rows):
            for c, value in enumerate(row):
                item = QTableWidgetItem(value)
                item.setTextAlignment(Qt.AlignCenter)
                if c == 2:
                    color = _COLOR_FG.get(value)
                    if color:
                        item.setForeground(QColor(color))
                self.table.setItem(r, c, item)

    def update_matrix(self, rows: int, cols: int,
                      data: Sequence[float]) -> None:
        """接收 ``~/object_matrix`` 的 N×3 矩阵。"""
        if self._paused:
            return
        self.matrix_view.setPlainText(
            matrix_text(rows, cols, data, angle_unit=self.angle_unit))

    def set_status(self, text: str) -> None:
        self.status_label.setText(text)
