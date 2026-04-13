#!/usr/bin/env python3
"""
Fingertip Pressure Heatmap Visualizer
──────────────────────────────────────
Subscribes to /dynamic_joint_states and renders a real-time heatmap of
fingertip pressure sensors (0–255) for both hands.

Usage:
    python3 tip_heatmap.py            # default ROS domain
    ROS_DOMAIN_ID=42 python3 tip_heatmap.py
"""

import os
import sys
import threading

import numpy as np
import rclpy
from rclpy.node import Node
from control_msgs.msg import DynamicJointState

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QHBoxLayout, QVBoxLayout,
    QLabel, QFrame, QGridLayout, QSizePolicy, QGraphicsDropShadowEffect,
)
from PyQt5.QtCore import Qt, QTimer, pyqtSignal, QObject
from PyQt5.QtGui import QColor, QFont, QPainter, QLinearGradient, QPen, QBrush

SENSOR_MAP = {
    'finger_l_sensor1': ('left', 'thumb'),
    'finger_l_sensor2': ('left', 'index'),
    'finger_l_sensor3': ('left', 'middle'),
    'finger_l_sensor4': ('left', 'ring'),
    'finger_l_sensor5': ('left', 'pinky'),
    'finger_r_sensor1': ('right', 'thumb'),
    'finger_r_sensor2': ('right', 'index'),
    'finger_r_sensor3': ('right', 'middle'),
    'finger_r_sensor4': ('right', 'ring'),
    'finger_r_sensor5': ('right', 'pinky'),
}

PRESSURE_INTERFACES = [f'Present Pressure {i}' for i in range(1, 10)]

FINGERS = ['thumb', 'index', 'middle', 'ring', 'pinky']
FINGER_LABELS = ['Thumb', 'Index', 'Middle', 'Ring', 'Pinky']

DARK_BG = '#0d1117'
PANEL_BG = '#161b22'
CARD_BG = '#1c2333'
BORDER = '#30363d'
TEXT_PRIMARY = '#e6edf3'
TEXT_SECONDARY = '#8b949e'
ACCENT_LEFT = '#58a6ff'
ACCENT_RIGHT = '#f78166'

HEATMAP_STOPS = [
    (0.00, (13, 17, 23)),
    (0.05, (20, 30, 60)),
    (0.20, (30, 60, 150)),
    (0.40, (20, 160, 180)),
    (0.55, (40, 200, 80)),
    (0.70, (200, 220, 50)),
    (0.85, (240, 160, 30)),
    (0.95, (230, 60, 30)),
    (1.00, (255, 40, 40)),
]


def value_to_color(val: float) -> QColor:
    """Map a 0–255 pressure value to a heatmap colour."""
    t = np.clip(val / 255.0, 0.0, 1.0)
    for i in range(len(HEATMAP_STOPS) - 1):
        t0, c0 = HEATMAP_STOPS[i]
        t1, c1 = HEATMAP_STOPS[i + 1]
        if t0 <= t <= t1:
            f = (t - t0) / (t1 - t0) if t1 != t0 else 0.0
            r = int(c0[0] + f * (c1[0] - c0[0]))
            g = int(c0[1] + f * (c1[1] - c0[1]))
            b = int(c0[2] + f * (c1[2] - c0[2]))
            return QColor(r, g, b)
    return QColor(*HEATMAP_STOPS[-1][1])


class PressureCell(QWidget):
    """Single pressure sensor cell with value overlay."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self._value = 0.0
        self.setMinimumSize(38, 19)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def set_value(self, v: float):
        self._value = v
        self.update()

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        rect = self.rect().adjusted(1, 1, -1, -1)
        color = value_to_color(self._value)
        p.setPen(QPen(QColor(BORDER), 1))
        p.setBrush(QBrush(color))
        p.drawRoundedRect(rect, 4, 4)
        brightness = 0.299 * color.red() + 0.587 * color.green() + 0.114 * color.blue()
        text_color = QColor('#000000') if brightness > 140 else QColor('#ffffff')
        p.setPen(text_color)
        font = QFont('Consolas', 8, QFont.Bold)
        p.setFont(font)
        p.drawText(rect, Qt.AlignCenter, str(int(self._value)))
        p.end()


class FingerPad(QWidget):
    """3x3 grid representing one fingertip sensor pad + stats."""

    def __init__(self, finger_label: str, accent_color: str, parent=None):
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(4)

        lbl = QLabel(finger_label)
        lbl.setAlignment(Qt.AlignCenter)
        lbl.setFont(QFont('Segoe UI', 9, QFont.Bold))
        lbl.setStyleSheet(f'color: {accent_color}; background: transparent;')
        layout.addWidget(lbl)

        grid = QGridLayout()
        grid.setSpacing(2)
        self.cells = []
        for idx in range(9):
            row, col = divmod(idx, 3)
            cell = PressureCell()
            cell.setToolTip(f'Pressure {idx + 1}  [{row+1},{col+1}]')
            self.cells.append(cell)
            grid.addWidget(cell, row, col)
        layout.addLayout(grid)

        stats = QHBoxLayout()
        stats.setSpacing(6)
        self.avg_label = QLabel('μ 0')
        self.avg_label.setAlignment(Qt.AlignCenter)
        self.avg_label.setFont(QFont('Consolas', 8, QFont.Bold))
        self.avg_label.setStyleSheet(f'color: {TEXT_PRIMARY}; background: transparent;')
        self.avg_label.setToolTip('Average pressure')
        stats.addWidget(self.avg_label)

        self.peak_label = QLabel('↑ 0')
        self.peak_label.setAlignment(Qt.AlignCenter)
        self.peak_label.setFont(QFont('Consolas', 8))
        self.peak_label.setStyleSheet(f'color: {TEXT_SECONDARY}; background: transparent;')
        self.peak_label.setToolTip('Peak pressure')
        stats.addWidget(self.peak_label)
        layout.addLayout(stats)

    def update_values(self, values: list):
        for cell, v in zip(self.cells, values):
            cell.set_value(v)
        avg = np.mean(values) if values else 0
        peak = max(values) if values else 0
        self.avg_label.setText(f'μ {avg:.0f}')
        self.peak_label.setText(f'↑ {peak:.0f}')


class ColorBar(QWidget):
    """Vertical gradient colour bar legend."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedWidth(50)
        self.setMinimumHeight(200)

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        bar_x, bar_w = 8, 18
        bar_top, bar_bot = 20, self.height() - 20
        bar_h = bar_bot - bar_top

        grad = QLinearGradient(0, bar_bot, 0, bar_top)
        for stop, rgb in HEATMAP_STOPS:
            grad.setColorAt(stop, QColor(*rgb))
        p.setPen(Qt.NoPen)
        p.setBrush(QBrush(grad))
        p.drawRoundedRect(bar_x, bar_top, bar_w, bar_h, 3, 3)

        p.setPen(QColor(TEXT_SECONDARY))
        font = QFont('Consolas', 7)
        p.setFont(font)
        for val in [0, 64, 128, 192, 255]:
            y = int(bar_bot - (val / 255.0) * bar_h)
            p.drawText(bar_x + bar_w + 4, y + 4, str(val))
            p.drawLine(bar_x - 2, y, bar_x, y)
        p.end()


class HandPanel(QFrame):
    """Panel for one hand (5 fingers)."""

    def __init__(self, side: str, parent=None):
        super().__init__(parent)
        self.side = side
        accent = ACCENT_LEFT if side == 'left' else ACCENT_RIGHT
        side_label = 'LEFT HAND' if side == 'left' else 'RIGHT HAND'

        self.setStyleSheet(f"""
            HandPanel {{
                background: {CARD_BG};
                border: 1px solid {BORDER};
                border-radius: 10px;
            }}
        """)

        shadow = QGraphicsDropShadowEffect()
        shadow.setBlurRadius(20)
        shadow.setOffset(0, 4)
        shadow.setColor(QColor(0, 0, 0, 80))
        self.setGraphicsEffect(shadow)

        outer = QVBoxLayout(self)
        outer.setContentsMargins(14, 10, 14, 10)
        outer.setSpacing(6)

        header = QLabel(f'  {side_label}')
        header.setFont(QFont('Segoe UI', 13, QFont.Bold))
        header.setStyleSheet(f'color: {accent}; background: transparent;')
        header.setAlignment(Qt.AlignCenter)
        outer.addWidget(header)

        sep = QFrame()
        sep.setFrameShape(QFrame.HLine)
        sep.setStyleSheet(f'color: {BORDER};')
        outer.addWidget(sep)

        row = QHBoxLayout()
        row.setSpacing(8)
        self.pads = {}
        finger_order = FINGERS if side == 'right' else list(reversed(FINGERS))
        label_order = FINGER_LABELS if side == 'right' else list(reversed(FINGER_LABELS))
        for finger, label in zip(finger_order, label_order):
            pad = FingerPad(label, accent)
            self.pads[finger] = pad
            row.addWidget(pad)
        outer.addLayout(row)

        self.status_label = QLabel('Σ  0   μ  0')
        self.status_label.setFont(QFont('Consolas', 9))
        self.status_label.setStyleSheet(f'color: {TEXT_SECONDARY}; background: transparent;')
        self.status_label.setAlignment(Qt.AlignCenter)
        outer.addWidget(self.status_label)

    def update_data(self, data: dict):
        all_vals = []
        for finger in FINGERS:
            vals = data.get(finger, [0.0] * 9)
            self.pads[finger].update_values(vals)
            all_vals.extend(vals)
        total = sum(all_vals)
        avg = np.mean(all_vals) if all_vals else 0
        self.status_label.setText(f'Σ {total:.0f}   μ {avg:.1f}   ↑ {max(all_vals):.0f}')


class SensorBridge(QObject):
    """Thread-safe bridge: ROS callback → Qt signal."""
    data_ready = pyqtSignal(dict)


class TipSensorNode(Node):
    def __init__(self, bridge: SensorBridge):
        super().__init__('tip_heatmap_node')
        self.bridge = bridge
        self.sensor_data = {
            'left':  {f: [0.0] * 9 for f in FINGERS},
            'right': {f: [0.0] * 9 for f in FINGERS},
        }
        self.create_subscription(
            DynamicJointState, '/dynamic_joint_states',
            self._cb, 10,
        )
        self.get_logger().info('TipHeatmap subscribed to /dynamic_joint_states')

    def _cb(self, msg: DynamicJointState):
        for jname, iv in zip(msg.joint_names, msg.interface_values):
            if jname not in SENSOR_MAP:
                continue
            side, finger = SENSOR_MAP[jname]
            iface_to_val = dict(zip(iv.interface_names, iv.values))
            self.sensor_data[side][finger] = [
                iface_to_val.get(p, 0.0) for p in PRESSURE_INTERFACES
            ]
        import copy
        self.bridge.data_ready.emit(copy.deepcopy(self.sensor_data))


class HeatmapWindow(QMainWindow):
    def __init__(self, bridge: SensorBridge):
        super().__init__()
        self.setWindowTitle('SH-5  Fingertip Pressure Heatmap')
        self.setMinimumSize(1100, 520)
        self.resize(1260, 580)
        self.setStyleSheet(f'background: {DARK_BG};')

        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(20, 14, 20, 14)
        root.setSpacing(10)

        title_bar = QHBoxLayout()
        title = QLabel('FINGERTIP PRESSURE MONITOR')
        title.setFont(QFont('Segoe UI', 18, QFont.Bold))
        title.setStyleSheet(f'color: {TEXT_PRIMARY};')
        title_bar.addWidget(title)
        title_bar.addStretch()

        self.hz_label = QLabel('0 Hz')
        self.hz_label.setFont(QFont('Consolas', 11))
        self.hz_label.setStyleSheet(f'color: {TEXT_SECONDARY};')
        title_bar.addWidget(self.hz_label)

        self.conn_dot = QLabel('●')
        self.conn_dot.setFont(QFont('Consolas', 14))
        self.conn_dot.setStyleSheet('color: #f85149;')
        title_bar.addWidget(self.conn_dot)
        root.addLayout(title_bar)

        body = QHBoxLayout()
        body.setSpacing(14)

        self.left_panel = HandPanel('left')
        self.right_panel = HandPanel('right')
        self.color_bar = ColorBar()

        body.addWidget(self.left_panel, stretch=5)
        body.addWidget(self.color_bar, stretch=0)
        body.addWidget(self.right_panel, stretch=5)
        root.addLayout(body)

        footer = QLabel('Sensor range 0–255  ·  3×3 taxel grid per finger  ·  /dynamic_joint_states')
        footer.setFont(QFont('Consolas', 8))
        footer.setStyleSheet(f'color: {TEXT_SECONDARY};')
        footer.setAlignment(Qt.AlignCenter)
        root.addWidget(footer)

        bridge.data_ready.connect(self._on_data)

        self._msg_count = 0
        self._hz_timer = QTimer()
        self._hz_timer.timeout.connect(self._update_hz)
        self._hz_timer.start(1000)
        self._last_count = 0

    def _on_data(self, sensor_data: dict):
        self._msg_count += 1
        self.left_panel.update_data(sensor_data.get('left', {}))
        self.right_panel.update_data(sensor_data.get('right', {}))

    def _update_hz(self):
        hz = self._msg_count - self._last_count
        self._last_count = self._msg_count
        self.hz_label.setText(f'{hz} Hz')
        if hz > 0:
            self.conn_dot.setStyleSheet('color: #3fb950;')
        else:
            self.conn_dot.setStyleSheet('color: #f85149;')


def ros_spin(node: Node):
    try:
        rclpy.spin(node)
    except Exception:
        pass


def main():
    rclpy.init(args=sys.argv)

    app = QApplication(sys.argv)
    app.setStyle('Fusion')

    bridge = SensorBridge()
    node = TipSensorNode(bridge)

    spin_thread = threading.Thread(target=ros_spin, args=(node,), daemon=True)
    spin_thread.start()

    window = HeatmapWindow(bridge)
    window.show()

    ret = app.exec_()

    node.destroy_node()
    rclpy.shutdown()
    sys.exit(ret)


if __name__ == '__main__':
    main()
