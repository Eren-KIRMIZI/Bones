"""Native desktop control GUI for Bones (PySide6 + ROS 2 Lyrical).

Classic matte-charcoal utility aesthetic inspired by compact game-bot/ops windows:
- Top-left unit emblem, status bars (Battery / Link / Mission), flight timer
- Left interactive Citadel Valley minimap (click to draw routes, right-click undo, TopMost)
- Right tabbed control panel:
    * Main: ARM/DISARM/TAKEOFF/LAND/RTH/E-STOP + holdable W/A/S/D buttons + keyboard teleop + telemetry
    * Routes & Auto: Route Saver, saved routes table (Route | Map), Auto Mode settings, START AUTO
    * Visual FX: Standalone visual-only Gazebo VFX triggers (no weapons/explosives/attack mechanics)
    * Logs: Timestamped ROS 2 alerts console
"""

from __future__ import annotations

import json
import math
import signal
import sys
import threading
import time
from pathlib import Path

from PySide6.QtCore import QEvent, QPointF, Qt, QTimer, Signal
from PySide6.QtGui import QBrush, QColor, QFont, QKeyEvent, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import (
    QApplication,
    QButtonGroup,
    QCheckBox,
    QDoubleSpinBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMainWindow,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QRadioButton,
    QSlider,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from bones_sim import config


ROUTES_PATH = Path.home() / ".local" / "share" / "bones" / "routes.json"

DEFAULT_ROUTES: dict[str, dict] = {
    "patrol_marks": {
        "map": "citadel_valley",
        "waypoints": [
            {"id": "MARK-01", "x": 9.5, "y": 8.5, "z": 4.2, "mark": True},
            {"id": "MARK-02", "x": -9.0, "y": 11.0, "z": 4.5, "mark": True},
            {"id": "MARK-04", "x": -5.5, "y": -13.0, "z": 4.2, "mark": True},
            {"id": "MARK-03", "x": 7.5, "y": -6.5, "z": 3.8, "mark": True},
        ],
    },
    "river_sweep": {
        "map": "citadel_valley",
        "waypoints": [
            {"id": "WP-01", "x": 7.5, "y": -6.5, "z": 4.0, "mark": True},
            {"id": "PAD-02", "x": 14.5, "y": -9.5, "z": 4.2, "mark": False},
            {"id": "WP-03", "x": 12.0, "y": -17.5, "z": 5.0, "mark": True},
            {"id": "WP-04", "x": -2.0, "y": -17.5, "z": 5.0, "mark": True},
        ],
    },
    "keep_tour": {
        "map": "citadel_valley",
        "waypoints": [
            {"id": "MARK-04", "x": -5.5, "y": -13.0, "z": 4.2, "mark": True},
            {"id": "WP-02", "x": -11.0, "y": 0.0, "z": 5.5, "mark": True},
            {"id": "MARK-02", "x": -9.0, "y": 11.0, "z": 5.2, "mark": True},
        ],
    },
    "obs_check": {
        "map": "citadel_valley",
        "waypoints": [
            {"id": "OBS-01", "x": 15.0, "y": 2.5, "z": 3.4, "mark": True},
        ],
    },
}

DARK_QSS = """
QMainWindow, QWidget {
    background-color: #232528;
    color: #d6d9dd;
    font-family: "DejaVu Sans", "Segoe UI", sans-serif;
    font-size: 11px;
}
QLabel, QCheckBox, QRadioButton {
    background-color: transparent;
}
QGroupBox {
    background-color: #272a2e;
    border: 1px solid #3f444b;
    border-radius: 2px;
    margin-top: 8px;
    padding: 8px 6px 6px 6px;
    font-weight: normal;
    color: #b8bec6;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 8px;
    padding: 0 4px;
    color: #c8cdd4;
}
QTabWidget::pane {
    border: 1px solid #3f444b;
    background-color: #272a2e;
    top: -1px;
}
QTabBar::tab {
    background-color: #212326;
    color: #9aa1aa;
    border: 1px solid #3a3f46;
    border-bottom: none;
    padding: 5px 12px;
    margin-right: 1px;
}
QTabBar::tab:selected {
    background-color: #2c3035;
    color: #e4e7eb;
    border-top: 2px solid #5a82a6;
}
QTabBar::tab:hover {
    color: #dfe3e8;
}
QPushButton {
    background-color: #32363c;
    color: #dce0e5;
    border: 1px solid #4a5058;
    border-radius: 2px;
    padding: 4px 8px;
    min-height: 20px;
}
QPushButton:hover {
    background-color: #3d424a;
    border-color: #606873;
}
QPushButton:pressed, QPushButton:checked {
    background-color: #24272b;
    border-color: #6d96ba;
}
QPushButton#estopBtn {
    background-color: #5b2625;
    border-color: #823a38;
    color: #f3dada;
    font-weight: bold;
}
QPushButton#estopBtn:hover {
    background-color: #702f2d;
}
QPushButton#startAutoBtn {
    background-color: #2f4354;
    border-color: #4f7391;
    color: #e6eff7;
    font-weight: bold;
    min-height: 26px;
}
QPushButton#startAutoBtn:hover {
    background-color: #3a5368;
}
QLineEdit, QDoubleSpinBox, QPlainTextEdit {
    background-color: #17191b;
    color: #dfe2e6;
    border: 1px solid #41464d;
    border-radius: 1px;
    padding: 2px 4px;
}
QDoubleSpinBox::up-button, QDoubleSpinBox::down-button {
    width: 14px;
    background-color: #32363c;
    border: 1px solid #4a5058;
}
QDoubleSpinBox::up-button:hover, QDoubleSpinBox::down-button:hover {
    background-color: #3d424a;
}
QTableWidget {
    background-color: #17191b;
    alternate-background-color: #1d2023;
    color: #d6d9dd;
    border: 1px solid #41464d;
    gridline-color: #292d32;
    selection-background-color: #334a5e;
    selection-color: #ffffff;
}
QHeaderView::section {
    background-color: #2c3035;
    color: #c6cbd2;
    border: 1px solid #3f444b;
    padding: 3px 5px;
}
QCheckBox, QRadioButton {
    color: #c7ccd3;
    spacing: 5px;
}
QCheckBox::indicator, QRadioButton::indicator {
    width: 13px;
    height: 13px;
    border: 1px solid #585f68;
    background-color: #181a1c;
}
QCheckBox::indicator:checked {
    background-color: #4278a8;
    border-color: #6ea3d4;
}
QRadioButton::indicator {
    border-radius: 7px;
}
QRadioButton::indicator:checked {
    background-color: #4278a8;
    border: 2px solid #181a1c;
}
QSlider::groove:horizontal {
    height: 4px;
    background: #17191b;
    border: 1px solid #3c4148;
}
QSlider::handle:horizontal {
    width: 12px;
    margin: -5px 0;
    background: #5a82a6;
    border: 1px solid #88aeca;
    border-radius: 6px;
}
"""


class UnitEmblemWidget(QWidget):
    """Crisp 56x56 portrait-style emblem for BONES BN-01 (no external image needed)."""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setFixedSize(58, 58)
        self.armed = False

    def set_armed(self, armed: bool) -> None:
        self.armed = armed
        self.update()

    def paintEvent(self, event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        # Warm stone-slate frame echoing classic portrait box
        p.fillRect(self.rect(), QColor("#2a2622"))
        p.setPen(QPen(QColor("#8c7344" if self.armed else "#565b62"), 2))
        p.drawRect(1, 1, self.width() - 2, self.height() - 2)

        cx, cy = self.width() / 2.0, self.height() / 2.0
        # Subtle cross arms in jade-teal
        p.setPen(QPen(QColor("#3d7c6c"), 4))
        p.drawLine(QPointF(cx - 16, cy - 16), QPointF(cx + 16, cy + 16))
        p.drawLine(QPointF(cx - 16, cy + 16), QPointF(cx + 16, cy - 16))
        # Rotor shrouds in antique bronze
        p.setBrush(QBrush(QColor("#222428")))
        p.setPen(QPen(QColor("#c49a45"), 2))
        for dx, dy in [(-16, -16), (16, -16), (-16, 16), (16, 16)]:
            p.drawEllipse(QPointF(cx + dx, cy + dy), 6.5, 6.5)
        # Crimson armored fuselage
        hull = QPolygonF([
            QPointF(cx, cy - 11),
            QPointF(cx + 9, cy - 4),
            QPointF(cx + 9, cy + 7),
            QPointF(cx, cy + 11),
            QPointF(cx - 9, cy + 7),
            QPointF(cx - 9, cy - 4),
        ])
        p.setBrush(QBrush(QColor("#9c2320")))
        p.setPen(QPen(QColor("#d4b468"), 1.5))
        p.drawPolygon(hull)
        # Silver core deck strip
        p.setBrush(QBrush(QColor("#d0cdd4")))
        p.setPen(Qt.NoPen)
        p.drawRect(int(cx - 4), int(cy - 3), 8, 6)
        p.end()


class MiniMapWidget(QWidget):
    """Interactive Citadel Valley minimap for drawing & monitoring autonomous routes."""

    route_changed = Signal()

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumSize(250, 265)
        self.setCursor(Qt.CrossCursor)
        self.waypoints: list[dict] = []
        self.telemetry: dict = {}
        self.active_vfx: list[dict] = []
        self.default_alt = 4.2
        self.stay_safe = True
        self.setToolTip("Sol tık: rota noktası ekle | Sağ tık: son noktayı sil")

    def _transform(self):
        b = config.BASE_MAP_FEATURES["bounds"]
        w, h = self.width(), self.height()
        scale = min(w / (b["xmax"] - b["xmin"]), h / (b["ymax"] - b["ymin"])) * 0.96
        cx, cy = w / 2.0, h / 2.0
        return cx, cy, scale

    def _to_px(self, wx: float, wy: float) -> QPointF:
        cx, cy, sc = self._transform()
        return QPointF(cx + wx * sc, cy - wy * sc)

    def _to_world(self, px: float, py: float) -> tuple[float, float]:
        cx, cy, sc = self._transform()
        wx = (px - cx) / sc
        wy = -(py - cy) / sc
        if self.stay_safe:
            wx = max(-31.0, min(30.0, wx))
            wy = max(-18.0, min(28.0, wy))
        return round(wx, 1), round(wy, 1)

    def mousePressEvent(self, event) -> None:
        if event.button() == Qt.LeftButton:
            wx, wy = self._to_world(event.position().x(), event.position().y())
            wp_id = f"WP-{len(self.waypoints) + 1:02d}"
            self.waypoints.append({"id": wp_id, "x": wx, "y": wy, "z": self.default_alt, "mark": True})
            self.route_changed.emit()
            self.update()
        elif event.button() == Qt.RightButton:
            if self.waypoints:
                self.waypoints.pop()
                self.route_changed.emit()
                self.update()

    def paintEvent(self, event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        cx, cy, sc = self._transform()

        # Alpine valley grass background
        p.fillRect(self.rect(), QColor("#364526"))

        # Subtle ridge shading border
        p.setPen(QPen(QColor("#26301b"), 10))
        p.drawRect(self.rect())

        # Warm sandy fortress courtyard
        ap = config.BASE_MAP_FEATURES["apron"]
        p0 = self._to_px(ap["xmin"], ap["ymax"])
        p1 = self._to_px(ap["xmax"], ap["ymin"])
        p.fillRect(int(p0.x()), int(p0.y()), int(p1.x() - p0.x()), int(p1.y() - p0.y()), QColor("#6e5e46"))
        p.setPen(QPen(QColor("#4f4331"), 1))
        p.drawRect(int(p0.x()), int(p0.y()), int(p1.x() - p0.x()), int(p1.y() - p0.y()))

        # Winding south teal river
        p.setPen(QPen(QColor("#2c5b69"), max(6.0, 9.0 * sc), Qt.SolidLine, Qt.RoundCap))
        prev = None
        for x in range(-44, 45, 4):
            ry = -28.0 + 4.4 * math.sin(x * 0.085 + 0.5)
            cur = self._to_px(x, ry)
            if prev is not None:
                p.drawLine(prev, cur)
            prev = cur

        # Stone arch bridge across river
        bp = self._to_px(6.0, -26.0)
        p.setPen(QPen(QColor("#8c8170"), max(4.0, 3.0 * sc)))
        p.drawLine(QPointF(bp.x(), bp.y() - 7 * sc), QPointF(bp.x(), bp.y() + 7 * sc))

        # Keep, Pavilions & Obelisk
        for bl in config.BASE_MAP_FEATURES["buildings"]:
            tl = self._to_px(bl["x"], bl["y"] + bl["h"])
            br = self._to_px(bl["x"] + bl["w"], bl["y"])
            p.fillRect(int(tl.x()), int(tl.y()), max(2, int(br.x() - tl.x())), max(2, int(br.y() - tl.y())),
                       QColor("#5b3b2c") if "KEEP" in bl["name"] else QColor("#4d4841"))
            p.setPen(QPen(QColor("#8f7854"), 1))
            p.drawRect(int(tl.x()), int(tl.y()), max(2, int(br.x() - tl.x())), max(2, int(br.y() - tl.y())))

        # Landing pads
        for pad in config.BASE_MAP_FEATURES["pads"]:
            pt = self._to_px(pad["x"], pad["y"])
            rad = pad["r"] * sc
            p.setBrush(QBrush(QColor("#4a4339")))
            p.setPen(QPen(QColor("#c79d44"), 1.6))
            p.drawEllipse(pt, rad, rad)
            p.setPen(QColor("#e8dec8"))
            p.setFont(QFont("DejaVu Sans", 6, QFont.Bold))
            p.drawText(int(pt.x() - 4), int(pt.y() + 3), "H")

        # Mark medallions & OBS board
        for mk in config.BASE_MAP_FEATURES["marks"]:
            pt = self._to_px(mk["x"], mk["y"])
            rad = max(3.5, mk["r"] * sc)
            col = QColor("#d94b3b") if mk["id"] == "OBS-01" else QColor("#58a866")
            p.setBrush(QBrush(col))
            p.setPen(QPen(QColor("#1e211e"), 1))
            p.drawEllipse(pt, rad, rad)

        # Active VFX markers
        for v in self.active_vfx:
            pt = self._to_px(float(v.get("x", 0)), float(v.get("y", 0)))
            p.setBrush(Qt.NoBrush)
            p.setPen(QPen(QColor("#eb9b34"), 2))
            p.drawEllipse(pt, 9, 9)

        # Flight trail
        trail = self.telemetry.get("trail", [])
        if len(trail) > 1:
            p.setPen(QPen(QColor("#69b8d4"), 1.5))
            for i in range(1, len(trail)):
                p.drawLine(self._to_px(trail[i - 1][0], trail[i - 1][1]), self._to_px(trail[i][0], trail[i][1]))

        # Drawn route path (classic yellow diamonds matching screenshot!)
        if self.waypoints:
            pos = self.telemetry.get("position", {"x": 0.0, "y": 0.0})
            p.setPen(QPen(QColor("#e5cf52"), 1.4, Qt.DashLine))
            prev = self._to_px(float(pos.get("x", 0.0)), float(pos.get("y", 0.0)))
            for wp in self.waypoints:
                cur = self._to_px(wp["x"], wp["y"])
                p.drawLine(prev, cur)
                prev = cur
            for idx, wp in enumerate(self.waypoints):
                pt = self._to_px(wp["x"], wp["y"])
                dm = QPolygonF([
                    QPointF(pt.x(), pt.y() - 5),
                    QPointF(pt.x() + 5, pt.y()),
                    QPointF(pt.x(), pt.y() + 5),
                    QPointF(pt.x() - 5, pt.y()),
                ])
                p.setBrush(QBrush(QColor("#f2de5c")))
                p.setPen(QPen(QColor("#1e1a0f"), 1))
                p.drawPolygon(dm)
                p.setPen(QColor("#ffffff"))
                p.setFont(QFont("DejaVu Sans", 6))
                p.drawText(int(pt.x() + 6), int(pt.y() - 3), str(idx + 1))

        # Bones UAV chevron
        pos = self.telemetry.get("position", {"x": 0.0, "y": 0.0})
        yaw_deg = float(self.telemetry.get("attitude", {}).get("yaw_deg", 25.0))
        dpt = self._to_px(float(pos.get("x", 0.0)), float(pos.get("y", 0.0)))
        p.save()
        p.translate(dpt)
        p.rotate(-yaw_deg)
        chev = QPolygonF([QPointF(8, 0), QPointF(-6, -5), QPointF(-3, 0), QPointF(-6, 5)])
        p.setBrush(QBrush(QColor("#4fd4e8")))
        p.setPen(QPen(QColor("#0e1316"), 1.2))
        p.drawPolygon(chev)
        p.restore()

        # Corner frame & label matching screenshot (reset brush so it doesn't fill yellow!)
        p.setBrush(Qt.NoBrush)
        p.setPen(QPen(QColor("#4a4f56"), 1))
        p.drawRect(0, 0, self.width() - 1, self.height() - 1)
        p.fillRect(4, 4, 18, 16, QColor(20, 22, 24, 190))
        p.setPen(QColor("#d6d9dd"))
        p.setFont(QFont("DejaVu Sans", 7, QFont.Bold))
        p.drawText(9, 15, "M")
        p.end()


class RosBridgeWorker(Node):
    """Lightweight ROS 2 client running in a background thread for the desktop GUI."""

    def __init__(self, on_telem, on_alert, on_vfx) -> None:
        super().__init__("bones_desktop_gui")
        self._on_telem = on_telem
        self._on_alert = on_alert
        self._on_vfx = on_vfx

        self.cmd_pub = self.create_publisher(String, "/bones/cmd", 20)
        self.manual_pub = self.create_publisher(Twist, "/bones/manual_vel", 20)
        self.mission_pub = self.create_publisher(String, "/bones/mission_cmd", 10)
        self.vfx_pub = self.create_publisher(String, "/bones/vfx_cmd", 10)

        self.create_subscription(String, "/bones/telemetry", self._cb_telem, 20)
        self.create_subscription(String, "/bones/alerts", self._cb_alert, 20)
        self.create_subscription(String, "/bones/vfx_event", self._cb_vfx, 20)

    def _cb_telem(self, msg: String) -> None:
        try:
            self._on_telem(json.loads(msg.data))
        except Exception:
            pass

    def _cb_alert(self, msg: String) -> None:
        try:
            self._on_alert(json.loads(msg.data))
        except Exception:
            pass

    def _cb_vfx(self, msg: String) -> None:
        try:
            self._on_vfx(json.loads(msg.data))
        except Exception:
            pass

    def send_cmd(self, payload: dict) -> None:
        m = String()
        m.data = json.dumps(payload)
        self.cmd_pub.publish(m)

    def send_manual(self, vx: float, vy: float, vz: float, wz: float) -> None:
        t = Twist()
        t.linear.x = float(vx)
        t.linear.y = float(vy)
        t.linear.z = float(vz)
        t.angular.z = float(wz)
        self.manual_pub.publish(t)

    def send_mission(self, payload: dict) -> None:
        m = String()
        m.data = json.dumps(payload)
        self.mission_pub.publish(m)

    def send_vfx(self, payload: dict) -> None:
        m = String()
        m.data = json.dumps(payload)
        self.vfx_pub.publish(m)


class BonesDesktopWindow(QMainWindow):
    sig_telem = Signal(dict)
    sig_alert = Signal(dict)
    sig_vfx = Signal(dict)

    def __init__(self, ros_node: RosBridgeWorker) -> None:
        super().__init__()
        self.ros = ros_node
        self.setWindowTitle("Bones Control Panel — BN-01")
        self.resize(840, 495)
        self.setMinimumSize(780, 460)
        self.setStyleSheet(DARK_QSS)

        self.telemetry: dict = {}
        self.routes: dict[str, dict] = self._load_routes()
        self.recording = False
        self._last_rec_pos = (0.0, 0.0)
        self.active_keys: set[int] = set()
        self.held_btn_vec: tuple[float, float, float, float] | None = None

        self._build_ui()

        self.sig_telem.connect(self._update_telemetry)
        self.sig_alert.connect(self._append_alert)
        self.sig_vfx.connect(self._update_vfx)

        # Continuous manual command timer (10 Hz while WASD button or key is held)
        self._teleop_timer = QTimer(self)
        self._teleop_timer.setInterval(100)
        self._teleop_timer.timeout.connect(self._teleop_tick)
        self._teleop_timer.start()

        # Global event filter so WASD / QE / Space / Shift work regardless of focused button/tab
        self._teleop_keys = {
            Qt.Key_W, Qt.Key_A, Qt.Key_S, Qt.Key_D,
            Qt.Key_Up, Qt.Key_Down, Qt.Key_Left, Qt.Key_Right,
            Qt.Key_Q, Qt.Key_E, Qt.Key_Space, Qt.Key_Shift,
        }
        app = QApplication.instance()
        if app is not None:
            app.installEventFilter(self)

        self._append_alert({"ts": time.time(), "level": "INFO", "message": "Desktop Control Panel online — Citadel Valley"})

    def _load_routes(self) -> dict[str, dict]:
        data = {k: dict(v) for k, v in DEFAULT_ROUTES.items()}
        try:
            if ROUTES_PATH.exists():
                saved = json.loads(ROUTES_PATH.read_text(encoding="utf-8"))
                if isinstance(saved, dict):
                    data.update(saved)
        except Exception:
            pass
        return data

    def _save_routes(self) -> None:
        try:
            ROUTES_PATH.parent.mkdir(parents=True, exist_ok=True)
            ROUTES_PATH.write_text(json.dumps(self.routes, indent=2), encoding="utf-8")
        except Exception:
            pass

    def _build_ui(self) -> None:
        root = QWidget()
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.setContentsMargins(8, 8, 8, 6)
        outer.setSpacing(6)

        body = QHBoxLayout()
        body.setSpacing(8)
        outer.addLayout(body, 1)

        # ==================== LEFT COLUMN (Emblem + Bars + Minimap) ====================
        self.left_panel = QWidget()
        self.left_panel.setFixedWidth(262)
        left = QVBoxLayout(self.left_panel)
        left.setContentsMargins(0, 0, 0, 0)
        left.setSpacing(5)

        self.lbl_header = QLabel("BN-01, BONES | Citadel Valley, STANDBY")
        self.lbl_header.setStyleSheet("color: #cfd4da; font-size: 11px;")
        left.addWidget(self.lbl_header)

        unit_row = QHBoxLayout()
        unit_row.setSpacing(6)
        self.emblem = UnitEmblemWidget()
        unit_row.addWidget(self.emblem)

        bars_col = QVBoxLayout()
        bars_col.setSpacing(2)
        self.bar_bat = self._make_bar("#b5302c", "BAT 100%")
        self.bar_link = self._make_bar("#2f5ec4", "LINK 0%")
        self.bar_msn = self._make_bar("#555a60", "MSN 0%")
        bars_col.addWidget(self.bar_bat)
        bars_col.addWidget(self.bar_link)
        bars_col.addWidget(self.bar_msn)
        unit_row.addLayout(bars_col, 1)
        left.addLayout(unit_row)

        sub_row = QHBoxLayout()
        self.lbl_timer = QLabel("Flight: 00:00  |  Mode: DISARMED")
        self.lbl_timer.setStyleSheet("color: #b4bac2; font-size: 10px;")
        btn_logs = QPushButton("Logs")
        btn_logs.setFixedWidth(52)
        btn_logs.clicked.connect(lambda: self.tabs.setCurrentIndex(3))
        sub_row.addWidget(self.lbl_timer, 1)
        sub_row.addWidget(btn_logs)
        left.addLayout(sub_row)

        self.minimap = MiniMapWidget()
        self.minimap.route_changed.connect(self._on_route_changed)
        left.addWidget(self.minimap, 1)

        chk_row1 = QHBoxLayout()
        self.chk_show_map = QCheckBox("Minimap")
        self.chk_show_map.setChecked(True)
        self.chk_show_map.toggled.connect(self.minimap.setVisible)
        self.chk_stay_safe = QCheckBox("Stay safe")
        self.chk_stay_safe.setChecked(True)
        self.chk_stay_safe.toggled.connect(self._toggle_stay_safe)
        self.chk_topmost = QCheckBox("TopMost")
        self.chk_topmost.toggled.connect(self._toggle_topmost)
        chk_row1.addWidget(self.chk_show_map)
        chk_row1.addWidget(self.chk_stay_safe)
        chk_row1.addWidget(self.chk_topmost)
        left.addLayout(chk_row1)

        body.addWidget(self.left_panel)

        # ==================== RIGHT COLUMN (Tabbed Control Utility) ====================
        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_main_tab(), "Main")
        self.tabs.addTab(self._build_routes_tab(), "Routes && Auto")
        self.tabs.addTab(self._build_vfx_tab(), "Visual FX")
        self.tabs.addTab(self._build_logs_tab(), "Logs")
        body.addWidget(self.tabs, 1)

        # Footer strip
        foot = QHBoxLayout()
        lbl_left = QLabel("Click minimap to draw route  ·  Right-click to undo  ·  WASD / QE / Space / Shift to fly")
        lbl_left.setStyleSheet("color: #7d848d; font-size: 10px;")
        lbl_right = QLabel("Bones Control Panel v2.0 | ROS 2 + Gazebo")
        lbl_right.setStyleSheet("color: #a4abb3; font-size: 10px;")
        foot.addWidget(lbl_left, 1)
        foot.addWidget(lbl_right)
        outer.addLayout(foot)

    def _make_bar(self, color: str, text: str) -> QProgressBar:
        bar = QProgressBar()
        bar.setRange(0, 100)
        bar.setValue(0)
        bar.setFormat(text)
        bar.setFixedHeight(17)
        bar.setAlignment(Qt.AlignCenter)
        bar.setStyleSheet(
            f"QProgressBar {{ background-color: #16181a; border: 1px solid #3f444b; color: #f2f4f7; font-size: 10px; font-weight: bold; }}"
            f"QProgressBar::chunk {{ background-color: {color}; }}"
        )
        return bar

    # ---------------- Tab 1: Main (Flight Commands + WASD Buttons + Telemetry)
    def _build_main_tab(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setSpacing(8)

        gb_flight = QGroupBox("Flight Commands")
        fg = QGridLayout(gb_flight)
        fg.setSpacing(5)
        btns = [
            ("ARM", lambda: self.ros.send_cmd({"action": "ARM"}), 0, 0),
            ("DISARM", lambda: self.ros.send_cmd({"action": "DISARM"}), 0, 1),
            ("TAKEOFF", lambda: self.ros.send_cmd({"action": "TAKEOFF", "alt": self.spin_alt.value()}), 0, 2),
            ("LAND", lambda: self.ros.send_cmd({"action": "LAND"}), 0, 3),
            ("RTH (PAD-01)", lambda: self.ros.send_cmd({"action": "RTH"}), 1, 0),
            ("PAUSE", self._cmd_pause, 1, 1),
            ("RESUME", self._cmd_resume, 1, 2),
        ]
        for label, fn, r, c in btns:
            b = QPushButton(label)
            b.setFocusPolicy(Qt.NoFocus)
            b.clicked.connect(fn)
            fg.addWidget(b, r, c)
        estop = QPushButton("E-STOP")
        estop.setObjectName("estopBtn")
        estop.setFocusPolicy(Qt.NoFocus)
        estop.clicked.connect(lambda: self.ros.send_cmd({"action": "EMERGENCY_STOP"}))
        fg.addWidget(estop, 1, 3)
        lay.addWidget(gb_flight)

        gb_wasd = QGroupBox("Manual Flight (W / A / S / D Buttons or Keyboard)")
        wl = QVBoxLayout(gb_wasd)
        grid = QGridLayout()
        grid.setSpacing(5)

        def make_hold(text: str, vec: tuple[float, float, float, float]) -> QPushButton:
            b = QPushButton(text)
            b.setMinimumHeight(34)
            b.setFocusPolicy(Qt.NoFocus)
            b.setFont(QFont("DejaVu Sans", 10, QFont.Bold))
            b.pressed.connect(lambda v=vec: self._start_btn_hold(v))
            b.released.connect(self._stop_btn_hold)
            return b

        grid.addWidget(make_hold("Q  ↺", (0, 0, 0, 0.7)), 0, 0)
        grid.addWidget(make_hold("W  ↑", (1, 0, 0, 0)), 0, 1)
        grid.addWidget(make_hold("E  ↻", (0, 0, 0, -0.7)), 0, 2)
        grid.addWidget(make_hold("+Z  UP", (0, 0, 1, 0)), 0, 3)
        grid.addWidget(make_hold("A  ←", (0, 1, 0, 0)), 1, 0)
        grid.addWidget(make_hold("S  ↓", (-1, 0, 0, 0)), 1, 1)
        grid.addWidget(make_hold("D  →", (0, -1, 0, 0)), 1, 2)
        grid.addWidget(make_hold("-Z  DN", (0, 0, -1, 0)), 1, 3)
        wl.addLayout(grid)

        spd_row = QHBoxLayout()
        spd_row.addWidget(QLabel("Speed:"))
        self.sld_speed = QSlider(Qt.Horizontal)
        self.sld_speed.setRange(8, 40)
        self.sld_speed.setValue(24)
        self.lbl_speed = QLabel("2.4 m/s")
        self.sld_speed.valueChanged.connect(lambda v: self.lbl_speed.setText(f"{v/10.0:.1f} m/s"))
        spd_row.addWidget(self.sld_speed, 1)
        spd_row.addWidget(self.lbl_speed)
        wl.addLayout(spd_row)
        lay.addWidget(gb_wasd)

        gb_tel = QGroupBox("Telemetry")
        tg = QGridLayout(gb_tel)
        self.lbl_pos = QLabel("POS: 0.00, 0.00 m")
        self.lbl_alt = QLabel("ALT AGL: 0.00 m")
        self.lbl_spd = QLabel("SPEED: 0.00 m/s")
        self.lbl_hdg = QLabel("HDG: 000°")
        self.lbl_att = QLabel("R/P: 0.0° / 0.0°")
        self.lbl_gps = QLabel("GPS: 3D · 14 SAT")
        self.lbl_wind = QLabel("WIND: 0.0 m/s")
        self.lbl_motors = QLabel("RPM: 0 | 0 | 0 | 0")
        for idx, lbl in enumerate([
            self.lbl_pos, self.lbl_alt, self.lbl_spd, self.lbl_hdg,
            self.lbl_att, self.lbl_gps, self.lbl_wind, self.lbl_motors,
        ]):
            lbl.setStyleSheet("font-family: monospace; color: #d0d5dc;")
            tg.addWidget(lbl, idx // 2, idx % 2)
        lay.addWidget(gb_tel)
        lay.addStretch(1)
        return w

    # ---------------- Tab 2: Routes & Auto Mode (styled directly after screenshot!)
    def _build_routes_tab(self) -> QWidget:
        w = QWidget()
        main = QVBoxLayout(w)
        main.setSpacing(6)

        top = QHBoxLayout()
        top.setSpacing(6)

        # Left column: Route Saver + Auto Mode Settings
        left_col = QVBoxLayout()
        gb_save = QGroupBox("Route Saver")
        sg = QGridLayout(gb_save)
        sg.addWidget(QLabel("Route Name:"), 0, 0)
        self.ed_route_name = QLineEdit()
        self.ed_route_name.setPlaceholderText("e.g. my_survey")
        sg.addWidget(self.ed_route_name, 0, 1)
        self.btn_record = QPushButton("Record Route")
        self.btn_record.setCheckable(True)
        self.btn_record.toggled.connect(self._toggle_record)
        sg.addWidget(self.btn_record, 0, 2)

        btn_add_pos = QPushButton("Add Position")
        btn_add_pos.clicked.connect(self._add_current_pos)
        sg.addWidget(btn_add_pos, 1, 0, 1, 2)
        btn_save_route = QPushButton("Save Route")
        btn_save_route.clicked.connect(self._save_current_route)
        sg.addWidget(btn_save_route, 1, 2)

        self.lbl_wp_count = QLabel("0 wp  (click minimap)")
        self.lbl_wp_count.setStyleSheet("color: #9ba3ad; font-size: 10px;")
        sg.addWidget(self.lbl_wp_count, 2, 0, 1, 2)
        btn_clear_route = QPushButton("Clear")
        btn_clear_route.clicked.connect(self._clear_route)
        sg.addWidget(btn_clear_route, 2, 2)
        left_col.addWidget(gb_save)

        gb_auto = QGroupBox("Auto Mode Settings")
        al = QVBoxLayout(gb_auto)
        self.rb_drawn = QRadioButton("Follow drawn / selected route")
        self.rb_patrol = QRadioButton("Patrol all mark zones (MARK-01..04)")
        self.rb_obs = QRadioButton("Inspect OBS-01 board && Return")
        self.rb_drawn.setChecked(True)
        grp = QButtonGroup(self)
        for rb in (self.rb_drawn, self.rb_patrol, self.rb_obs):
            grp.addButton(rb)
            al.addWidget(rb)

        params = QHBoxLayout()
        params.addWidget(QLabel("Alt (m):"))
        self.spin_alt = QDoubleSpinBox()
        self.spin_alt.setRange(2.0, 18.0)
        self.spin_alt.setValue(4.2)
        self.spin_alt.setSingleStep(0.5)
        self.spin_alt.valueChanged.connect(lambda v: setattr(self.minimap, "default_alt", v))
        params.addWidget(self.spin_alt)
        params.addWidget(QLabel("Dwell (s):"))
        self.spin_dwell = QDoubleSpinBox()
        self.spin_dwell.setRange(1.5, 15.0)
        self.spin_dwell.setValue(4.0)
        self.spin_dwell.setSingleStep(0.5)
        params.addWidget(self.spin_dwell)
        al.addLayout(params)

        opts = QHBoxLayout()
        self.chk_auto_mark = QCheckBox("Auto Mark")
        self.chk_auto_mark.setChecked(True)
        self.chk_auto_rth = QCheckBox("Auto RTH")
        self.chk_auto_rth.setChecked(True)
        opts.addWidget(self.chk_auto_mark)
        opts.addWidget(self.chk_auto_rth)
        al.addLayout(opts)
        left_col.addWidget(gb_auto)

        top.addLayout(left_col, 3)

        # Right column: Saved Routes Table (Route | Map)
        right_col = QVBoxLayout()
        self.tbl_routes = QTableWidget(0, 2)
        self.tbl_routes.setHorizontalHeaderLabels(["Route", "Map"])
        self.tbl_routes.setAlternatingRowColors(True)
        self.tbl_routes.setSelectionBehavior(QTableWidget.SelectRows)
        self.tbl_routes.setEditTriggers(QTableWidget.NoEditTriggers)
        self.tbl_routes.verticalHeader().setVisible(False)
        self.tbl_routes.horizontalHeader().setSectionResizeMode(0, QHeaderView.Stretch)
        self.tbl_routes.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeToContents)
        self.tbl_routes.doubleClicked.connect(self._load_selected_route)
        right_col.addWidget(self.tbl_routes, 1)

        rbtns = QHBoxLayout()
        btn_load = QPushButton("Load")
        btn_load.clicked.connect(self._load_selected_route)
        btn_del = QPushButton("Delete")
        btn_del.clicked.connect(self._delete_selected_route)
        rbtns.addWidget(btn_load)
        rbtns.addWidget(btn_del)
        right_col.addLayout(rbtns)

        hint = QLabel("double-click route -> load on minimap")
        hint.setStyleSheet("color: #7d848d; font-size: 9.5px;")
        right_col.addWidget(hint)
        top.addLayout(right_col, 2)

        main.addLayout(top, 1)

        # Big START AUTO / ABORT bar matching screenshot
        action_row = QHBoxLayout()
        self.btn_start_auto = QPushButton("Start Auto Mode")
        self.btn_start_auto.setObjectName("startAutoBtn")
        self.btn_start_auto.clicked.connect(self._start_auto_mode)
        btn_abort = QPushButton("Abort / Land")
        btn_abort.setMinimumHeight(26)
        btn_abort.setFixedWidth(120)
        btn_abort.clicked.connect(lambda: self.ros.send_mission({"action": "ABORT"}))
        action_row.addWidget(self.btn_start_auto, 1)
        action_row.addWidget(btn_abort)
        main.addLayout(action_row)

        self._refresh_routes_table()
        return w

    # ---------------- Tab 3: Standalone Visual FX (non-weapon visual events only)
    def _build_vfx_tab(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        note = QLabel("Standalone visual-only simulation effects (no weapon, ammunition, or explosive mechanics).")
        note.setStyleSheet("color: #9ba3ad; font-size: 10px;")
        lay.addWidget(note)

        gb = QGroupBox("Cinematic Visual Events")
        g = QGridLayout(gb)
        fx = [
            ("LIGHT TRAIL", {"effect": "light_trail", "x": 6.0, "y": -2.0, "z": 4.2, "label": "LIGHT TRAIL"}, 0, 0),
            ("IMPACT FLARE", {"effect": "impact_flare", "x": 8.0, "y": -4.0, "z": 0.1, "label": "IMPACT FLARE"}, 0, 1),
            ("MIST PLUME", {"effect": "mist_plume", "x": 8.0, "y": -3.0, "z": 0.2, "label": "MIST PLUME"}, 1, 0),
            ("CINEMATIC BURST", {"effect": "cinematic_burst", "x": 10.0, "y": 7.0, "z": 0.05, "label": "CINEMATIC BURST"}, 1, 1),
            ("MARKER PULSE", {"effect": "marker_pulse", "x": 0.0, "y": 0.0, "z": 0.1, "label": "MARKER PULSE"}, 2, 0),
            ("CLEAR ALL VFX", {"action": "RESET"}, 2, 1),
        ]
        for label, payload, r, c in fx:
            b = QPushButton(label)
            b.setMinimumHeight(30)
            b.clicked.connect(lambda _=False, pl=payload: self.ros.send_vfx(pl))
            g.addWidget(b, r, c)
        lay.addWidget(gb)

        self.tbl_vfx = QTableWidget(0, 3)
        self.tbl_vfx.setHorizontalHeaderLabels(["Effect", "Position", "Duration"])
        self.tbl_vfx.setAlternatingRowColors(True)
        self.tbl_vfx.setEditTriggers(QTableWidget.NoEditTriggers)
        self.tbl_vfx.verticalHeader().setVisible(False)
        self.tbl_vfx.horizontalHeader().setSectionResizeMode(0, QHeaderView.Stretch)
        self.tbl_vfx.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeToContents)
        self.tbl_vfx.horizontalHeader().setSectionResizeMode(2, QHeaderView.ResizeToContents)
        lay.addWidget(self.tbl_vfx, 1)
        return w

    # ---------------- Tab 4: Logs
    def _build_logs_tab(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        self.log_box = QPlainTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.setStyleSheet("font-family: monospace; font-size: 10px;")
        lay.addWidget(self.log_box, 1)
        btn = QPushButton("Clear Logs")
        btn.setFixedWidth(96)
        btn.clicked.connect(self.log_box.clear)
        lay.addWidget(btn, 0, Qt.AlignRight)
        return w

    # ---------------- Actions & Callbacks
    def _toggle_topmost(self, checked: bool) -> None:
        self.setWindowFlag(Qt.WindowStaysOnTopHint, checked)
        self.show()

    def _toggle_stay_safe(self, checked: bool) -> None:
        self.minimap.stay_safe = checked

    def _cmd_pause(self) -> None:
        self.ros.send_cmd({"action": "PAUSE"})
        self.ros.send_mission({"action": "PAUSE"})

    def _cmd_resume(self) -> None:
        self.ros.send_cmd({"action": "RESUME"})
        self.ros.send_mission({"action": "RESUME"})

    def _on_route_changed(self) -> None:
        n = len(self.minimap.waypoints)
        self.lbl_wp_count.setText(f"{n} wp  (right-click undo)" if n else "0 wp  (click minimap)")

    def _clear_route(self) -> None:
        self.minimap.waypoints.clear()
        self.minimap.update()
        self._on_route_changed()

    def _add_current_pos(self) -> None:
        pos = self.telemetry.get("position", {"x": 0.0, "y": 0.0})
        wx, wy = round(float(pos.get("x", 0.0)), 1), round(float(pos.get("y", 0.0)), 1)
        self.minimap.waypoints.append({
            "id": f"WP-{len(self.minimap.waypoints) + 1:02d}",
            "x": wx, "y": wy, "z": self.spin_alt.value(), "mark": True,
        })
        self.minimap.update()
        self._on_route_changed()

    def _toggle_record(self, checked: bool) -> None:
        self.recording = checked
        self.btn_record.setText("Stop Rec" if checked else "Record Route")
        if checked:
            pos = self.telemetry.get("position", {"x": 0.0, "y": 0.0})
            self._last_rec_pos = (float(pos.get("x", 0.0)), float(pos.get("y", 0.0)))

    def _refresh_routes_table(self) -> None:
        self.tbl_routes.setRowCount(0)
        for name, entry in self.routes.items():
            row = self.tbl_routes.rowCount()
            self.tbl_routes.insertRow(row)
            self.tbl_routes.setItem(row, 0, QTableWidgetItem(name))
            self.tbl_routes.setItem(row, 1, QTableWidgetItem(str(entry.get("map", "citadel_valley"))))

    def _save_current_route(self) -> None:
        name = self.ed_route_name.text().strip()
        if not name or not self.minimap.waypoints:
            return
        self.routes[name] = {
            "map": "citadel_valley",
            "waypoints": [dict(wp) for wp in self.minimap.waypoints],
        }
        self._save_routes()
        self._refresh_routes_table()
        self._append_alert({"ts": time.time(), "level": "INFO", "message": f"Saved route '{name}' ({len(self.minimap.waypoints)} pts)"})

    def _load_selected_route(self) -> None:
        row = self.tbl_routes.currentRow()
        if row < 0:
            return
        name = self.tbl_routes.item(row, 0).text()
        entry = self.routes.get(name)
        if not entry:
            return
        self.minimap.waypoints = [dict(wp) for wp in entry.get("waypoints", [])]
        self.minimap.update()
        self._on_route_changed()
        self.ed_route_name.setText(name)
        self.rb_drawn.setChecked(True)

    def _delete_selected_route(self) -> None:
        row = self.tbl_routes.currentRow()
        if row < 0:
            return
        name = self.tbl_routes.item(row, 0).text()
        if name in self.routes:
            del self.routes[name]
            self._save_routes()
            self._refresh_routes_table()

    def _start_auto_mode(self) -> None:
        if self.rb_patrol.isChecked():
            wps = [dict(wp) for wp in DEFAULT_ROUTES["patrol_marks"]["waypoints"]]
            mname = "Mark Zone Patrol"
        elif self.rb_obs.isChecked():
            wps = [dict(wp) for wp in DEFAULT_ROUTES["obs_check"]["waypoints"]]
            mname = "OBS-01 Inspection"
        else:
            if not self.minimap.waypoints:
                self.minimap.waypoints = [dict(wp) for wp in DEFAULT_ROUTES["patrol_marks"]["waypoints"]]
                self._on_route_changed()
                self.minimap.update()
            wps = [dict(wp) for wp in self.minimap.waypoints]
            mname = self.ed_route_name.text().strip() or "Custom Route"

        self.ros.send_mission({
            "action": "START",
            "name": mname,
            "waypoints": wps,
            "dwell_sec": self.spin_dwell.value(),
            "auto_mark": self.chk_auto_mark.isChecked(),
            "auto_rth": self.chk_auto_rth.isChecked(),
        })

    # ---------------- Manual WASD Button & Keyboard Teleop
    def _start_btn_hold(self, vec: tuple[float, float, float, float]) -> None:
        self.held_btn_vec = vec
        self._teleop_tick()

    def _stop_btn_hold(self) -> None:
        self.held_btn_vec = None
        self.ros.send_manual(0.0, 0.0, 0.0, 0.0)

    def _is_text_input_focused(self) -> bool:
        return isinstance(self.focusWidget(), (QLineEdit, QDoubleSpinBox, QPlainTextEdit))

    def eventFilter(self, obj, event) -> bool:
        etype = event.type()
        if etype == QEvent.WindowDeactivate and obj is self:
            if self.active_keys or self.held_btn_vec is not None:
                self.active_keys.clear()
                self.held_btn_vec = None
                self.ros.send_manual(0.0, 0.0, 0.0, 0.0)
            return False

        if etype in (QEvent.KeyPress, QEvent.KeyRelease) and self.isActiveWindow():
            if not self._is_text_input_focused():
                key = event.key()
                if key in self._teleop_keys:
                    if not event.isAutoRepeat():
                        if etype == QEvent.KeyPress:
                            self.active_keys.add(key)
                        else:
                            if key in self.active_keys:
                                self.active_keys.discard(key)
                                if not self.active_keys and self.held_btn_vec is None:
                                    self.ros.send_manual(0.0, 0.0, 0.0, 0.0)
                    return True
        return super().eventFilter(obj, event)

    def closeEvent(self, event) -> None:
        app = QApplication.instance()
        if app is not None:
            app.removeEventFilter(self)
        self._teleop_timer.stop()
        super().closeEvent(event)

    def keyPressEvent(self, event: QKeyEvent) -> None:
        if self._is_text_input_focused():
            super().keyPressEvent(event)
            return
        if not event.isAutoRepeat() and event.key() in self._teleop_keys:
            self.active_keys.add(event.key())
            event.accept()
            return
        super().keyPressEvent(event)

    def keyReleaseEvent(self, event: QKeyEvent) -> None:
        if not event.isAutoRepeat() and event.key() in self.active_keys:
            self.active_keys.discard(event.key())
            if not self.active_keys and self.held_btn_vec is None:
                self.ros.send_manual(0.0, 0.0, 0.0, 0.0)
            event.accept()
            return
        super().keyReleaseEvent(event)

    def _teleop_tick(self) -> None:
        spd = self.sld_speed.value() / 10.0
        vx = vy = vz = wz = 0.0
        if self.held_btn_vec is not None:
            bx, by, bz, bw = self.held_btn_vec
            vx += bx * spd
            vy += by * spd
            vz += bz * 1.3
            wz += bw
        if Qt.Key_W in self.active_keys or Qt.Key_Up in self.active_keys:
            vx += spd
        if Qt.Key_S in self.active_keys or Qt.Key_Down in self.active_keys:
            vx -= spd
        if Qt.Key_A in self.active_keys or Qt.Key_Left in self.active_keys:
            vy += spd
        if Qt.Key_D in self.active_keys or Qt.Key_Right in self.active_keys:
            vy -= spd
        if Qt.Key_Q in self.active_keys:
            wz += 0.7
        if Qt.Key_E in self.active_keys:
            wz -= 0.7
        if Qt.Key_Space in self.active_keys:
            vz += 1.3
        if Qt.Key_Shift in self.active_keys:
            vz -= 1.0

        if any(abs(c) > 0.01 for c in (vx, vy, vz, wz)):
            self.ros.send_manual(vx, vy, vz, wz)

    # ---------------- Live ROS 2 Telemetry & Alerts
    def _update_telemetry(self, t: dict) -> None:
        self.telemetry = t
        online = bool(t.get("sim_connected", False))
        mode = str(t.get("mode", "DISARMED"))
        armed = bool(t.get("armed", False))
        self.lbl_header.setText(f"BN-01, BONES | Citadel Valley, {'LIVE' if online else 'STANDBY'}")
        self.emblem.set_armed(armed)

        bat = int(round(float(t.get("battery", {}).get("pct", 100.0))))
        self.bar_bat.setValue(max(0, min(100, bat)))
        self.bar_bat.setFormat(f"BAT {bat}%")
        self.bar_link.setValue(100 if online else 0)
        self.bar_link.setFormat("LINK 100%" if online else "LINK 0%")

        msn = t.get("mission", {}) or {}
        m_status = str(msn.get("status", "IDLE"))
        wps = msn.get("waypoints", []) or []
        idx = int(msn.get("wp_index", 0) or 0)
        m_pct = 100 if m_status == "COMPLETED" else (int(min(99, (idx / max(1, len(wps))) * 100)) if wps else 0)
        self.bar_msn.setValue(m_pct)
        self.bar_msn.setFormat(f"{m_status} {m_pct}%")

        fs = int(t.get("flight_seconds", 0))
        self.lbl_timer.setText(f"Flight: {fs//60:02d}:{fs%60:02d}  |  Mode: {mode}")

        pos = t.get("position", {})
        vel = t.get("velocity", {})
        att = t.get("attitude", {})
        gps = t.get("gps", {})
        wnd = t.get("wind", {})
        rpms = t.get("motors_rpm", [0, 0, 0, 0])

        self.lbl_pos.setText(f"POS: {pos.get('x', 0):.2f}, {pos.get('y', 0):.2f} m")
        self.lbl_alt.setText(f"ALT AGL: {pos.get('alt_agl', 0):.2f} m")
        self.lbl_spd.setText(f"SPEED: {vel.get('ground_speed', 0):.2f} m/s")
        self.lbl_hdg.setText(f"HDG: {int(round(att.get('yaw_deg', 0))):03d}°")
        self.lbl_att.setText(f"R/P: {att.get('roll_deg', 0):.1f}° / {att.get('pitch_deg', 0):.1f}°")
        self.lbl_gps.setText(f"GPS: {'3D' if gps.get('fix') else 'NO'} · {gps.get('sats', 0)} SAT")
        self.lbl_wind.setText(f"WIND: {wnd.get('speed', 0):.1f} m/s")
        self.lbl_motors.setText("RPM: " + " | ".join(str(int(r)) for r in rpms[:4]))

        if self.recording:
            px, py = float(pos.get("x", 0.0)), float(pos.get("y", 0.0))
            if math.hypot(px - self._last_rec_pos[0], py - self._last_rec_pos[1]) > 2.2:
                self._add_current_pos()
                self._last_rec_pos = (px, py)

        self.minimap.telemetry = t
        self.minimap.update()

    def _update_vfx(self, d: dict) -> None:
        active = d.get("active", []) or []
        self.minimap.active_vfx = active
        self.minimap.update()
        self.tbl_vfx.setRowCount(0)
        for v in active:
            r = self.tbl_vfx.rowCount()
            self.tbl_vfx.insertRow(r)
            self.tbl_vfx.setItem(r, 0, QTableWidgetItem(str(v.get("label", v.get("effect", "")))))
            self.tbl_vfx.setItem(r, 1, QTableWidgetItem(f"{v.get('x', 0):.1f}, {v.get('y', 0):.1f}"))
            self.tbl_vfx.setItem(r, 2, QTableWidgetItem(f"{v.get('duration', 0):.1f}s"))

    def _append_alert(self, a: dict) -> None:
        ts = time.strftime("%H:%M:%S", time.localtime(float(a.get("ts", time.time()))))
        lvl = str(a.get("level", "INFO"))
        msg = str(a.get("message", ""))
        self.log_box.appendPlainText(f"[{ts}] [{lvl}] {msg}")


def main(args=None) -> None:
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    app = QApplication(sys.argv)

    win_holder: list[BonesDesktopWindow] = []
    node = RosBridgeWorker(
        on_telem=lambda d: win_holder[0].sig_telem.emit(d) if win_holder else None,
        on_alert=lambda d: win_holder[0].sig_alert.emit(d) if win_holder else None,
        on_vfx=lambda d: win_holder[0].sig_vfx.emit(d) if win_holder else None,
    )
    win = BonesDesktopWindow(node)
    win_holder.append(win)

    # Graceful shutdown on Ctrl+C / SIGTERM (async-signal-safe flag polled by Qt timer)
    quit_flag = [False]

    def _request_quit(*_args) -> None:
        quit_flag[0] = True

    signal.signal(signal.SIGINT, _request_quit)
    signal.signal(signal.SIGTERM, _request_quit)
    sig_pump = QTimer()
    sig_pump.setInterval(120)

    def _check_quit() -> None:
        if quit_flag[0]:
            app.quit()

    sig_pump.timeout.connect(_check_quit)
    sig_pump.start()

    def _spin_ros() -> None:
        try:
            rclpy.spin(node)
        except (ExternalShutdownException, KeyboardInterrupt):
            pass

    spin_thread = threading.Thread(target=_spin_ros, daemon=True)
    spin_thread.start()

    win.show()
    code = 0
    try:
        code = app.exec()
    except KeyboardInterrupt:
        code = 0
    finally:
        sig_pump.stop()
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass
        spin_thread.join(timeout=1.5)
        node.destroy_node()
    sys.exit(code)


if __name__ == "__main__":
    main()
