"""Bones Yerel Masaüstü Kontrol Paneli (PySide6 + ROS 2 Lyrical, HD Türkçe Arayüz).

Özellikler:
- Gerçek Gazebo 3D render'ından alınmış Bones İHA portresi ve gerçekçi üstten vadi haritası
- Sade, mat antrasit/çelik profesyonel masaüstü tasarım (neon/AI renk geçişleri yok)
- Detaylı durum çubukları: Batarya (%, V), Bağlantı, GPS, Görev ilerlemesi
- Etkileşimli hava haritası: sol tık ile rota çiz, sağ tık ile son noktayı sil, canlı koordinat
- Basılı tutulabilen W/A/S/D, Q/E, +Z/-Z butonları ve pencere geneli klavye kontrolü
- Otomatik Mod: çizilen/kayıtlı rota, tüm işaret noktaları (MARK-01..04) veya OBS-01 gözlemi
- Canlı kamera (FPV/Gimbal), anlık sensörler, canlı telemetri grafikleri ve görev geçmişi
"""

from __future__ import annotations

from collections import deque
import base64
import csv
import html
import json
import math
import os
import signal
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from PySide6.QtCore import QEvent, QPointF, QRectF, Qt, QTimer, Signal
from PySide6.QtGui import (
    QBrush,
    QColor,
    QFont,
    QImage,
    QKeyEvent,
    QLinearGradient,
    QPainter,
    QPainterPath,
    QPen,
    QPixmap,
    QPolygonF,
)
from PySide6.QtWidgets import (
    QApplication,
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMainWindow,
    QPlainTextEdit,
    QPushButton,
    QRadioButton,
    QScrollArea,
    QSlider,
    QSpinBox,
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
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image as RosImage
from std_msgs.msg import Float64, String

from bones_sim import config
from bones_sim.path_planner import plan_path
from bones_sim.arcade_range import (
    ArcadeRangeController,
    HOLOGRAM_SLOTS,
    MODE_AUTO,
    MODE_MANUAL,
)
from bones_sim.vfx_player import DEFAULT_DEMO_POS, DEFAULT_LOG_PATH, VfxPlayer
from bones_sim.vision import Detection, detect_landmarks
from bones_sim.waypoint_arrival import (
    DEFAULT_ARRIVAL_THRESHOLD_M,
    DEFAULT_TARGET_POS,
    STATE_ARRIVED_DESPAWNED,
    STATE_EN_ROUTE,
    STATE_TR,
    WaypointArrivalController,
)


from bones_sim.gui_ros import RosBridgeWorker
from bones_sim.gui_theme import (
    DEFAULT_ROUTES,
    EXPORT_DIR,
    HD_QSS,
    MISSION_TR,
    MODE_TR,
    REPORT_DIR,
    ROUTES_PATH,
    SNAPSHOT_DIR,
    UI_ASSETS_DIR,
)
from bones_sim.gui_widgets import (
    AerialMiniMapWidget,
    BonesPortraitWidget,
    CameraHudWidget,
    LiveChartWidget,
    MagazineWidget,
    MarkStatusWidget,
    StatusBarWidget,
)


class BonesDesktopWindow(QMainWindow):
    sig_telem = Signal(dict)
    sig_alert = Signal(dict)
    sig_image = Signal(QImage)

    def __init__(self, ros_node: RosBridgeWorker) -> None:
        super().__init__()
        self.ros = ros_node
        self.setWindowTitle("Bones Kontrol Paneli — BN-01 (Kale Vadisi)")
        self.resize(1060, 740)
        self.setMinimumSize(940, 620)
        self.setStyleSheet(HD_QSS)

        self.telemetry: dict = {}
        self.routes: dict[str, dict] = self._load_routes()
        self.recording = False
        self._last_rec_pos = (0.0, 0.0)
        self.active_keys: set[int] = set()
        self.held_btn_vec: tuple[float, float, float, float] | None = None
        self._last_mark_seq = 0
        self._last_shot_seq = 0
        self._shot_flash_start = 0.0
        self._shot_flash_until = 0.0
        self._last_telem_ts = 0.0
        self._telem_stale = False

        # Independent cinematic VFX player & Target_Marker arrival state machine
        self.vfx_player = VfxPlayer(
            on_event_logged=lambda rec: self.sig_alert.emit({
                "ts": time.time(),
                "level": "BİLGİ",
                "message": (
                    f"VFX #{rec.event_id} {'tamamlandı' if rec.completed else 'iptal edildi'} "
                    f"({rec.position['x']:.1f}, {rec.position['y']:.1f}, {rec.position['z']:.1f}) · "
                    f"{rec.duration_s:.2f}s · FPS: {rec.baseline_fps or '-'}→{rec.avg_fps_during or '-'}"
                ),
            }),
        )
        self.arrival_ctrl = WaypointArrivalController(
            vfx_player=self.vfx_player,
            send_cmd=self.ros.send_cmd,
            on_state_change=self._on_arrival_state_change,
            on_proximity_stage=self._on_proximity_stage,
            threshold_m=DEFAULT_ARRIVAL_THRESHOLD_M,
        )
        # Standalone gamified hologram range & automatic cinematic event loop
        self.arcade_range = ArcadeRangeController(
            vfx_player=self.vfx_player,
            target_count=4,
        )

        self._build_ui()

        self.sig_telem.connect(self._update_telemetry)
        self.sig_alert.connect(self._append_alert)
        self.sig_image.connect(self._update_camera_frame)
        self._last_hist_key = ""
        self._last_chart_ts = 0.0
        self._last_log_ts = 0.0
        self._telem_log: deque[dict] = deque(maxlen=1800)

        self._teleop_timer = QTimer(self)
        self._teleop_timer.setInterval(100)
        self._teleop_timer.timeout.connect(self._teleop_tick)
        self._teleop_timer.start()

        self._vfx_timer = QTimer(self)
        self._vfx_timer.setInterval(50)
        self._vfx_timer.timeout.connect(self._vfx_tick)
        self._vfx_timer.start()

        self._teleop_keys = {
            Qt.Key_W, Qt.Key_A, Qt.Key_S, Qt.Key_D,
            Qt.Key_Up, Qt.Key_Down, Qt.Key_Left, Qt.Key_Right,
            Qt.Key_Q, Qt.Key_E, Qt.Key_Space, Qt.Key_Shift,
        }
        app = QApplication.instance()
        if app is not None:
            app.installEventFilter(self)

        self._append_alert({"ts": time.time(), "level": "BİLGİ", "message": "Bones Kontrol Paneli hazır — Kale Vadisi"})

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
            ROUTES_PATH.write_text(json.dumps(self.routes, indent=2, ensure_ascii=False), encoding="utf-8")
        except Exception:
            pass

    def _build_ui(self) -> None:
        root = QWidget()
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.setContentsMargins(10, 10, 10, 7)
        outer.setSpacing(7)

        body = QHBoxLayout()
        body.setSpacing(10)
        outer.addLayout(body, 1)

        # ==================== SOL PANEL (Gerçek Bones Portresi + Durum Barları + Hava Haritası)
        self.left_panel = QWidget()
        self.left_panel.setFixedWidth(322)
        left = QVBoxLayout(self.left_panel)
        left.setContentsMargins(0, 0, 0, 0)
        left.setSpacing(6)

        self.lbl_header = QLabel("BN-01 · BONES  |  Kale Vadisi  ·  BEKLEMEDE")
        self.lbl_header.setStyleSheet("color: #e0e5eb; font-size: 11.5px; font-weight: 700;")
        left.addWidget(self.lbl_header)

        unit_row = QHBoxLayout()
        unit_row.setSpacing(8)
        self.portrait = BonesPortraitWidget()
        unit_row.addWidget(self.portrait)

        bars_col = QVBoxLayout()
        bars_col.setSpacing(3)
        self.bar_bat = StatusBarWidget("#b5332f", "Batarya: %100 · 25.2 V")
        self.bar_bat.set_state(100, "Batarya: %100 · 25.2 V", "#3e8249")
        self.bar_link = StatusBarWidget("#2e5eb8", "Bağlantı: %0 · BEKLEMEDE")
        self.bar_gps = StatusBarWidget("#2b7d8f", "GPS: Bekleniyor")
        self.bar_msn = StatusBarWidget("#525861", "Görev: %0 · BOŞTA")
        bars_col.addWidget(self.bar_bat)
        bars_col.addWidget(self.bar_link)
        bars_col.addWidget(self.bar_gps)
        bars_col.addWidget(self.bar_msn)
        unit_row.addLayout(bars_col, 1)
        left.addLayout(unit_row)

        sub_row = QHBoxLayout()
        self.lbl_timer = QLabel("Uçuş: 00:00  ·  Mod: DEVRE DIŞI")
        self.lbl_timer.setStyleSheet("color: #b7bec7; font-size: 10.5px;")
        btn_logs = QPushButton("Kayıtlar")
        btn_logs.setFixedSize(70, 24)
        btn_logs.setStyleSheet("padding: 2px 6px;")
        btn_logs.setFocusPolicy(Qt.NoFocus)
        btn_logs.clicked.connect(lambda: self.tabs.setCurrentIndex(4))
        sub_row.addWidget(self.lbl_timer, 1)
        sub_row.addWidget(btn_logs)
        left.addLayout(sub_row)

        self.minimap = AerialMiniMapWidget()
        self.minimap.route_changed.connect(self._on_route_changed)
        self.minimap.mark_target_changed.connect(self._on_mark_target_selected)
        self.minimap.attack_target_changed.connect(self._on_attack_target_selected)
        left.addWidget(self.minimap, 1)

        chk_row = QHBoxLayout()
        chk_row.setSpacing(10)
        self.chk_show_map = QCheckBox("Harita")
        self.chk_show_map.setChecked(True)
        self.chk_show_map.toggled.connect(self.minimap.setVisible)
        self.chk_stay_safe = QCheckBox("Güvenli Alan")
        self.chk_stay_safe.setChecked(True)
        self.chk_stay_safe.toggled.connect(self._toggle_stay_safe)
        self.chk_topmost = QCheckBox("Üstte Tut")
        self.chk_topmost.toggled.connect(self._toggle_topmost)
        self.chk_audio = QCheckBox("Ses")
        self.chk_audio.setChecked(True)
        self.chk_audio.setToolTip("Kritik ve engel kaçınma uyarılarında hafif sesli bildirim")
        self._last_beep_ts = 0.0
        chk_row.addWidget(self.chk_show_map)
        chk_row.addWidget(self.chk_stay_safe)
        chk_row.addWidget(self.chk_topmost)
        chk_row.addWidget(self.chk_audio)
        chk_row.addStretch(1)
        left.addLayout(chk_row)

        body.addWidget(self.left_panel)

        # ==================== SAĞ PANEL (Sekmeli Türkçe Kontrol Merkezi)
        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_main_tab(), "Ana Kontrol")
        self.tabs.addTab(self._build_routes_tab(), "Rotalar ve Oto")
        self.tabs.addTab(self._build_sensors_tab(), "Kamera ve Sensörler")
        self.tabs.addTab(self._build_charts_tab(), "Grafikler ve Geçmiş")
        self.tabs.addTab(self._build_vfx_tab(), "VFX ve Hedef")
        self.tabs.addTab(self._build_logs_tab(), "Kayıtlar")
        self.tabs.currentChanged.connect(self._on_tab_changed)
        body.addWidget(self.tabs, 1)

        # İnce ayırıcı + alt bilgi çubuğu
        sep = QFrame()
        sep.setFrameShape(QFrame.HLine)
        sep.setStyleSheet("color: #343940;")
        outer.addWidget(sep)

        foot = QHBoxLayout()
        lbl_left = QLabel("Haritaya tıkla: rota çiz  ·  Sağ tık: geri al  ·  W/A/S/D · Q/E · Space/Shift: uçuş")
        lbl_left.setStyleSheet("color: #848b95; font-size: 10px;")
        lbl_right = QLabel("Bones Kontrol Paneli v2.5  |  ROS 2 + Gazebo Sim 10")
        lbl_right.setStyleSheet("color: #aeb5be; font-size: 10px; font-weight: 500;")
        foot.addWidget(lbl_left, 1)
        foot.addWidget(lbl_right)
        outer.addLayout(foot)

    # ---------------- Sekme 1: Ana Kontrol
    def _build_main_tab(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(10, 10, 10, 10)
        lay.setSpacing(9)

        gb_flight = QGroupBox("Uçuş Komutları")
        fg = QGridLayout(gb_flight)
        fg.setSpacing(6)
        btns = [
            ("ARM", lambda: self.ros.send_cmd({"action": "ARM"}), 0, 0),
            ("DISARM", lambda: self.ros.send_cmd({"action": "DISARM"}), 0, 1),
            ("KALKIŞ", lambda: self.ros.send_cmd({"action": "TAKEOFF", "alt": self.spin_alt.value()}), 0, 2),
            ("İNİŞ", lambda: self.ros.send_cmd({"action": "LAND"}), 0, 3),
            ("EVE DÖN (PAD-01)", lambda: self.ros.send_cmd({"action": "RTH"}), 1, 0),
            ("DURAKLAT", self._cmd_pause, 1, 1),
            ("DEVAM ET", self._cmd_resume, 1, 2),
        ]
        for label, fn, r, c in btns:
            b = QPushButton(label)
            b.setMinimumHeight(28)
            b.setFocusPolicy(Qt.NoFocus)
            b.clicked.connect(fn)
            fg.addWidget(b, r, c)
        estop = QPushButton("ACİL DUR")
        estop.setObjectName("estopBtn")
        estop.setMinimumHeight(28)
        estop.setFocusPolicy(Qt.NoFocus)
        estop.clicked.connect(lambda: self.ros.send_cmd({"action": "EMERGENCY_STOP"}))
        fg.addWidget(estop, 1, 3)
        self.btn_auto_main = QPushButton("OTOMATİK MOD (otomatik hareket)")
        self.btn_auto_main.setObjectName("startAutoBtn")
        self.btn_auto_main.setMinimumHeight(34)
        self.btn_auto_main.setFocusPolicy(Qt.NoFocus)
        self.btn_auto_main.clicked.connect(self._toggle_auto_mode)
        fg.addWidget(self.btn_auto_main, 2, 0, 1, 4)
        lay.addWidget(gb_flight)

        gb_mark = QGroupBox("Görsel İşaretleme & Gözlem")
        mg = QGridLayout(gb_mark)
        mg.setSpacing(6)
        self.mark_status = MarkStatusWidget()
        mg.addWidget(self.mark_status, 0, 0, 2, 1)

        mark_right = QVBoxLayout()
        mark_right.setSpacing(6)
        self.btn_mark = QPushButton("GÖRSEL İŞARETLE (BEACON)")
        self.btn_mark.setObjectName("markBtn")
        self.btn_mark.setMinimumHeight(34)
        self.btn_mark.setFocusPolicy(Qt.NoFocus)
        self.btn_mark.clicked.connect(self._mark)
        mark_right.addWidget(self.btn_mark)

        target_row = QHBoxLayout()
        target_row.addWidget(QLabel("Nokta:"))
        self.cmb_target = QComboBox()
        self.cmb_target.addItem("OBS-01 panosu", "obs01")
        self.cmb_target.addItem("Son rota noktası", "last_wp")
        self.cmb_target.addItem("Haritada Shift ile seç", "map")
        self.cmb_target.setFocusPolicy(Qt.NoFocus)
        target_row.addWidget(self.cmb_target, 1)
        mark_right.addLayout(target_row)

        eff_row = QHBoxLayout()
        eff_row.setSpacing(6)
        btn_test_effect = QPushButton("Efekti Test Et")
        btn_test_effect.setMinimumHeight(26)
        btn_test_effect.setFocusPolicy(Qt.NoFocus)
        btn_test_effect.clicked.connect(lambda: self.ros.send_cmd({"action": "TEST_EFFECT"}))
        btn_clear_mark = QPushButton("İşareti Temizle")
        btn_clear_mark.setMinimumHeight(26)
        btn_clear_mark.setFocusPolicy(Qt.NoFocus)
        btn_clear_mark.clicked.connect(lambda: self.ros.send_cmd({"action": "CLEAR_MARK"}))
        eff_row.addWidget(btn_test_effect, 1)
        eff_row.addWidget(btn_clear_mark, 1)
        mark_right.addLayout(eff_row)

        self.lbl_mark = QLabel("İŞARET: HAZIR")
        self.lbl_mark.setStyleSheet(
            "font-family: 'DejaVu Sans Mono', monospace; font-size: 10.5px; "
            "color: #d2f4ef; background-color: #191c1f; border: 1px solid #32605d; "
            "border-radius: 2px; padding: 4px 7px;"
        )
        mark_right.addWidget(self.lbl_mark)
        mg.addLayout(mark_right, 0, 1)

        hint_mun = QLabel(
            "Görsel işaretleme: seçili gözlem noktasında LED ve yarı saydam halka efekti gösterir. "
            "Haritada Shift + sol tık ile işaret noktası seçin (uçuş güvenliği ve navigasyon için)."
        )
        hint_mun.setWordWrap(True)
        hint_mun.setStyleSheet("color: #8f98a3; font-size: 9.5px;")
        mg.addWidget(hint_mun, 1, 0, 1, 2)
        lay.addWidget(gb_mark)

        # ---------------- Mühimmat / Kamikaze paneli
        gb_mun = QGroupBox("Mühimmat & Kamikaze")
        mung = QGridLayout(gb_mun)
        mung.setSpacing(6)
        self.mag = MagazineWidget()
        mung.addWidget(self.mag, 0, 0, 3, 1)

        mun_right = QVBoxLayout()
        mun_right.setSpacing(6)
        self.btn_fire = QPushButton("KURŞUN SIKMA")
        self.btn_fire.setObjectName("fireBtn")
        self.btn_fire.setMinimumHeight(34)
        self.btn_fire.setFocusPolicy(Qt.NoFocus)
        self.btn_fire.clicked.connect(self._fire)
        mun_right.addWidget(self.btn_fire)

        self.btn_reload = QPushButton("DOLDUR / RELOAD")
        self.btn_reload.setMinimumHeight(26)
        self.btn_reload.setFocusPolicy(Qt.NoFocus)
        self.btn_reload.clicked.connect(lambda: self.ros.send_cmd({"action": "RELOAD"}))
        mun_right.addWidget(self.btn_reload)

        self.btn_kamikaze = QPushButton("KAMIKAZE SALDIRI\n(hedefe gidip patlar)")
        self.btn_kamikaze.setObjectName("kamikazeBtn")
        self.btn_kamikaze.setMinimumHeight(40)
        self.btn_kamikaze.setFocusPolicy(Qt.NoFocus)
        self.btn_kamikaze.clicked.connect(self._kamikaze)
        mun_right.addWidget(self.btn_kamikaze)

        self.lbl_kamikaze = QLabel("KAMIKAZE: HAZIR")
        self.lbl_kamikaze.setStyleSheet(
            "font-family: 'DejaVu Sans Mono', monospace; font-size: 10.5px; "
            "color: #ffdedd; background-color: #191c1f; border: 1px solid #5a2a28; "
            "border-radius: 2px; padding: 4px 7px;"
        )
        mun_right.addWidget(self.lbl_kamikaze)
        mung.addLayout(mun_right, 0, 1, 3, 1)

        hint_kam = QLabel(
            "Kurşun sıkma: seçili hedefe mühimmat atar (6 şarjlı, 0.8 sn cooldown, F tuşu). "
            "Kamikaze: seçili hedefe gidip patlar (K tuşu, ≥%20 batarya). Hedef: İşaretleme panelinden "
            "«Nokta:» seçin veya haritada Shift + sol tık."
        )
        hint_kam.setWordWrap(True)
        hint_kam.setStyleSheet("color: #8f98a3; font-size: 9.5px;")
        mung.addWidget(hint_kam, 3, 0, 1, 2)
        lay.addWidget(gb_mun)

        gb_wasd = QGroupBox("Manuel Uçuş (W / A / S / D Butonları veya Klavye)")
        wl = QVBoxLayout(gb_wasd)
        wl.setSpacing(8)
        grid = QGridLayout()
        grid.setSpacing(6)

        def make_hold(text: str, vec: tuple[float, float, float, float]) -> QPushButton:
            b = QPushButton(text)
            b.setMinimumHeight(40)
            b.setFocusPolicy(Qt.NoFocus)
            b.setFont(QFont("Noto Sans", 10, QFont.Bold))
            b.pressed.connect(lambda v=vec: self._start_btn_hold(v))
            b.released.connect(self._stop_btn_hold)
            return b

        grid.addWidget(make_hold("Q  ↺  SOL", (0, 0, 0, 0.7)), 0, 0)
        grid.addWidget(make_hold("W  ↑  İLERİ", (1, 0, 0, 0)), 0, 1)
        grid.addWidget(make_hold("E  ↻  SAĞ", (0, 0, 0, -0.7)), 0, 2)
        grid.addWidget(make_hold("+Z  YÜKSEL", (0, 0, 1, 0)), 0, 3)
        grid.addWidget(make_hold("A  ←  SOL", (0, 1, 0, 0)), 1, 0)
        grid.addWidget(make_hold("S  ↓  GERİ", (-1, 0, 0, 0)), 1, 1)
        grid.addWidget(make_hold("D  →  SAĞ", (0, -1, 0, 0)), 1, 2)
        grid.addWidget(make_hold("-Z  ALÇAL", (0, 0, -1, 0)), 1, 3)
        wl.addLayout(grid)

        spd_row = QHBoxLayout()
        spd_row.addWidget(QLabel("Uçuş Hızı:"))
        self.sld_speed = QSlider(Qt.Horizontal)
        self.sld_speed.setRange(8, 40)
        self.sld_speed.setValue(24)
        self.lbl_speed = QLabel("2.4 m/sn")
        self.lbl_speed.setMinimumWidth(60)
        self.lbl_speed.setStyleSheet("font-family: 'DejaVu Sans Mono', monospace; color: #e2e7ed;")
        self.sld_speed.valueChanged.connect(lambda v: self.lbl_speed.setText(f"{v/10.0:.1f} m/sn"))
        spd_row.addWidget(self.sld_speed, 1)
        spd_row.addWidget(self.lbl_speed)
        wl.addLayout(spd_row)

        hint_fly = QLabel("İpucu: Önce ARM → KALKIŞ (veya Space / +Z YÜKSEL), ardından bu pencere aktifken W/A/S/D kullanın.")
        hint_fly.setWordWrap(True)
        hint_fly.setStyleSheet("color: #8f98a3; font-size: 9.8px;")
        wl.addWidget(hint_fly)
        lay.addWidget(gb_wasd)

        gb_tel = QGroupBox("Anlık Telemetri")
        tg = QGridLayout(gb_tel)
        tg.setHorizontalSpacing(14)
        tg.setVerticalSpacing(6)
        self.lbl_pos = QLabel("KONUM: 0.00, 0.00 m")
        self.lbl_alt = QLabel("İRTİFA: 0.00 m")
        self.lbl_spd = QLabel("HIZ: 0.00 m/sn")
        self.lbl_hdg = QLabel("BAŞ AÇISI: 000°")
        self.lbl_att = QLabel("YATMA/YUNUS: 0.0° / 0.0°")
        self.lbl_gps = QLabel("GPS: Bekleniyor")
        self.lbl_wind = QLabel("RÜZGAR: 0.0 m/sn")
        self.lbl_bat_det = QLabel("AKIM/VOLT: 1.2 A · 25.2 V")
        self.lbl_motors = QLabel("MOTOR RPM: 0 | 0 | 0 | 0")
        for idx, lbl in enumerate([
            self.lbl_pos, self.lbl_alt,
            self.lbl_spd, self.lbl_hdg,
            self.lbl_att, self.lbl_gps,
            self.lbl_wind, self.lbl_bat_det,
        ]):
            lbl.setStyleSheet(
                "font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; "
                "color: #dce1e8; background-color: #191c1f; border: 1px solid #30353c; "
                "border-radius: 2px; padding: 4px 7px;"
            )
            tg.addWidget(lbl, idx // 2, idx % 2)
        self.lbl_motors.setStyleSheet(
            "font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; "
            "color: #dce1e8; background-color: #191c1f; border: 1px solid #30353c; "
            "border-radius: 2px; padding: 4px 7px;"
        )
        tg.addWidget(self.lbl_motors, 4, 0, 1, 2)
        lay.addWidget(gb_tel)
        lay.addStretch(1)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setWidget(w)
        return scroll

    # ---------------- Sekme 2: Rotalar ve Otomatik Mod
    def _build_routes_tab(self) -> QWidget:
        w = QWidget()
        main = QVBoxLayout(w)
        main.setContentsMargins(10, 10, 10, 10)
        main.setSpacing(8)

        top = QHBoxLayout()
        top.setSpacing(9)

        left_col = QVBoxLayout()
        left_col.setSpacing(8)
        gb_save = QGroupBox("Rota Kaydedici")
        sg = QGridLayout(gb_save)
        sg.setSpacing(6)
        sg.addWidget(QLabel("Rota Adı:"), 0, 0)
        self.ed_route_name = QLineEdit()
        self.ed_route_name.setPlaceholderText("ör. devriye_01")
        sg.addWidget(self.ed_route_name, 0, 1)
        self.btn_record = QPushButton("Kayıt Başlat")
        self.btn_record.setCheckable(True)
        self.btn_record.toggled.connect(self._toggle_record)
        sg.addWidget(self.btn_record, 0, 2)

        btn_add_pos = QPushButton("Anlık Konumu Ekle")
        btn_add_pos.clicked.connect(self._add_current_pos)
        sg.addWidget(btn_add_pos, 1, 0, 1, 2)
        btn_save_route = QPushButton("Kaydet")
        btn_save_route.clicked.connect(self._save_current_route)
        sg.addWidget(btn_save_route, 1, 2)

        self.lbl_wp_count = QLabel("0 nokta (haritaya tıkla)")
        self.lbl_wp_count.setStyleSheet("color: #9ea6b0; font-size: 10.5px;")
        sg.addWidget(self.lbl_wp_count, 2, 0, 1, 2)
        btn_clear_route = QPushButton("Temizle")
        btn_clear_route.clicked.connect(self._clear_route)
        sg.addWidget(btn_clear_route, 2, 2)
        left_col.addWidget(gb_save)

        gb_auto = QGroupBox("Otomatik Mod Ayarları")
        al = QVBoxLayout(gb_auto)
        al.setSpacing(7)
        self.rb_drawn = QRadioButton("Çizilen / seçilen rotayı takip et")
        self.rb_patrol = QRadioButton("Tüm işaret noktalarını gez (MARK-01..04)")
        self.rb_obs = QRadioButton("OBS-01 panosunu incele ve dön")
        self.rb_drawn.setChecked(True)
        grp = QButtonGroup(self)
        for rb in (self.rb_drawn, self.rb_patrol, self.rb_obs):
            grp.addButton(rb)
            al.addWidget(rb)

        params = QHBoxLayout()
        params.addWidget(QLabel("İrtifa (m):"))
        self.spin_alt = QDoubleSpinBox()
        self.spin_alt.setRange(2.0, 18.0)
        self.spin_alt.setValue(4.2)
        self.spin_alt.setSingleStep(0.5)
        self.spin_alt.valueChanged.connect(lambda v: setattr(self.minimap, "default_alt", v))
        params.addWidget(self.spin_alt)
        params.addSpacing(6)
        params.addWidget(QLabel("Bekleme (sn):"))
        self.spin_dwell = QDoubleSpinBox()
        self.spin_dwell.setRange(1.5, 15.0)
        self.spin_dwell.setValue(4.0)
        self.spin_dwell.setSingleStep(0.5)
        params.addWidget(self.spin_dwell)
        params.addSpacing(6)
        params.addWidget(QLabel("Tur:"))
        self.spin_loops = QSpinBox()
        self.spin_loops.setRange(0, 20)
        self.spin_loops.setValue(1)
        self.spin_loops.setSpecialValueText("∞")
        self.spin_loops.setToolTip("0 = Durdurulana veya düşük bataryaya kadar sürekli tur")
        params.addWidget(self.spin_loops)
        al.addLayout(params)

        opts = QHBoxLayout()
        self.chk_auto_mark = QCheckBox("Otomatik İşaretle")
        self.chk_auto_mark.setChecked(True)
        self.chk_auto_rth = QCheckBox("Otomatik Eve Dön")
        self.chk_auto_rth.setChecked(True)
        opts.addWidget(self.chk_auto_mark)
        opts.addWidget(self.chk_auto_rth)
        opts.addStretch(1)
        al.addLayout(opts)
        left_col.addWidget(gb_auto)

        top.addLayout(left_col, 3)

        right_col = QVBoxLayout()
        right_col.setSpacing(6)
        self.tbl_routes = QTableWidget(0, 2)
        self.tbl_routes.setHorizontalHeaderLabels(["Rota", "Harita"])
        self.tbl_routes.setAlternatingRowColors(True)
        self.tbl_routes.setSelectionBehavior(QTableWidget.SelectRows)
        self.tbl_routes.setEditTriggers(QTableWidget.NoEditTriggers)
        self.tbl_routes.verticalHeader().setVisible(False)
        self.tbl_routes.horizontalHeader().setSectionResizeMode(0, QHeaderView.Stretch)
        self.tbl_routes.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeToContents)
        self.tbl_routes.doubleClicked.connect(self._load_selected_route)
        right_col.addWidget(self.tbl_routes, 1)

        rbtns = QHBoxLayout()
        btn_load = QPushButton("Yükle")
        btn_load.clicked.connect(self._load_selected_route)
        btn_del = QPushButton("Sil")
        btn_del.clicked.connect(self._delete_selected_route)
        rbtns.addWidget(btn_load)
        rbtns.addWidget(btn_del)
        right_col.addLayout(rbtns)

        hint = QLabel("Çift tıkla → rotayı haritaya yükle")
        hint.setStyleSheet("color: #848b95; font-size: 10px;")
        right_col.addWidget(hint)
        top.addLayout(right_col, 2)

        main.addLayout(top, 1)

        action_row = QHBoxLayout()
        action_row.setSpacing(8)
        self.btn_start_auto = QPushButton("Otomatik Modu Başlat")
        self.btn_start_auto.setObjectName("startAutoBtn")
        self.btn_start_auto.clicked.connect(self._start_auto_mode)
        btn_abort = QPushButton("İptal / İn")
        btn_abort.setObjectName("abortBtn")
        btn_abort.setFixedWidth(130)
        btn_abort.clicked.connect(lambda: self.ros.send_mission({"action": "ABORT"}))
        action_row.addWidget(self.btn_start_auto, 1)
        action_row.addWidget(btn_abort)
        main.addLayout(action_row)

        self._refresh_routes_table()
        return w

    # ---------------- Sekme 3: Canlı Kamera (FPV / Gimbal) ve Sensörler
    def _build_sensors_tab(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(10, 10, 10, 10)
        lay.setSpacing(8)

        top = QHBoxLayout()
        top.addWidget(QLabel("Kamera Kaynağı:"))
        self.cmb_cam = QComboBox()
        self.cmb_cam.addItem("FPV (Burun Kamerası)", "/bones/front_camera/image")
        self.cmb_cam.addItem("Gimbal (Alt Gözlem)", "/bones/gimbal_camera/image")
        self.cmb_cam.addItem("Genel Bakış (Kale)", "/bones/cam_overview/image")
        self.cmb_cam.addItem("PAD-01 Yakın Plan", "/bones/cam_pad_closeup/image")
        self.cmb_cam.setFocusPolicy(Qt.NoFocus)
        self.cmb_cam.currentIndexChanged.connect(self._on_cam_changed)
        top.addWidget(self.cmb_cam, 1)
        self.chk_detect = QCheckBox("Nesne Algılama")
        self.chk_detect.setChecked(True)
        self.chk_detect.setToolTip("OpenCV ile DÜŞMAN, OBS-01, PAD-H ve MARK tespiti (kırmızı kutu)")
        self.chk_detect.toggled.connect(lambda c: setattr(self.cam_hud, "detect_enabled", c))
        top.addWidget(self.chk_detect)
        self.btn_track_obs = QPushButton("OBS-01 Takip Et")
        self.btn_track_obs.setCheckable(True)
        self.btn_track_obs.setFocusPolicy(Qt.NoFocus)
        self.btn_track_obs.setToolTip("OpenCV ile tespit edilen OBS-01 panosunu ortalayıp ~3.5 m mesafede tutar")
        self.btn_track_obs.toggled.connect(self._toggle_visual_servoing)
        top.addWidget(self.btn_track_obs)
        btn_snap = QPushButton("Fotoğraf Kaydet")
        btn_snap.setFocusPolicy(Qt.NoFocus)
        btn_snap.clicked.connect(self._save_snapshot)
        top.addWidget(btn_snap)
        lay.addLayout(top)

        gmb_row = QHBoxLayout()
        gmb_row.addWidget(QLabel("Gimbal Eğim:"))
        self.sld_gimbal = QSlider(Qt.Horizontal)
        self.sld_gimbal.setRange(-30, 60)
        self.sld_gimbal.setValue(0)
        self.sld_gimbal.setFocusPolicy(Qt.NoFocus)
        self.lbl_gimbal = QLabel("0°")
        self.lbl_gimbal.setMinimumWidth(34)
        self.lbl_gimbal.setStyleSheet("font-family: 'DejaVu Sans Mono', monospace; color: #dce1e8;")
        self.sld_gimbal.valueChanged.connect(self._on_gimbal_changed)
        btn_gmb_reset = QPushButton("Sıfırla")
        btn_gmb_reset.setFixedSize(62, 22)
        btn_gmb_reset.setStyleSheet("padding: 1px 4px;")
        btn_gmb_reset.setFocusPolicy(Qt.NoFocus)
        btn_gmb_reset.clicked.connect(lambda: self.sld_gimbal.setValue(0))
        self.chk_gimbal_auto = QCheckBox("Oto-Kadraj")
        self.chk_gimbal_auto.setFocusPolicy(Qt.NoFocus)
        self.chk_gimbal_auto.setToolTip("Gimbal kamerasında tespit edilen nesneyi dikeyde ortalar")
        gmb_row.addWidget(self.sld_gimbal, 1)
        gmb_row.addWidget(self.lbl_gimbal)
        gmb_row.addWidget(btn_gmb_reset)
        gmb_row.addWidget(self.chk_gimbal_auto)
        lay.addLayout(gmb_row)

        self.cam_hud = CameraHudWidget()
        lay.addWidget(self.cam_hud, 1)

        # Compact Hologram Range / Auto-Demo strip right below the live HUD
        arc_strip = QHBoxLayout()
        arc_strip.setSpacing(6)
        arc_strip.addWidget(QLabel("Poligon Mod:"))
        self.cmb_hud_mode = QComboBox()
        self.cmb_hud_mode.addItem("Manuel", MODE_MANUAL)
        self.cmb_hud_mode.addItem("Otomatik", MODE_AUTO)
        self.cmb_hud_mode.setFixedWidth(96)
        self.cmb_hud_mode.setFocusPolicy(Qt.NoFocus)
        self.cmb_hud_mode.currentIndexChanged.connect(
            lambda: self._set_arcade_mode(str(self.cmb_hud_mode.currentData() or MODE_MANUAL))
        )
        arc_strip.addWidget(self.cmb_hud_mode)

        self.btn_hud_auto = QPushButton("Otomatik Başlat")
        self.btn_hud_auto.setObjectName("startAutoBtn")
        self.btn_hud_auto.setFixedHeight(26)
        self.btn_hud_auto.setFocusPolicy(Qt.NoFocus)
        self.btn_hud_auto.clicked.connect(self._toggle_arcade_auto)
        arc_strip.addWidget(self.btn_hud_auto)

        arc_strip.addWidget(QLabel("Hedef:"))
        self.spn_hud_targets = QSpinBox()
        self.spn_hud_targets.setRange(1, len(HOLOGRAM_SLOTS))
        self.spn_hud_targets.setValue(4)
        self.spn_hud_targets.setFixedWidth(48)
        self.spn_hud_targets.setFocusPolicy(Qt.StrongFocus)
        self.spn_hud_targets.valueChanged.connect(self._on_arcade_count_changed)
        arc_strip.addWidget(self.spn_hud_targets)

        btn_hud_fire = QPushButton("Sanal Ateşleme")
        btn_hud_fire.setFixedHeight(26)
        btn_hud_fire.setFocusPolicy(Qt.NoFocus)
        btn_hud_fire.clicked.connect(self._arcade_fire_demo)
        arc_strip.addWidget(btn_hud_fire)

        btn_hud_kam = QPushButton("Sinematik Olay")
        btn_hud_kam.setFixedHeight(26)
        btn_hud_kam.setFocusPolicy(Qt.NoFocus)
        btn_hud_kam.clicked.connect(self._arcade_kamikaze_demo)
        arc_strip.addWidget(btn_hud_kam)
        arc_strip.addStretch(1)
        lay.addLayout(arc_strip)

        gb_sens = QGroupBox("Anlık Sensör Verileri (Gazebo IMU · GPS · Barometre · Mesafe)")
        sg = QGridLayout(gb_sens)
        sg.setHorizontalSpacing(10)
        sg.setVerticalSpacing(5)
        self.lbl_imu_acc = QLabel("İVMEÖLÇER (m/sn²): 0.00 | 0.00 | 9.81")
        self.lbl_imu_gyro = QLabel("JİROSKOP (rad/sn): 0.000 | 0.000 | 0.000")
        self.lbl_gps_coord = QLabel("GPS KONUM: 39.933400, 32.859700")
        self.lbl_baro = QLabel("BAROMETRE: 910.2 hPa · 900.0 m MSL")
        self.lbl_mag = QLabel("PUSULA: 000.0° · RÜZGAR: 0.0 m/sn")
        self.lbl_obs = QLabel("ENGEL MESAFE: >15.0 m (GÜVENLİ)")
        for idx, lbl in enumerate([
            self.lbl_imu_acc, self.lbl_imu_gyro,
            self.lbl_gps_coord, self.lbl_baro,
            self.lbl_mag, self.lbl_obs,
        ]):
            lbl.setStyleSheet(
                "font-family: 'DejaVu Sans Mono', monospace; font-size: 10.5px; "
                "color: #dce1e8; background-color: #191c1f; border: 1px solid #30353c; "
                "border-radius: 2px; padding: 4px 7px;"
            )
            sg.addWidget(lbl, idx // 2, idx % 2)
        lay.addWidget(gb_sens)
        return w

    def _on_tab_changed(self, index: int) -> None:
        if index == 2:  # Kamera ve Sensörler (lazy subscribe)
            topic = self.cmb_cam.currentData()
            self.ros.set_camera_topic(topic)
        else:
            if getattr(self, "btn_track_obs", None) and self.btn_track_obs.isChecked():
                self.btn_track_obs.setChecked(False)
            self.ros.set_camera_topic(None)

    def _toggle_visual_servoing(self, active: bool) -> None:
        self.cam_hud.tracking_active = active
        self.btn_track_obs.setText("Takibi Durdur" if active else "OBS-01 Takip Et")
        self._last_det_ts = time.monotonic() if active else 0.0
        if active:
            self.chk_detect.setChecked(True)
            self.cmb_cam.setCurrentIndex(0)  # FPV Burun kamerası
            self._append_alert({"ts": time.time(), "level": "BİLGİ", "message": "Görsel takip (IBVS) başlatıldı — OBS-01 ortalanıyor (~3.5 m mesafe)"})
        else:
            self.ros.send_manual(0.0, 0.0, 0.0, 0.0)
            self._append_alert({"ts": time.time(), "level": "BİLGİ", "message": "Görsel takip durduruldu"})
        self.cam_hud.update()

    def _on_cam_changed(self) -> None:
        self.cam_hud.set_camera_label(self.cmb_cam.currentText())
        if self.tabs.currentIndex() == 2:
            self.ros.set_camera_topic(self.cmb_cam.currentData())

    def _update_camera_frame(self, qimg: QImage) -> None:
        self.vfx_player.record_frame()
        self.cam_hud.set_frame(qimg)
        enemies = [d for d in self.cam_hud._detections if d.label == "DÜŞMAN"]
        self.minimap.enemy_alert_active = bool(enemies)
        if enemies:
            now = time.monotonic()
            if (now - getattr(self, "_last_enemy_alert_ts", 0.0)) > 4.0:
                self._last_enemy_alert_ts = now
                self._append_alert({
                    "ts": time.time(),
                    "level": "UYARI",
                    "message": f"Düşman algılandı! Kamerada {len(enemies)} asker tespit edildi.",
                })
        # Optional gimbal auto-framing on detected landmark (OBS-01 > PAD-H > MARK)
        if getattr(self, "chk_gimbal_auto", None) and self.chk_gimbal_auto.isChecked() and self.cam_hud._detections:
            det = self.cam_hud._detections[0]
            _, fh = self.cam_hud._frame_size
            _, cy_px = det.center_px
            ey = (cy_px / max(1.0, float(fh))) - 0.50
            if abs(ey) > 0.06:
                step_deg = int(round(max(-4.0, min(4.0, ey * 14.0))))
                if step_deg != 0:
                    new_deg = max(-30, min(60, self.sld_gimbal.value() + step_deg))
                    self.sld_gimbal.setValue(new_deg)

        if not getattr(self, "btn_track_obs", None) or not self.btn_track_obs.isChecked():
            return
        # Image-Based Visual Servoing (safe observation standoff ~3.5 m)
        box = self.cam_hud._det_box
        now = time.monotonic()
        if box is None:
            if (now - getattr(self, "_last_det_ts", 0.0)) > 1.6:
                self.ros.send_manual(0.0, 0.0, 0.0, 0.0)
            return
        self._last_det_ts = now
        bx, by, bw, bh, _conf = box
        fw, fh = self.cam_hud._frame_size
        cx = (bx + bw * 0.5) / max(1.0, float(fw))
        cy = (by + bh * 0.5) / max(1.0, float(fh))
        size_ratio = bw / max(1.0, float(fw))

        ex = cx - 0.50  # + = target on right -> yaw right (negative wz in ENU)
        ey = cy - 0.48  # + = target lower -> descend slightly
        es = 0.24 - size_ratio  # + = too far -> move gently forward

        wz = max(-0.65, min(0.65, -ex * 1.15)) if abs(ex) > 0.04 else 0.0
        vz = max(-0.45, min(0.45, -ey * 0.85)) if abs(ey) > 0.06 else 0.0
        vx = max(-0.85, min(1.45, es * 4.2)) if abs(es) > 0.025 else 0.0
        self.ros.send_manual(vx, 0.0, vz, wz)

    def _save_snapshot(self) -> None:
        fp = self.cam_hud.save_snapshot()
        if fp is not None:
            self._append_alert({"ts": time.time(), "level": "BİLGİ", "message": f"Görüntü kaydedildi: {fp}"})
        else:
            self._append_alert({"ts": time.time(), "level": "UYARI", "message": "Henüz kaydedilecek kamera karesi yok"})

    # ---------------- Sekme 4: Canlı Telemetri Grafikleri & Görev Geçmişi
    def _build_charts_tab(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(10, 10, 10, 10)
        lay.setSpacing(8)

        gb_g = QGroupBox("Canlı Telemetri Grafikleri")
        gg = QGridLayout(gb_g)
        gg.setSpacing(7)
        self.ch_alt = LiveChartWidget("İrtifa (AGL)", "m", "#5fa8dc", 0.0, 8.0)
        self.ch_spd = LiveChartWidget("Yer Hızı", "m/sn", "#4cb896", 0.0, 5.0)
        self.ch_bat = LiveChartWidget("Batarya", "%", "#d9a441", 0.0, 100.0)
        self.ch_rpm = LiveChartWidget("Ortalama Motor RPM", "RPM", "#cf6a58", 0.0, 8000.0)
        gg.addWidget(self.ch_alt, 0, 0)
        gg.addWidget(self.ch_spd, 0, 1)
        gg.addWidget(self.ch_bat, 1, 0)
        gg.addWidget(self.ch_rpm, 1, 1)
        lay.addWidget(gb_g, 5)

        gb_h = QGroupBox("Görev Geçmişi")
        hl = QVBoxLayout(gb_h)
        hl.setContentsMargins(6, 12, 6, 6)
        hl.setSpacing(4)
        self.tbl_history = QTableWidget(0, 6)
        self.tbl_history.setHorizontalHeaderLabels(["Görev", "Durum", "Süre", "Nokta", "İşaret", "Saat"])
        self.tbl_history.setAlternatingRowColors(True)
        self.tbl_history.setEditTriggers(QTableWidget.NoEditTriggers)
        self.tbl_history.setSelectionBehavior(QTableWidget.SelectRows)
        self.tbl_history.verticalHeader().setVisible(False)
        self.tbl_history.horizontalHeader().setSectionResizeMode(0, QHeaderView.Stretch)
        for col in range(1, 6):
            self.tbl_history.horizontalHeader().setSectionResizeMode(col, QHeaderView.ResizeToContents)
        hl.addWidget(self.tbl_history, 1)
        exp_row = QHBoxLayout()
        btn_csv = QPushButton("CSV Dışa Aktar")
        btn_csv.setFixedSize(125, 24)
        btn_csv.setStyleSheet("padding: 2px 6px;")
        btn_csv.clicked.connect(lambda: self._export_telemetry("csv"))
        btn_json = QPushButton("JSON Dışa Aktar")
        btn_json.setFixedSize(120, 24)
        btn_json.setStyleSheet("padding: 2px 6px;")
        btn_json.clicked.connect(lambda: self._export_telemetry("json"))
        btn_html = QPushButton("HTML Rapor")
        btn_html.setFixedSize(105, 24)
        btn_html.setStyleSheet("padding: 2px 6px;")
        btn_html.clicked.connect(self._export_html_report)
        btn_clr_ch = QPushButton("Grafikleri Sıfırla")
        btn_clr_ch.setFixedSize(120, 24)
        btn_clr_ch.setStyleSheet("padding: 2px 6px;")
        btn_clr_ch.clicked.connect(self._clear_charts)
        exp_row.addWidget(btn_csv)
        exp_row.addWidget(btn_json)
        exp_row.addWidget(btn_html)
        exp_row.addStretch(1)
        exp_row.addWidget(btn_clr_ch)
        hl.addLayout(exp_row)
        lay.addWidget(gb_h, 4)
        return w

    def _clear_charts(self) -> None:
        for ch in (self.ch_alt, self.ch_spd, self.ch_bat, self.ch_rpm):
            ch.clear()
        self._telem_log.clear()

    def _export_telemetry(self, fmt: str) -> None:
        if not self._telem_log:
            self._append_alert({"ts": time.time(), "level": "UYARI", "message": "Dışa aktarılacak telemetri kaydı yok"})
            return
        EXPORT_DIR.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        fp = EXPORT_DIR / f"bones_telemetry_{stamp}.{fmt}"
        rows = list(self._telem_log)
        if fmt == "json":
            fp.write_text(json.dumps(rows, indent=2, ensure_ascii=False), encoding="utf-8")
        else:
            with fp.open("w", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
                writer.writeheader()
                writer.writerows(rows)
        self._append_alert({"ts": time.time(), "level": "BİLGİ", "message": f"Telemetri dışa aktarıldı ({len(rows)} satır): {fp}"})

    def _on_gimbal_changed(self, deg: int) -> None:
        self.lbl_gimbal.setText(f"{deg:+d}°" if deg else "0°")
        self.ros.send_gimbal_pitch(math.radians(float(deg)))

    def _export_html_report(self) -> None:
        REPORT_DIR.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        fp = REPORT_DIR / f"bones_rapor_{stamp}.html"
        rows = list(self._telem_log)
        max_alt = max((float(r.get("alt_agl", 0)) for r in rows), default=0.0)
        max_spd = max((float(r.get("speed", 0)) for r in rows), default=0.0)
        min_bat = min((float(r.get("bat_pct", 100)) for r in rows), default=100.0)
        avoid_cnt = sum(1 for r in rows if r.get("avoid"))

        # Inline SVG altitude curve
        def _svg_poly(vals: list[float], ymin: float, ymax: float) -> str:
            if len(vals) < 2:
                return ""
            span = max(0.5, ymax - ymin)
            return " ".join(
                f"{10 + (i / max(1, len(vals) - 1)) * 580:.1f},{108 - ((v - ymin) / span) * 94:.1f}"
                for i, v in enumerate(vals)
            )

        alt_vals = [float(r.get("alt_agl", 0.0)) for r in rows]
        wind_vals = [float(r.get("wind", 0.0)) for r in rows]
        max_wind = max(wind_vals, default=0.0)
        svg_pts = _svg_poly(alt_vals, 0.0, max(5.0, max_alt * 1.15))
        wind_pts = _svg_poly(wind_vals, 0.0, max(3.5, max_wind * 1.25))

        # Inline SVG flight path map (courtyard + PAD-01/02 + OBS-01 + trail + avoidance points)
        def _mxy(wx: float, wy: float) -> tuple[float, float]:
            return (15.0 + ((wx + 36.0) / 72.0) * 570.0, 205.0 - ((wy + 24.0) / 56.0) * 190.0)

        c0x, c0y = _mxy(-32, 29)
        c1x, c1y = _mxy(31, -18)
        p1x, p1y = _mxy(0, 0)
        p2x, p2y = _mxy(14.5, -9.5)
        ox, oy = _mxy(18.5, 2.5)
        trail_pts = " ".join(f"{_mxy(float(r.get('x', 0)), float(r.get('y', 0)))[0]:.1f},{_mxy(float(r.get('x', 0)), float(r.get('y', 0)))[1]:.1f}" for r in rows)
        avoid_dots = "".join(
            f"<circle cx='{_mxy(float(r.get('x', 0)), float(r.get('y', 0)))[0]:.1f}' cy='{_mxy(float(r.get('x', 0)), float(r.get('y', 0)))[1]:.1f}' r='3.5' fill='#e05650'/>"
            for r in rows if r.get("avoid")
        )
        map_svg = (
            f"<rect x='{c0x:.1f}' y='{c0y:.1f}' width='{c1x-c0x:.1f}' height='{c1y-c0y:.1f}' fill='#3b352c' stroke='#665d4e'/>"
            f"<circle cx='{p1x:.1f}' cy='{p1y:.1f}' r='9' fill='none' stroke='#d4af4f' stroke-width='2'/>"
            f"<text x='{p1x:.1f}' y='{p1y+4:.1f}' fill='#f0e5c0' font-size='9' text-anchor='middle'>H1</text>"
            f"<circle cx='{p2x:.1f}' cy='{p2y:.1f}' r='9' fill='none' stroke='#d4af4f' stroke-width='2'/>"
            f"<text x='{p2x:.1f}' y='{p2y+4:.1f}' fill='#f0e5c0' font-size='9' text-anchor='middle'>H2</text>"
            f"<rect x='{ox-4:.1f}' y='{oy-8:.1f}' width='8' height='16' fill='#d9534f'/>"
            f"<polyline fill='none' stroke='#5ad1ea' stroke-width='2.2' points='{trail_pts}'/>{avoid_dots}"
        )

        # Motor RPM balance readout across all 4 motors
        cur_rpms = [float(x) for x in (self.telemetry.get("motors_rpm") or [0, 0, 0, 0])[:4]]
        rpm_avg = sum(cur_rpms) / max(1, len(cur_rpms))
        rpm_spread = (max(cur_rpms) - min(cur_rpms)) if cur_rpms else 0.0
        rpm_bars = "".join(
            f"<div class='mbar'><span>M{i+1}</span><div class='track'><div style='width:{min(100, int(r/90))}%'></div></div><b>{int(r)}</b></div>"
            for i, r in enumerate(cur_rpms)
        )

        hist = (self.telemetry.get("mission") or {}).get("history", []) or []
        hist_rows = "".join(
            f"<tr><td>{html.escape(str(h.get('name', '')))}</td>"
            f"<td>{html.escape(MISSION_TR.get(str(h.get('status', '')), str(h.get('status', ''))))}</td>"
            f"<td>{float(h.get('duration_s', 0)):.0f} sn</td>"
            f"<td>{int(h.get('waypoints', 0))}</td><td>{int(h.get('marked', 0))}</td></tr>"
            for h in hist
        ) or "<tr><td colspan='5'>Kayıtlı görev yok.</td></tr>"

        snaps_html = ""
        if SNAPSHOT_DIR.exists():
            snaps = sorted(SNAPSHOT_DIR.glob("*.png"), reverse=True)[:4]
            cards = []
            for sp in snaps:
                b64 = base64.b64encode(sp.read_bytes()).decode("ascii")
                cards.append(f"<figure><img src='data:image/png;base64,{b64}' alt='{html.escape(sp.name)}'/><figcaption>{html.escape(sp.name)}</figcaption></figure>")
            if cards:
                snaps_html = "<h2>Son Kamera Kayıtları</h2><div class='snaps'>" + "".join(cards) + "</div>"

        doc = f"""<!doctype html><html lang='tr'><head><meta charset='utf-8'/>
<title>Bones Görev Raporu — {stamp}</title>
<style>
body{{background:#1c1e21;color:#dde2e8;font-family:'Noto Sans',Arial,sans-serif;max-width:880px;margin:24px auto;padding:0 18px}}
h1,h2{{border-bottom:1px solid #3c424a;padding-bottom:6px;color:#f0f3f6}}
.grid{{display:grid;grid-template-columns:repeat(4,1fr);gap:10px;margin:14px 0}}
.card{{background:#25282c;border:1px solid #3c424a;border-radius:4px;padding:10px 12px}}
.card span{{display:block;font-size:11px;color:#9ba3ae}}
.card strong{{font-size:20px;color:#eef2f6}}
table{{width:100%;border-collapse:collapse;background:#25282c;border:1px solid #3c424a}}
th,td{{padding:7px 9px;border-bottom:1px solid #32373e;text-align:left;font-size:13px}}
th{{background:#2d3137}}
svg{{width:100%;background:#16181a;border:1px solid #3c424a;border-radius:4px}}
.two{{display:grid;grid-template-columns:1fr 1fr;gap:12px}}
.mbar{{display:grid;grid-template-columns:30px 1fr 52px;gap:8px;align-items:center;margin:6px 0;font-size:12px}}
.track{{background:#16181a;border:1px solid #3c424a;height:12px;border-radius:2px}}
.track div{{background:#4f8fb8;height:100%}}
.snaps{{display:grid;grid-template-columns:repeat(2,1fr);gap:10px}}
figure{{margin:0;background:#25282c;border:1px solid #3c424a;padding:6px;border-radius:4px}}
img{{width:100%;border-radius:2px}}figcaption{{font-size:11px;color:#9ea6b0;margin-top:4px}}
</style></head><body>
<h1>BONES (BN-01) — Uçuş ve Görev Raporu</h1>
<p>Tarih: {time.strftime('%Y-%m-%d %H:%M:%S')} · Harita: Kale Vadisi · Örnek Sayısı: {len(rows)}</p>
<div class='grid'>
  <div class='card'><span>Maks. İrtifa</span><strong>{max_alt:.1f} m</strong></div>
  <div class='card'><span>Maks. Yer Hızı</span><strong>{max_spd:.1f} m/sn</strong></div>
  <div class='card'><span>Maks. Rüzgar</span><strong>{max_wind:.1f} m/sn</strong></div>
  <div class='card'><span>Min. Batarya / Kaçınma</span><strong>%{min_bat:.0f} · {avoid_cnt}</strong></div>
</div>
<div class='two'>
  <div><h2>İrtifa Profili (AGL)</h2><svg viewBox='0 0 600 120'><polyline fill='none' stroke='#5fa8dc' stroke-width='2' points='{svg_pts}'/></svg></div>
  <div><h2>Rüzgar Profili (m/sn)</h2><svg viewBox='0 0 600 120'><polyline fill='none' stroke='#e0a645' stroke-width='2' points='{wind_pts}'/></svg></div>
</div>
<h2>Harita Uçuş İzi (Kale Vadisi)</h2>
<svg viewBox='0 0 600 220'>{map_svg}</svg>
<h2>Motor RPM Dengesi (Ort. {rpm_avg:.0f} RPM · Fark: {rpm_spread:.0f} RPM)</h2>
<div class='card'>{rpm_bars}</div>
<h2>Görev Geçmişi</h2>
<table><thead><tr><th>Görev</th><th>Durum</th><th>Süre</th><th>Nokta</th><th>İşaret</th></tr></thead><tbody>{hist_rows}</tbody></table>
{snaps_html}
</body></html>"""
        fp.write_text(doc, encoding="utf-8")
        self._append_alert({"ts": time.time(), "level": "BİLGİ", "message": f"HTML görev raporu oluşturuldu: {fp}"})

    # ---------------- Sekme 5: Bağımsız VFX, Hologram Poligon ve Target_Marker Durum Makinesi
    def _build_vfx_tab(self) -> QWidget:
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(10, 10, 10, 10)
        lay.setSpacing(10)

        # ---- Oyunlaştırılmış Hologram Poligon & Otomatik Sinematik Döngü
        gb_arc = QGroupBox("Hologram Poligon & Otomatik Sinematik Döngü (Sanal VFX)")
        ag = QGridLayout(gb_arc)
        ag.setSpacing(7)

        mode_row = QHBoxLayout()
        mode_row.addWidget(QLabel("Çalışma Modu:"))
        self.rb_arc_manual = QRadioButton("Manuel")
        self.rb_arc_auto = QRadioButton("Otomatik")
        self.rb_arc_manual.setChecked(True)
        self.rb_arc_manual.setFocusPolicy(Qt.NoFocus)
        self.rb_arc_auto.setFocusPolicy(Qt.NoFocus)
        grp_arc = QButtonGroup(gb_arc)
        grp_arc.addButton(self.rb_arc_manual)
        grp_arc.addButton(self.rb_arc_auto)
        self.rb_arc_manual.toggled.connect(lambda c: c and self._set_arcade_mode(MODE_MANUAL))
        self.rb_arc_auto.toggled.connect(lambda c: c and self._set_arcade_mode(MODE_AUTO))
        mode_row.addWidget(self.rb_arc_manual)
        mode_row.addWidget(self.rb_arc_auto)
        mode_row.addSpacing(12)
        mode_row.addWidget(QLabel("Hedef Sayısı:"))
        self.spn_arc_targets = QSpinBox()
        self.spn_arc_targets.setRange(1, len(HOLOGRAM_SLOTS))
        self.spn_arc_targets.setValue(4)
        self.spn_arc_targets.setFixedWidth(56)
        self.spn_arc_targets.setFocusPolicy(Qt.StrongFocus)
        self.spn_arc_targets.valueChanged.connect(self._on_arcade_count_changed)
        mode_row.addWidget(self.spn_arc_targets)
        mode_row.addStretch(1)
        ag.addLayout(mode_row, 0, 0, 1, 3)

        self.btn_arc_auto = QPushButton("Otomatik Başlat")
        self.btn_arc_auto.setObjectName("startAutoBtn")
        self.btn_arc_auto.setMinimumHeight(32)
        self.btn_arc_auto.setFocusPolicy(Qt.NoFocus)
        self.btn_arc_auto.clicked.connect(self._toggle_arcade_auto)

        btn_arc_fire = QPushButton("Sanal Ateşleme (Demo)")
        btn_arc_fire.setMinimumHeight(32)
        btn_arc_fire.setFocusPolicy(Qt.NoFocus)
        btn_arc_fire.clicked.connect(self._arcade_fire_demo)

        btn_arc_kam = QPushButton("Sinematik Olay (Kamikaze VFX)")
        btn_arc_kam.setMinimumHeight(32)
        btn_arc_kam.setFocusPolicy(Qt.NoFocus)
        btn_arc_kam.clicked.connect(self._arcade_kamikaze_demo)

        ag.addWidget(self.btn_arc_auto, 1, 0)
        ag.addWidget(btn_arc_fire, 1, 1)
        ag.addWidget(btn_arc_kam, 1, 2)

        btn_arc_spawn = QPushButton("Hedefleri Yenile")
        btn_arc_spawn.setMinimumHeight(26)
        btn_arc_spawn.setFocusPolicy(Qt.NoFocus)
        btn_arc_spawn.clicked.connect(lambda: self.arcade_range.spawn_targets())
        btn_arc_reset = QPushButton("Poligonu Sıfırla")
        btn_arc_reset.setMinimumHeight(26)
        btn_arc_reset.setFocusPolicy(Qt.NoFocus)
        btn_arc_reset.clicked.connect(self._arcade_reset)
        ag.addWidget(btn_arc_spawn, 2, 0)
        ag.addWidget(btn_arc_reset, 2, 1, 1, 2)

        self.lbl_arc_status = QLabel("DURUM: HAZIR  ·  Hedef: 0/4  ·  Dalga: 1  ·  Havuz FX: 0")
        self.lbl_arc_score = QLabel("SKOR: 0  ·  EN YÜKSEK: 0  ·  KOMBO: x0  ·  Kamikaze'ye: 5 isabet")
        for idx, lbl in enumerate((self.lbl_arc_status, self.lbl_arc_score)):
            lbl.setWordWrap(True)
            lbl.setStyleSheet(
                "font-family: 'DejaVu Sans Mono', monospace; font-size: 10.5px; "
                "color: #f5dfb0; background-color: #191c1f; border: 1px solid #3c3a30; "
                "border-radius: 2px; padding: 4px 7px;"
            )
            ag.addWidget(lbl, 3 + idx, 0, 1, 3)

        arc_hint = QLabel(
            "Uçuş kontrolcüsü, PID, EKF ve OpenCV tespitlerinden tamamen bağımsızdır. "
            "Otomatik modda hologram hedefler oluşturulur, sistem sırayla hedef seçer, "
            "sanal iz/kıvılcım/duman/ses ve skor animasyonu oynatır; hedefler parçalanıp yenilenir. "
            "Her 5 isabette otomatik sinematik KAMIKAZE olayı ve yeniden doğuş ekranı tetiklenir."
        )
        arc_hint.setWordWrap(True)
        arc_hint.setStyleSheet("color: #8f98a3; font-size: 9.6px;")
        ag.addWidget(arc_hint, 5, 0, 1, 3)
        lay.addWidget(gb_arc)

        gb_vfx = QGroupBox("Sinematik VFX ve Olay Oynatıcı (Uçuş Fiziğinden Bağımsız)")
        vg = QGridLayout(gb_vfx)
        vg.setSpacing(7)

        self.chk_vfx_enabled = QCheckBox("VFX Etkin")
        self.chk_vfx_enabled.setChecked(True)
        self.chk_vfx_enabled.toggled.connect(self.vfx_player.set_enabled)
        self.chk_vfx_audio = QCheckBox("Ses Efekti (SFX)")
        self.chk_vfx_audio.setChecked(True)
        self.chk_vfx_audio.toggled.connect(self._toggle_vfx_audio)
        vg.addWidget(self.chk_vfx_enabled, 0, 0)
        vg.addWidget(self.chk_vfx_audio, 0, 1)

        self.spn_vfx_x = QDoubleSpinBox()
        self.spn_vfx_y = QDoubleSpinBox()
        self.spn_vfx_z = QDoubleSpinBox()
        for sp, lo, hi, val in (
            (self.spn_vfx_x, -35.0, 35.0, DEFAULT_DEMO_POS[0]),
            (self.spn_vfx_y, -35.0, 35.0, DEFAULT_DEMO_POS[1]),
            (self.spn_vfx_z, 0.2, 24.0, DEFAULT_DEMO_POS[2]),
        ):
            sp.setRange(lo, hi)
            sp.setSingleStep(0.5)
            sp.setValue(val)
            sp.setFocusPolicy(Qt.StrongFocus)
        coord_row = QHBoxLayout()
        coord_row.addWidget(QLabel("X:"))
        coord_row.addWidget(self.spn_vfx_x)
        coord_row.addWidget(QLabel("Y:"))
        coord_row.addWidget(self.spn_vfx_y)
        coord_row.addWidget(QLabel("Z:"))
        coord_row.addWidget(self.spn_vfx_z)
        vg.addLayout(coord_row, 1, 0, 1, 3)

        btn_vfx_play = QPushButton("Demo VFX Oynat")
        btn_vfx_play.setObjectName("startAutoBtn")
        btn_vfx_play.setMinimumHeight(32)
        btn_vfx_play.setFocusPolicy(Qt.NoFocus)
        btn_vfx_play.clicked.connect(self._play_demo_vfx)

        btn_vfx_replay = QPushButton("Tekrar Oynat")
        btn_vfx_replay.setMinimumHeight(32)
        btn_vfx_replay.setFocusPolicy(Qt.NoFocus)
        btn_vfx_replay.clicked.connect(lambda: self.vfx_player.replay())

        btn_vfx_clear = QPushButton("VFX Temizle")
        btn_vfx_clear.setMinimumHeight(32)
        btn_vfx_clear.setFocusPolicy(Qt.NoFocus)
        btn_vfx_clear.clicked.connect(lambda: self.vfx_player.cancel(wait=False))

        btn_vfx_scenario = QPushButton("Senaryo Oynat (2 Olay)")
        btn_vfx_scenario.setMinimumHeight(28)
        btn_vfx_scenario.setFocusPolicy(Qt.NoFocus)
        btn_vfx_scenario.clicked.connect(self._play_demo_scenario)

        vg.addWidget(btn_vfx_play, 2, 0)
        vg.addWidget(btn_vfx_replay, 2, 1)
        vg.addWidget(btn_vfx_clear, 2, 2)
        vg.addWidget(btn_vfx_scenario, 3, 0, 1, 3)

        self.lbl_vfx_status = QLabel("DURUM: BOŞTA  ·  Aktif Nesne: 0  ·  Kayıt: 0")
        self.lbl_vfx_fps = QLabel("FPS — Normal: -  |  VFX Sırası: -")
        self.lbl_vfx_log = QLabel(f"JSONL Kayıt: {DEFAULT_LOG_PATH}")
        for idx, lbl in enumerate((self.lbl_vfx_status, self.lbl_vfx_fps, self.lbl_vfx_log)):
            lbl.setWordWrap(True)
            lbl.setStyleSheet(
                "font-family: 'DejaVu Sans Mono', monospace; font-size: 10.5px; "
                "color: #dce1e8; background-color: #191c1f; border: 1px solid #30353c; "
                "border-radius: 2px; padding: 4px 7px;"
            )
            vg.addWidget(lbl, 4 + idx, 0, 1, 3)

        # Environment lighting preset + live EKF / GPS-denied toggle
        env_row = QHBoxLayout()
        env_row.addWidget(QLabel("Ortam Işığı:"))
        self.cmb_env = QComboBox()
        self.cmb_env.addItem("Gündüz", "day")
        self.cmb_env.addItem("Alacakaranlık", "dusk")
        self.cmb_env.addItem("Gece", "night")
        self.cmb_env.setFocusPolicy(Qt.NoFocus)
        self.cmb_env.currentIndexChanged.connect(self._on_env_preset_changed)
        env_row.addWidget(self.cmb_env, 1)
        self.btn_gps_denied = QPushButton("GPS-Denied Testi")
        self.btn_gps_denied.setCheckable(True)
        self.btn_gps_denied.setFocusPolicy(Qt.NoFocus)
        self.btn_gps_denied.toggled.connect(self._toggle_gps_denied)
        env_row.addWidget(self.btn_gps_denied)
        vg.addLayout(env_row, 7, 0, 1, 3)

        self.lbl_ekf_status = QLabel("EKF: Bekleniyor (9-Durum Kalman · Baro + Optik Akış)")
        self.lbl_ekf_status.setStyleSheet(
            "font-family: 'DejaVu Sans Mono', monospace; font-size: 10.5px; "
            "color: #9be0b5; background-color: #191c1f; border: 1px solid #30353c; "
            "border-radius: 2px; padding: 4px 7px;"
        )
        vg.addWidget(self.lbl_ekf_status, 8, 0, 1, 3)

        lay.addWidget(gb_vfx)

        gb_nav = QGroupBox("Rota Noktası Varış ve Despawn (Target_Marker)")
        ng = QGridLayout(gb_nav)
        ng.setSpacing(7)

        self.spn_tgt_x = QDoubleSpinBox()
        self.spn_tgt_y = QDoubleSpinBox()
        self.spn_tgt_z = QDoubleSpinBox()
        self.spn_tgt_thr = QDoubleSpinBox()
        self.spn_prox_outer = QDoubleSpinBox()
        for sp, lo, hi, val in (
            (self.spn_tgt_x, -30.0, 30.0, DEFAULT_TARGET_POS[0]),
            (self.spn_tgt_y, -18.0, 28.0, DEFAULT_TARGET_POS[1]),
            (self.spn_tgt_z, 1.6, 20.0, DEFAULT_TARGET_POS[2]),
            (self.spn_tgt_thr, 0.25, 3.0, DEFAULT_ARRIVAL_THRESHOLD_M),
            (self.spn_prox_outer, 2.0, 250.0, 12.0),
        ):
            sp.setRange(lo, hi)
            sp.setSingleStep(0.5 if hi > 50 else 0.25)
            sp.setValue(val)
            sp.setFocusPolicy(Qt.StrongFocus)

        tgt_row = QHBoxLayout()
        tgt_row.addWidget(QLabel("X:"))
        tgt_row.addWidget(self.spn_tgt_x)
        tgt_row.addWidget(QLabel("Y:"))
        tgt_row.addWidget(self.spn_tgt_y)
        tgt_row.addWidget(QLabel("Z:"))
        tgt_row.addWidget(self.spn_tgt_z)
        tgt_row.addWidget(QLabel("Eşik:"))
        tgt_row.addWidget(self.spn_tgt_thr)
        tgt_row.addWidget(QLabel("Yaklaşma:"))
        tgt_row.addWidget(self.spn_prox_outer)
        ng.addLayout(tgt_row, 0, 0, 1, 3)

        btn_show_marker = QPushButton("Target_Marker Göster")
        btn_show_marker.setMinimumHeight(32)
        btn_show_marker.setFocusPolicy(Qt.NoFocus)
        btn_show_marker.clicked.connect(self._update_target_marker)

        btn_goto_target = QPushButton("Hedefe Git")
        btn_goto_target.setObjectName("startAutoBtn")
        btn_goto_target.setMinimumHeight(32)
        btn_goto_target.setFocusPolicy(Qt.NoFocus)
        btn_goto_target.clicked.connect(self._start_goto_target_marker)

        btn_reset_drone = QPushButton("Sıfırla (Reset)")
        btn_reset_drone.setObjectName("abortBtn")
        btn_reset_drone.setMinimumHeight(32)
        btn_reset_drone.setFocusPolicy(Qt.NoFocus)
        btn_reset_drone.clicked.connect(self._reset_target_marker)

        ng.addWidget(btn_show_marker, 1, 0)
        ng.addWidget(btn_goto_target, 1, 1)
        ng.addWidget(btn_reset_drone, 1, 2)

        self.lbl_arrival_state = QLabel("DURUM: BOŞTA  ·  Mesafe: -")
        self.lbl_arrival_state.setStyleSheet(
            "font-family: 'DejaVu Sans Mono', monospace; font-size: 10.5px; "
            "color: #a8f4ff; background-color: #191c1f; border: 1px solid #30353c; "
            "border-radius: 2px; padding: 4px 7px;"
        )
        ng.addWidget(self.lbl_arrival_state, 2, 0, 1, 3)

        hint = QLabel(
            "Hedefe Git etkinleştiğinde drone Target_Marker küresine yönelir. "
            "Yaklaşma mesafesinde (varsayılan 12/6/3 m; büyük sahnelerde 250 m'ye kadar) "
            "sinematik HUD nabzı tetiklenir. Eşik altında on_destination_reached() çalışır: "
            "model gizlenir, fizik durur ve VFX oynatılır. Sıfırla (Reset) drone'u PAD-01'e döndürür."
        )
        hint.setWordWrap(True)
        hint.setStyleSheet("color: #8f98a3; font-size: 9.8px;")
        ng.addWidget(hint, 3, 0, 1, 3)

        lay.addWidget(gb_nav)
        lay.addStretch(1)
        self.minimap.nav_target_marker = (DEFAULT_TARGET_POS[0], DEFAULT_TARGET_POS[1])
        scroll.setWidget(w)
        return scroll

    def _toggle_vfx_audio(self, enabled: bool) -> None:
        self.vfx_player.audio_enabled = bool(enabled)
        self.arcade_range.audio_enabled = bool(enabled)

    def _set_arcade_mode(self, mode: str) -> None:
        self.arcade_range.set_mode(mode)
        self._sync_arcade_ui()

    def _toggle_arcade_auto(self) -> None:
        running = self.arcade_range.toggle_auto()
        self._sync_arcade_ui()
        self._append_alert({
            "ts": time.time(),
            "level": "BİLGİ",
            "message": f"Hologram Poligon otomatik döngü {'başlatıldı' if running else 'durduruldu'} ({self.arcade_range.target_count} hedef)",
        })

    def _on_arcade_count_changed(self, value: int) -> None:
        self.arcade_range.set_target_count(int(value))
        self._sync_arcade_ui()

    def _arcade_fire_demo(self) -> None:
        self.arcade_range.trigger_virtual_fire()
        self._sync_arcade_ui()

    def _arcade_kamikaze_demo(self) -> None:
        self.arcade_range.trigger_cinematic_kamikaze(reason="gui_arcade_cinematic")
        self._sync_arcade_ui()

    def _arcade_reset(self) -> None:
        self.arcade_range.reset()
        self._sync_arcade_ui()

    def _sync_arcade_ui(self) -> None:
        arc = self.arcade_range.sample_hud_state()
        is_auto = arc["mode"] == MODE_AUTO
        running = bool(arc["auto_running"])
        count = int(arc["target_count"])

        if hasattr(self, "rb_arc_auto"):
            self.rb_arc_auto.blockSignals(True)
            self.rb_arc_manual.blockSignals(True)
            self.rb_arc_auto.setChecked(is_auto)
            self.rb_arc_manual.setChecked(not is_auto)
            self.rb_arc_auto.blockSignals(False)
            self.rb_arc_manual.blockSignals(False)
        if hasattr(self, "cmb_hud_mode"):
            idx = self.cmb_hud_mode.findData(arc["mode"])
            if idx >= 0 and self.cmb_hud_mode.currentIndex() != idx:
                self.cmb_hud_mode.blockSignals(True)
                self.cmb_hud_mode.setCurrentIndex(idx)
                self.cmb_hud_mode.blockSignals(False)
        for spn_name in ("spn_arc_targets", "spn_hud_targets"):
            spn = getattr(self, spn_name, None)
            if spn is not None and spn.value() != count:
                spn.blockSignals(True)
                spn.setValue(count)
                spn.blockSignals(False)
        btn_txt = "Otomatik Durdur" if running else "Otomatik Başlat"
        for btn_name in ("btn_arc_auto", "btn_hud_auto"):
            btn = getattr(self, btn_name, None)
            if btn is not None:
                btn.setText(btn_txt)
        if hasattr(self, "lbl_arc_status"):
            self.lbl_arc_status.setText(
                f"DURUM: {arc['status']}  ·  Hedef: {arc['active_targets']}/{count}"
                f"  ·  Dalga: {arc['wave']}  ·  Havuz FX: {arc['pooled_fx']}"
            )
            self.lbl_arc_score.setText(
                f"SKOR: {arc['score']}  ·  EN YÜKSEK: {arc['high_score']}"
                f"  ·  KOMBO: x{arc['combo']}  ·  Kamikaze'ye: {arc['hits_until_kamikaze']} isabet"
            )

    def _on_env_preset_changed(self) -> None:
        preset = str(self.cmb_env.currentData() or "day")
        label = self.cmb_env.currentText()
        backend = getattr(self.vfx_player, "backend", None)
        if backend is not None and hasattr(backend, "apply_env_preset"):
            threading.Thread(target=backend.apply_env_preset, args=(preset,), daemon=True).start()
        self._append_alert({"ts": time.time(), "level": "BİLGİ", "message": f"Ortam ışıklandırması değiştirildi: {label}"})

    def _toggle_gps_denied(self, active: bool) -> None:
        self.btn_gps_denied.setText("GPS'i Geri Aç" if active else "GPS-Denied Testi")
        self.ros.send_cmd({"action": "SET_GPS_DENIED", "enabled": active})

    def _play_demo_vfx(self) -> None:
        if not self.vfx_player.enabled:
            self._append_alert({"ts": time.time(), "level": "UYARI", "message": "VFX devre dışı — önce 'VFX Etkin' kutusunu açın"})
            return
        x, y, z = self.spn_vfx_x.value(), self.spn_vfx_y.value(), self.spn_vfx_z.value()
        self.vfx_player.trigger(x, y, z, reason="gui_demo")
        self._append_alert({"ts": time.time(), "level": "BİLGİ", "message": f"Demo VFX başlatıldı → ({x:.1f}, {y:.1f}, {z:.1f})"})

    def _play_demo_scenario(self) -> None:
        if not self.vfx_player.enabled:
            self._append_alert({"ts": time.time(), "level": "UYARI", "message": "VFX devre dışı — önce 'VFX Etkin' kutusunu açın"})
            return
        x, y, z = self.spn_vfx_x.value(), self.spn_vfx_y.value(), self.spn_vfx_z.value()
        self.vfx_player.run_scenario([
            {"delay_s": 0.0, "x": x, "y": y, "z": z, "reason": "scenario_primary"},
            {"delay_s": 0.6, "x": x + 2.8, "y": y - 2.2, "z": z + 0.5, "reason": "scenario_secondary"},
        ])
        self._append_alert({"ts": time.time(), "level": "BİLGİ", "message": "Sinematik VFX senaryosu başlatıldı (2 ardışık olay)"})

    def _on_proximity_stage(self, level: int, dist: float) -> None:
        self.vfx_player.trigger_approach_pulse(level=level)
        self.sig_alert.emit({
            "ts": time.time(),
            "level": "BİLGİ",
            "message": f"Yaklaşma efekti S-{level} ({dist:.1f} m) — Target_Marker menzilinde",
        })

    def _update_target_marker(self) -> None:
        x, y, z = self.spn_tgt_x.value(), self.spn_tgt_y.value(), self.spn_tgt_z.value()
        outer = self.spn_prox_outer.value()
        self.arrival_ctrl.threshold_m = self.spn_tgt_thr.value()
        self.arrival_ctrl.proximity_stages_m = sorted({round(outer, 1), round(outer * 0.5, 1), round(outer * 0.25, 1)}, reverse=True)
        self.arrival_ctrl.set_target(x, y, z, show_marker=True)
        self.minimap.nav_target_marker = (x, y)
        self.minimap.update()
        self._append_alert({"ts": time.time(), "level": "BİLGİ", "message": f"Target_Marker güncellendi → ({x:.1f}, {y:.1f}, {z:.1f})"})

    def _start_goto_target_marker(self) -> None:
        x, y, z = self.spn_tgt_x.value(), self.spn_tgt_y.value(), self.spn_tgt_z.value()
        outer = self.spn_prox_outer.value()
        self.arrival_ctrl.threshold_m = self.spn_tgt_thr.value()
        self.arrival_ctrl.proximity_stages_m = sorted({round(outer, 1), round(outer * 0.5, 1), round(outer * 0.25, 1)}, reverse=True)
        self.arrival_ctrl.target = (x, y, z)
        self.minimap.nav_target_marker = (x, y)
        self.minimap.nav_target_active = True
        self.minimap.update()
        self.arrival_ctrl.start_goto_target()
        self._append_alert({"ts": time.time(), "level": "BİLGİ", "message": f"Hedefe Git aktif → Target_Marker ({x:.1f}, {y:.1f}, {z:.1f})"})

    def _reset_target_marker(self) -> None:
        self.arrival_ctrl.reset()
        self.minimap.nav_target_active = False
        self.minimap.update()
        self._append_alert({"ts": time.time(), "level": "BİLGİ", "message": "Sıfırla (Reset): drone PAD-01 konumuna geri getirildi"})

    def _on_arrival_state_change(self, state: str, dist: float) -> None:
        if state == STATE_ARRIVED_DESPAWNED:
            self.sig_alert.emit({
                "ts": time.time(),
                "level": "UYARI",
                "message": f"on_destination_reached() — mesafe {dist:.2f} m, drone gizlendi ve VFX oynatılıyor",
            })

    def _vfx_tick(self) -> None:
        self.arcade_range.tick()
        arc_state = self.arcade_range.sample_hud_state()
        hud_state = self.vfx_player.sample_hud_state()
        if getattr(self, "cam_hud", None) is not None:
            self.cam_hud.set_vfx_hud(hud_state)
            self.cam_hud.set_arcade_hud(arc_state)
        self._sync_arcade_ui()
        if getattr(self, "lbl_vfx_status", None) is not None:
            self.lbl_vfx_status.setText(
                f"DURUM: {self.vfx_player.phase}  ·  "
                f"Aktif Nesne: {self.vfx_player.active_entity_count}  ·  "
                f"Kayıt: {self.vfx_player.events_logged}"
            )
            bf = f"{self.vfx_player.baseline_fps:.1f}" if self.vfx_player.baseline_fps is not None else "-"
            vf = f"{self.vfx_player.last_vfx_fps:.1f}" if self.vfx_player.last_vfx_fps is not None else "-"
            self.lbl_vfx_fps.setText(f"FPS — Normal: {bf}  |  VFX Sırası: {vf}")
        if getattr(self, "lbl_arrival_state", None) is not None:
            pos = self.telemetry.get("position") or {}
            px = float(pos.get("x", 0.0))
            py = float(pos.get("y", 0.0))
            pz = float(pos.get("alt_agl", 0.0)) + config.PAD_TOP_Z
            dist = self.arrival_ctrl.update_position((px, py, pz))
            st_tr = STATE_TR.get(self.arrival_ctrl.state, self.arrival_ctrl.state)
            self.lbl_arrival_state.setText(f"DURUM: {st_tr}  ·  Mesafe: {dist:.2f} m  (Eşik: {self.arrival_ctrl.threshold_m:.2f} m)")
            self.minimap.nav_target_active = (self.arrival_ctrl.state == STATE_EN_ROUTE)

    # ---------------- Sekme 4: Sistem Kayıtları
    def _build_logs_tab(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(10, 10, 10, 10)
        lay.setSpacing(7)
        self.log_box = QPlainTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.setStyleSheet("font-family: 'DejaVu Sans Mono', monospace; font-size: 10.5px;")
        lay.addWidget(self.log_box, 1)
        btn = QPushButton("Kayıtları Temizle")
        btn.setFixedWidth(135)
        btn.clicked.connect(self.log_box.clear)
        lay.addWidget(btn, 0, Qt.AlignRight)
        return w

    # ---------------- Eylemler ve Geri Çağırımlar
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
        self.lbl_wp_count.setText(f"{n} nokta (sağ tık geri al)" if n else "0 nokta (haritaya tıkla)")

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
        self.btn_record.setText("Kaydı Durdur" if checked else "Kayıt Başlat")
        if checked:
            pos = self.telemetry.get("position", {"x": 0.0, "y": 0.0})
            self._last_rec_pos = (float(pos.get("x", 0.0)), float(pos.get("y", 0.0)))

    def _refresh_routes_table(self) -> None:
        self.tbl_routes.setRowCount(0)
        for name, entry in self.routes.items():
            row = self.tbl_routes.rowCount()
            self.tbl_routes.insertRow(row)
            self.tbl_routes.setItem(row, 0, QTableWidgetItem(name))
            self.tbl_routes.setItem(row, 1, QTableWidgetItem(str(entry.get("map", "Kale Vadisi"))))

    def _save_current_route(self) -> None:
        name = self.ed_route_name.text().strip()
        if not name or not self.minimap.waypoints:
            return
        self.routes[name] = {
            "map": "Kale Vadisi",
            "waypoints": [dict(wp) for wp in self.minimap.waypoints],
        }
        self._save_routes()
        self._refresh_routes_table()
        self._append_alert({"ts": time.time(), "level": "BİLGİ", "message": f"'{name}' rotası kaydedildi ({len(self.minimap.waypoints)} nokta)"})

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

    def _toggle_auto_mode(self) -> None:
        msn = self.telemetry.get("mission") or {}
        status = str(msn.get("status", "IDLE"))
        if status not in ("IDLE", "COMPLETED", "ABORTED") and msn.get("mission_id"):
            self.ros.send_mission({"action": "ABORT"})
            self._append_alert({"ts": time.time(), "level": "UYARI", "message": "Otomatik mod iptal edildi"})
            return

        if self.minimap.waypoints:
            wps = [dict(wp) for wp in self.minimap.waypoints]
            mname = self.ed_route_name.text().strip() or "Özel Otomatik Rota"
        else:
            wps = [dict(wp) for wp in DEFAULT_ROUTES["isaret_devriye"]["waypoints"]]
            mname = "İşaret Noktası Devriyesi"

        self.ros.send_mission({
            "action": "START",
            "name": mname,
            "waypoints": wps,
            "dwell_sec": self.spin_dwell.value(),
            "auto_mark": self.chk_auto_mark.isChecked(),
            "auto_rth": self.chk_auto_rth.isChecked(),
            "loops": self.spin_loops.value(),
        })
        self._append_alert({"ts": time.time(), "level": "BİLGİ", "message": f"Otomatik mod başlatıldı: {mname}"})

    def _selected_mark_target(self) -> tuple[float, float, float] | None:
        choice = self.cmb_target.currentData()
        if choice == "obs01":
            return (float(config.OBS_01_POSITION[0]), float(config.OBS_01_POSITION[1]), 2.5)
        if choice == "last_wp":
            wps = self.minimap.waypoints
            if not wps:
                wps = (self.telemetry.get("mission") or {}).get("waypoints", []) or []
            if not wps:
                self._append_alert({"ts": time.time(), "level": "UYARI", "message": "İşaret için rota noktası yok — önce haritaya tıklayın"})
                return None
            wp = wps[-1]
            return (float(wp["x"]), float(wp["y"]), float(wp.get("z", 4.2)))
        if choice == "map":
            if self.minimap.mark_target is None:
                self._append_alert({"ts": time.time(), "level": "UYARI", "message": "Haritada Shift + sol tık ile işaret noktası seçin"})
                return None
            return (float(self.minimap.mark_target[0]), float(self.minimap.mark_target[1]), 2.5)
        return None

    def _mark(self) -> None:
        target = self._selected_mark_target()
        if target is None:
            return
        self.ros.send_cmd({"action": "MARK", "x": target[0], "y": target[1], "z": target[2]})

    def _on_mark_target_selected(self, wx: float, wy: float) -> None:
        idx = self.cmb_target.findData("map")
        if idx >= 0:
            self.cmb_target.setCurrentIndex(idx)
        self._append_alert({"ts": time.time(), "level": "BİLGİ", "message": f"Gözlem/işaret noktası seçildi: ({wx:.1f}, {wy:.1f})"})

    def _selected_attack_target(self) -> tuple[float, float, float] | None:
        choice = self.cmb_target.currentData()
        if choice == "obs01":
            return (float(config.OBS_01_POSITION[0]), float(config.OBS_01_POSITION[1]), 2.5)
        if choice == "last_wp":
            wps = self.minimap.waypoints
            if not wps:
                wps = (self.telemetry.get("mission") or {}).get("waypoints", []) or []
            if not wps:
                self._append_alert({"ts": time.time(), "level": "UYARI", "message": "Kamikaze için rota noktası yok — önce haritaya tıklayın"})
                return None
            wp = wps[-1]
            return (float(wp["x"]), float(wp["y"]), float(wp.get("z", 4.2)))
        if choice == "map":
            if self.minimap.attack_target is None:
                self._append_alert({"ts": time.time(), "level": "UYARI", "message": "Haritada Shift + sol tık ile kamikaze hedefi seçin"})
                return None
            return (float(self.minimap.attack_target[0]), float(self.minimap.attack_target[1]), 2.5)
        return None

    def _fire(self) -> None:
        target = self._selected_attack_target()
        if target is None:
            return
        self.ros.send_cmd({"action": "FIRE", "x": target[0], "y": target[1], "z": target[2]})
        self.mag.register_shot()

    def _kamikaze(self) -> None:
        target = self._selected_attack_target()
        if target is None:
            return
        tx, ty, tz = target
        self._append_alert({"ts": time.time(), "level": "KRİTİK", "message": f"KAMIKAZE saldırısı başlatılıyor → ({tx:.1f}, {ty:.1f})"})
        self.ros.send_cmd({"action": "KAMIKAZE", "x": tx, "y": ty, "z": tz})

    def _on_attack_target_selected(self, wx: float, wy: float) -> None:
        idx = self.cmb_target.findData("map")
        if idx >= 0:
            self.cmb_target.setCurrentIndex(idx)
        self._append_alert({"ts": time.time(), "level": "BİLGİ", "message": f"Kamikaze hedefi seçildi: ({wx:.1f}, {wy:.1f})"})

    def _start_auto_mode(self) -> None:
        if self.rb_patrol.isChecked():
            wps = [dict(wp) for wp in DEFAULT_ROUTES["isaret_devriye"]["waypoints"]]
            mname = "İşaret Noktası Devriyesi"
        elif self.rb_obs.isChecked():
            wps = [dict(wp) for wp in DEFAULT_ROUTES["obs_kontrol"]["waypoints"]]
            mname = "OBS-01 İnceleme"
        else:
            if not self.minimap.waypoints:
                self.minimap.waypoints = [dict(wp) for wp in DEFAULT_ROUTES["isaret_devriye"]["waypoints"]]
                self._on_route_changed()
                self.minimap.update()
            wps = [dict(wp) for wp in self.minimap.waypoints]
            mname = self.ed_route_name.text().strip() or "Özel Rota"

        self.ros.send_mission({
            "action": "START",
            "name": mname,
            "waypoints": wps,
            "dwell_sec": self.spin_dwell.value(),
            "auto_mark": self.chk_auto_mark.isChecked(),
            "auto_rth": self.chk_auto_rth.isChecked(),
            "loops": self.spin_loops.value(),
        })

    # ---------------- Manuel Buton ve Klavye Teleop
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
                        elif key in self.active_keys:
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
        self._vfx_timer.stop()
        self.arcade_range.shutdown()
        self.arrival_ctrl.shutdown()
        self.vfx_player.shutdown()
        super().closeEvent(event)

    def keyPressEvent(self, event: QKeyEvent) -> None:
        if not self._is_text_input_focused() and not event.isAutoRepeat():
            if event.key() == Qt.Key_M:
                self._mark()
                event.accept()
                return
            if event.key() == Qt.Key_F:
                self._fire()
                event.accept()
                return
            if event.key() == Qt.Key_K:
                self._kamikaze()
                event.accept()
                return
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

        if self._last_telem_ts and (time.monotonic() - self._last_telem_ts) > 5.0:
            if not self._telem_stale:
                self._telem_stale = True
                self._append_alert({"ts": time.time(), "level": "UYARI", "message": "Telemetri bağlantısı koptu — BEKLEMEDE"})
            self.lbl_header.setText("BN-01 · BONES  |  Kale Vadisi  ·  BEKLEMEDE")
            self.bar_link.set_state(0, "Bağlantı: %0 · YOK", "#b5332f")
        else:
            self._telem_stale = False

    # ---------------- Canlı ROS 2 Telemetri ve Uyarılar
    def _update_telemetry(self, t: dict) -> None:
        self.telemetry = t
        self._last_telem_ts = time.monotonic()
        online = bool(t.get("sim_connected", False))
        raw_mode = str(t.get("mode", "DISARMED"))
        mode_tr = MODE_TR.get(raw_mode, raw_mode)
        armed = bool(t.get("armed", False))

        self.lbl_header.setText(f"BN-01 · BONES  |  Kale Vadisi  ·  {'CANLI' if online else 'BEKLEMEDE'}")
        self.portrait.set_armed(armed)

        bat_info = t.get("battery", {}) or {}
        bat = int(round(float(bat_info.get("pct", 100.0))))
        bat_v = float(bat_info.get("voltage", 25.2))
        bat_a = float(bat_info.get("current", 1.2))
        bat_col = "#3e8249" if bat >= 55 else ("#b8872a" if bat >= 28 else "#b5332f")
        self.bar_bat.set_state(bat, f"Batarya: %{bat} · {bat_v:.1f} V", bat_col)

        self.bar_link.set_state(100 if online else 0, "Bağlantı: %100 · CANLI" if online else "Bağlantı: %0 · YOK", "#2e62bd")

        gps = t.get("gps", {}) or {}
        sats = int(gps.get("sats", 0))
        gps_fix = bool(gps.get("fix", False))
        gps_pct = min(100, int((sats / 14.0) * 100)) if gps_fix else 0
        self.bar_gps.set_state(gps_pct, f"GPS: 3D · {sats} Uydu" if gps_fix else "GPS: Sinyal Yok", "#2b7f8c" if gps_fix else "#b56a2c")

        ekf = t.get("ekf") or {}
        if ekf and getattr(self, "lbl_ekf_status", None) is not None:
            emode = str(ekf.get("mode", "FUSED_GPS"))
            estd = float(ekf.get("pos_std_m", 0.0))
            out_s = float(ekf.get("gps_outage_s", 0.0))
            csrc = str(ekf.get("control_source", "ODOM"))
            cpp = t.get("cpp_safety") or {}
            clvl = str(cpp.get("level", "WAIT"))
            hlth = t.get("health") or {}
            stale = hlth.get("stale") or []
            stale_txt = f"  ·  ESKİ: {','.join(stale)}" if stale else ""
            self.lbl_ekf_status.setText(
                f"EKF: {emode} [{csrc}]  ·  σ={estd:.2f} m  ·  Kesinti: {out_s:.1f}s  ·  C++: {clvl}{stale_txt}"
            )

        msn = t.get("mission", {}) or {}
        raw_m = str(msn.get("status", "IDLE"))
        m_tr = MISSION_TR.get(raw_m, raw_m)
        wps = msn.get("waypoints", []) or []
        idx = int(msn.get("wp_index", 0) or 0)
        m_pct = 100 if raw_m == "COMPLETED" else (int(min(99, (idx / max(1, len(wps))) * 100)) if wps else 0)
        m_col = "#3e7d52" if raw_m in ("TRANSIT", "OBSERVING", "MARKING", "COMPLETED") else "#555c65"
        self.bar_msn.set_state(m_pct, f"Görev: %{m_pct} · {m_tr}", m_col)

        fs = int(t.get("flight_seconds", 0))
        self.lbl_timer.setText(f"Uçuş: {fs//60:02d}:{fs%60:02d}  ·  Mod: {mode_tr}")

        pos = t.get("position", {})
        vel = t.get("velocity", {})
        att = t.get("attitude", {})
        wnd = t.get("wind", {})
        imu = t.get("imu", {}) or {}
        sens = t.get("sensors", {}) or {}
        rpms = t.get("motors_rpm", [0, 0, 0, 0])

        self.lbl_pos.setText(f"KONUM: {pos.get('x', 0):.2f}, {pos.get('y', 0):.2f} m")
        self.lbl_alt.setText(f"İRTİFA: {pos.get('alt_agl', 0):.2f} m")
        self.lbl_spd.setText(f"HIZ: {vel.get('ground_speed', 0):.2f} m/sn")
        self.lbl_hdg.setText(f"BAŞ AÇISI: {int(round(att.get('yaw_deg', 0))):03d}°")
        self.lbl_att.setText(f"YAT/YUN: {att.get('roll_deg', 0):.1f}° / {att.get('pitch_deg', 0):.1f}°")
        self.lbl_gps.setText(f"GPS: {'3D KİLİTLİ' if gps_fix else 'YOK'} · {sats} uydu")
        self.lbl_wind.setText(f"RÜZGAR: {wnd.get('speed', 0):.1f} m/sn")
        self.lbl_bat_det.setText(f"GÜÇ: {bat_a:.1f} A · {bat_v:.1f} V")
        self.lbl_motors.setText("MOTOR RPM: " + " | ".join(str(int(r)) for r in rpms[:4]))

        mark = t.get("mark") or {}
        mark_seq = int(mark.get("seq", 0) or 0)
        mark_active = bool(mark.get("active", False))
        if mark_seq > self._last_mark_seq and mark_active:
            self._last_mark_seq = mark_seq
        self.mark_status.set_active(mark_active)
        mtgt = mark.get("target")
        if mark_active and mtgt:
            self.lbl_mark.setText(f"İŞARET: AKTİF ({float(mtgt[0]):.1f}, {float(mtgt[1]):.1f})")
        elif mark_active:
            self.lbl_mark.setText("İŞARET: AKTİF")
        else:
            self.lbl_mark.setText("İŞARET: HAZIR")

        # Mühimmat / kamikaze durumunu yansıt
        mun = t.get("munitions") or {}
        self.mag.set_ammo(
            int(mun.get("ammo", 0) or 0),
            int(mun.get("capacity", 0) or 0),
            bool(mun.get("reloading", False)),
        )
        shot_seq = int(mun.get("shot_seq", 0) or 0)
        if shot_seq != self._last_shot_seq:
            self._last_shot_seq = shot_seq
            self.mag.register_shot()
        km_state = str(mun.get("kamikaze_state", "IDLE"))
        if km_state == "FLYING":
            self.lbl_kamikaze.setText(
                f"KAMIKAZE: HEDEFE GİDİYOR ({float(mun.get('kamikaze_elapsed_s', 0.0)):.1f}s)"
            )
        elif km_state == "DETONATED":
            self.lbl_kamikaze.setText("KAMIKAZE: PATLATTI")
        elif km_state == "CANCELLED":
            self.lbl_kamikaze.setText("KAMIKAZE: İPTAL")
        else:
            self.lbl_kamikaze.setText("KAMIKAZE: HAZIR")

        if hasattr(self, "btn_auto_main"):
            mission_status = str((self.telemetry.get("mission") or {}).get("status", "IDLE"))
            if mission_status not in ("IDLE", "COMPLETED", "ABORTED"):
                self.btn_auto_main.setText("OTOMATİK MOD\n(iptal etmek için tıkla)")
            else:
                self.btn_auto_main.setText("OTOMATİK MOD\n(otomatik hareket)")

        # Live Sensors tab readouts + Camera HUD sync
        self.lbl_imu_acc.setText(f"İVME (m/sn²): {imu.get('ax', 0):.2f} | {imu.get('ay', 0):.2f} | {imu.get('az', 9.81):.2f}")
        self.lbl_imu_gyro.setText(f"JİRO (rad/sn): {imu.get('gx', 0):.3f} | {imu.get('gy', 0):.3f} | {imu.get('gz', 0):.3f}")
        self.lbl_gps_coord.setText(f"GPS: {gps.get('lat', 39.9334):.6f}, {gps.get('lon', 32.8597):.6f}")
        self.lbl_baro.setText(f"BARO: {sens.get('baro_hpa', 910.2):.1f} hPa · {sens.get('alt_msl', 900.0):.1f} m")
        self.lbl_mag.setText(f"PUSULA: {sens.get('mag_hdg', att.get('yaw_deg', 0)):05.1f}° · RÜZGAR: {wnd.get('speed', 0):.1f}")
        obs_d = float(sens.get("obstacle_dist", 99.0))
        lidar_on = bool(sens.get("lidar_active", False))
        lidar_d = float(sens.get("lidar_min_dist", obs_d))
        obs_name = str(sens.get("obstacle_name", "-"))
        avoid_on = bool(sens.get("avoidance_active", False))
        obs_tag = "KAÇINMA AKTİF!" if avoid_on else ("DİKKAT" if obs_d < 6.0 else "GÜVENLİ")
        src_tag = f"LİDAR {lidar_d:.1f}m" if lidar_on else f"{obs_d:.1f}m"
        self.lbl_obs.setText(f"ENGEL: {src_tag} · {obs_name} [{obs_tag}]")
        obs_border = "#c94c48" if avoid_on else ("#b88b32" if obs_d < 6.0 else "#30353c")
        self.lbl_obs.setStyleSheet(
            f"font-family: 'DejaVu Sans Mono', monospace; font-size: 10.5px; "
            f"color: {'#ffdedd' if avoid_on else '#dce1e8'}; background-color: #191c1f; "
            f"border: 1px solid {obs_border}; border-radius: 2px; padding: 4px 7px;"
        )
        self.cam_hud.set_telemetry(t)

        # Feed live scrolling charts (~4 Hz)
        now_m = time.monotonic()
        if (now_m - self._last_chart_ts) >= 0.25:
            self._last_chart_ts = now_m
            self.ch_alt.push(float(pos.get("alt_agl", 0.0)))
            self.ch_spd.push(float(vel.get("ground_speed", 0.0)))
            self.ch_bat.push(float(bat_info.get("pct", 100.0)))
            avg_rpm = sum(float(r) for r in rpms[:4]) / max(1, len(rpms[:4]))
            self.ch_rpm.push(avg_rpm)
            if (now_m - self._last_log_ts) >= 0.5:
                self._last_log_ts = now_m
                self._telem_log.append({
                    "ts": round(float(t.get("ts", time.time())), 2),
                    "mode": mode_tr,
                    "x": pos.get("x", 0.0),
                    "y": pos.get("y", 0.0),
                    "alt_agl": pos.get("alt_agl", 0.0),
                    "speed": vel.get("ground_speed", 0.0),
                    "yaw_deg": att.get("yaw_deg", 0.0),
                    "bat_pct": bat_info.get("pct", 100.0),
                    "bat_v": bat_info.get("voltage", 25.2),
                    "wind": wnd.get("speed", 0.0),
                    "avg_rpm": round(avg_rpm, 0),
                    "obs_dist": obs_d,
                    "avoid": avoid_on,
                })

        # Sync mission history table when new record arrives
        hist = msn.get("history", []) or []
        hkey = f"{len(hist)}:{hist[0].get('id', '') if hist else ''}"
        if hkey != self._last_hist_key:
            self._last_hist_key = hkey
            self.tbl_history.setRowCount(0)
            for rec in hist:
                row = self.tbl_history.rowCount()
                self.tbl_history.insertRow(row)
                st = MISSION_TR.get(str(rec.get("status", "")), str(rec.get("status", "")))
                ts_s = time.strftime("%H:%M:%S", time.localtime(float(rec.get("finished_at", time.time()))))
                self.tbl_history.setItem(row, 0, QTableWidgetItem(str(rec.get("name", rec.get("id", "")))))
                self.tbl_history.setItem(row, 1, QTableWidgetItem(st))
                self.tbl_history.setItem(row, 2, QTableWidgetItem(f"{float(rec.get('duration_s', 0)):.0f} sn"))
                self.tbl_history.setItem(row, 3, QTableWidgetItem(str(rec.get("waypoints", 0))))
                self.tbl_history.setItem(row, 4, QTableWidgetItem(str(rec.get("marked", 0))))
                self.tbl_history.setItem(row, 5, QTableWidgetItem(ts_s))

        if self.recording:
            px, py = float(pos.get("x", 0.0)), float(pos.get("y", 0.0))
            if math.hypot(px - self._last_rec_pos[0], py - self._last_rec_pos[1]) > 2.2:
                self._add_current_pos()
                self._last_rec_pos = (px, py)

        self.minimap.telemetry = t
        self.minimap.update()

    def _append_alert(self, a: dict) -> None:
        ts = time.strftime("%H:%M:%S", time.localtime(float(a.get("ts", time.time()))))
        lvl = str(a.get("level", "BİLGİ"))
        msg = str(a.get("message", ""))
        self.log_box.appendPlainText(f"[{ts}] [{lvl}] {msg}")
        if getattr(self, "chk_audio", None) and self.chk_audio.isChecked():
            if lvl in ("KRİTİK", "HATA", "UYARI", "WARN", "ERROR", "CRITICAL"):
                now = time.monotonic()
                if (now - getattr(self, "_last_beep_ts", 0.0)) > 2.5:
                    self._last_beep_ts = now
                    QApplication.beep()


def main(args=None) -> None:
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    app = QApplication(sys.argv)

    win_holder: list[BonesDesktopWindow] = []
    node = RosBridgeWorker(
        on_telem=lambda d: win_holder[0].sig_telem.emit(d) if win_holder else None,
        on_alert=lambda d: win_holder[0].sig_alert.emit(d) if win_holder else None,
        on_image=lambda q: win_holder[0].sig_image.emit(q) if win_holder else None,
    )
    win = BonesDesktopWindow(node)
    win_holder.append(win)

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
