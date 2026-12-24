"""Shared theme constants, Turkish label maps, asset paths, and default routes for Bones Desktop GUI."""

from __future__ import annotations

import os
from pathlib import Path

ROUTES_PATH = Path.home() / ".local" / "share" / "bones" / "routes.json"
SNAPSHOT_DIR = Path.home() / ".local" / "share" / "bones" / "snapshots"
EXPORT_DIR = Path.home() / ".local" / "share" / "bones" / "exports"
REPORT_DIR = Path.home() / ".local" / "share" / "bones" / "reports"


def _resolve_ui_assets_dir() -> Path:
    """Locate assets/ui both in-source and from installed colcon share dir."""
    candidates = [
        Path(os.environ.get("BONES_ROOT", "")) / "assets" / "ui",
        Path(__file__).resolve().parents[4] / "assets" / "ui",
        Path.cwd() / "assets" / "ui",
    ]
    for c in candidates:
        if (c / "citadel_map.png").exists():
            return c
    return candidates[1]


UI_ASSETS_DIR = _resolve_ui_assets_dir()

MODE_TR: dict[str, str] = {
    "DISARMED": "DEVRE DIŞI",
    "ARMED": "HAZIR",
    "TAKING_OFF": "KALKIŞ",
    "HOVERING": "ASKIDA",
    "MANUAL": "MANUEL",
    "MISSION": "OTOMATİK",
    "AUTO_SURVEY": "OTOMATİK",
    "PAUSED": "DURAKLATILDI",
    "LANDING": "İNİŞTE",
    "RTH": "EVE DÖNÜYOR",
    "EMERGENCY_STOP": "ACİL DUR",
}

MISSION_TR: dict[str, str] = {
    "IDLE": "BOŞTA",
    "CLIMBING": "YÜKSELİYOR",
    "TRANSIT": "SEYİRDE",
    "OBSERVING": "GÖZLEM",
    "MARKING": "İŞARETLİYOR",
    "RETURNING": "DÖNÜŞTE",
    "PAUSED": "DURAKLATILDI",
    "ABORTED": "İPTAL EDİLDİ",
    "COMPLETED": "TAMAMLANDI",
}

DEFAULT_ROUTES: dict[str, dict] = {
    "isaret_devriye": {
        "map": "Kale Vadisi",
        "waypoints": [
            {"id": "MARK-01", "x": 9.5, "y": 8.5, "z": 4.2, "mark": True},
            {"id": "MARK-02", "x": -9.0, "y": 11.0, "z": 4.5, "mark": True},
            {"id": "MARK-04", "x": -5.5, "y": -13.0, "z": 4.2, "mark": True},
            {"id": "MARK-03", "x": 7.5, "y": -6.5, "z": 3.8, "mark": True},
        ],
    },
    "nehir_turu": {
        "map": "Kale Vadisi",
        "waypoints": [
            {"id": "WP-01", "x": 7.5, "y": -6.5, "z": 4.0, "mark": True},
            {"id": "PAD-02", "x": 14.5, "y": -9.5, "z": 4.2, "mark": False},
            {"id": "WP-03", "x": 12.0, "y": -17.5, "z": 5.0, "mark": True},
            {"id": "WP-04", "x": -2.0, "y": -17.5, "z": 5.0, "mark": True},
        ],
    },
    "kale_turu": {
        "map": "Kale Vadisi",
        "waypoints": [
            {"id": "MARK-04", "x": -5.5, "y": -13.0, "z": 4.2, "mark": True},
            {"id": "WP-02", "x": -11.0, "y": 0.0, "z": 5.5, "mark": True},
            {"id": "MARK-02", "x": -9.0, "y": 11.0, "z": 5.2, "mark": True},
        ],
    },
    "obs_kontrol": {
        "map": "Kale Vadisi",
        "waypoints": [
            {"id": "OBS-01", "x": 15.0, "y": 2.5, "z": 3.4, "mark": True},
        ],
    },
}

HD_QSS = """
QMainWindow, QWidget {
    background-color: #1f2124;
    color: #dde1e6;
    font-family: "Noto Sans", "DejaVu Sans", "Segoe UI", sans-serif;
    font-size: 11.5px;
}
QLabel, QCheckBox, QRadioButton {
    background-color: transparent;
}
QGroupBox {
    background-color: #25282c;
    border: 1px solid #3c4148;
    border-radius: 3px;
    margin-top: 9px;
    padding: 10px 8px 8px 8px;
    font-weight: 600;
    color: #c8ced6;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 5px;
    color: #d2d7de;
}
QTabWidget::pane {
    border: 1px solid #3c4148;
    border-radius: 2px;
    background-color: #25282c;
    top: -1px;
}
QTabBar::tab {
    background-color: #1d1f22;
    color: #9ba2ac;
    border: 1px solid #353a41;
    border-bottom: none;
    border-top-left-radius: 2px;
    border-top-right-radius: 2px;
    padding: 6px 14px;
    margin-right: 2px;
    font-weight: 500;
}
QTabBar::tab:selected {
    background-color: #2b2f34;
    color: #f0f2f5;
    border-top: 2px solid #5c89b0;
}
QTabBar::tab:hover:!selected {
    color: #dfe4ea;
    background-color: #23262a;
}
QPushButton {
    background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #3a3f46, stop:1 #2f3339);
    color: #e4e8ed;
    border: 1px solid #4e545d;
    border-radius: 3px;
    padding: 5px 10px;
    min-height: 22px;
    font-weight: 500;
}
QPushButton:hover {
    background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #444a53, stop:1 #363b42);
    border-color: #666f7b;
}
QPushButton:pressed, QPushButton:checked {
    background-color: #222529;
    border-color: #6d99bf;
    color: #ffffff;
}
QPushButton#estopBtn {
    background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #6e2f2d, stop:1 #542220);
    border-color: #934442;
    color: #f7e4e4;
    font-weight: 700;
}
QPushButton#estopBtn:hover {
    background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #823836, stop:1 #632826);
}
QPushButton#startAutoBtn {
    background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #385166, stop:1 #2a3e4f);
    border-color: #557b9b;
    color: #eef4fa;
    font-weight: 700;
    min-height: 30px;
    font-size: 12px;
}
QPushButton#startAutoBtn:hover {
    background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #436078, stop:1 #334b60);
}
QPushButton#abortBtn {
    min-height: 30px;
    font-weight: 600;
}
QPushButton#markBtn {
    background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #2e6c72, stop:1 #225257);
    border-color: #58a9ae;
    color: #e6f8f9;
    font-weight: 700;
    min-height: 34px;
}
QPushButton#markBtn:hover {
    background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #397f86, stop:1 #2a6268);
}
QPushButton#fireBtn {
    background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #8a6a2c, stop:1 #6d5220);
    border-color: #c9a24a;
    color: #fff4d6;
    font-weight: 700;
    min-height: 34px;
}
QPushButton#fireBtn:hover {
    background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #a3813a, stop:1 #806428);
}
QPushButton#kamikazeBtn {
    background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #8e2f2c, stop:1 #67201f);
    border-color: #d9534f;
    color: #ffeceb;
    font-weight: 800;
    min-height: 40px;
}
QPushButton#kamikazeBtn:hover {
    background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #a83b37, stop:1 #7b2825);
}
QLineEdit, QDoubleSpinBox, QSpinBox, QPlainTextEdit {
    background-color: #16181a;
    color: #e2e6eb;
    border: 1px solid #40464e;
    border-radius: 2px;
    padding: 3px 6px;
}
QLineEdit:focus, QDoubleSpinBox:focus, QSpinBox:focus {
    border-color: #5c89b0;
}
QDoubleSpinBox::up-button, QDoubleSpinBox::down-button,
QSpinBox::up-button, QSpinBox::down-button {
    width: 16px;
    background-color: #30343a;
    border: 1px solid #464c54;
}
QDoubleSpinBox::up-button:hover, QDoubleSpinBox::down-button:hover,
QSpinBox::up-button:hover, QSpinBox::down-button:hover {
    background-color: #3c4149;
}
QTableWidget {
    background-color: #16181a;
    alternate-background-color: #1c1f22;
    color: #dce0e5;
    border: 1px solid #3f454d;
    border-radius: 2px;
    gridline-color: #272b30;
    selection-background-color: #31495f;
    selection-color: #ffffff;
}
QHeaderView::section {
    background-color: #2b2f34;
    color: #cfd5dc;
    border: 1px solid #3c424a;
    padding: 4px 6px;
    font-weight: 600;
}
QCheckBox, QRadioButton {
    color: #cdd3da;
    spacing: 6px;
}
QCheckBox::indicator, QRadioButton::indicator {
    width: 14px;
    height: 14px;
    border: 1px solid #596069;
    background-color: #16181a;
    border-radius: 2px;
}
QCheckBox::indicator:checked {
    background-color: #467eb0;
    border-color: #72a7d6;
}
QRadioButton::indicator {
    border-radius: 7px;
}
QRadioButton::indicator:checked {
    background-color: #467eb0;
    border: 2px solid #16181a;
}
QSlider::groove:horizontal {
    height: 5px;
    background: #151719;
    border: 1px solid #3b4047;
    border-radius: 2px;
}
QSlider::sub-page:horizontal {
    background: #467299;
    border-radius: 2px;
}
QSlider::handle:horizontal {
    width: 14px;
    margin: -5px 0;
    background: #c8d1da;
    border: 1px solid #4e6d88;
    border-radius: 7px;
}
QSlider::handle:horizontal:hover {
    background: #e3e9ef;
}
"""


