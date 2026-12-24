"""Shared spatial constants and safety parameters for the Bones simulation."""

from __future__ import annotations

WORLD_NAME = "bones_base"
VEHICLE_NAME = "Bones"
VEHICLE_CALLSIGN = "BN-01"
SERIAL_NUMBER = "SN 26-0173"

# Ground elevation references (metres, world ENU)
PAD_TOP_Z = 0.095
FOOT_OFFSET_Z = 0.265
GROUND_REST_Z = PAD_TOP_Z + FOOT_OFFSET_Z  # 0.360 m

# Named safe points of interest matching tools/gen_base.py
HOME_POS = (0.0, 0.0)
PAD_01 = (0.0, 0.0)
PAD_02 = (14.5, -9.5)

WAYPOINTS: dict[str, dict] = {
    "PAD-01": {"x": 0.0, "y": 0.0, "z": 3.5, "label": "PAD-01 (Home)", "kind": "pad"},
    "PAD-02": {"x": 14.5, "y": -9.5, "z": 3.5, "label": "PAD-02 (Riverfront)", "kind": "pad"},
    "OBS-01": {"x": 15.0, "y": 2.5, "z": 3.2, "label": "OPTICAL CHECKPOINT", "kind": "mark"},
    "MARK-01": {"x": 9.5, "y": 8.5, "z": 4.2, "label": "MARK-01 (NE Courtyard)", "kind": "mark"},
    "MARK-02": {"x": -9.0, "y": 11.0, "z": 4.5, "label": "MARK-02 (Obelisk Approach)", "kind": "mark"},
    "MARK-03": {"x": 7.5, "y": -6.5, "z": 3.8, "label": "MARK-03 (Central Clearing)", "kind": "mark"},
    "MARK-04": {"x": -5.5, "y": -13.0, "z": 4.2, "label": "MARK-04 (Keep Steps)", "kind": "mark"},
}

# Physical OBS-01 board footprint is x 17.8..19.4 / y 0.3..4.7; its visual
# centre sits at (18.5, 2.5). The nav waypoint in WAYPOINTS uses a 3.5 m
# standoff at (15.0, 2.5) for visual observation.
OBS_01_POSITION = (18.5, 2.5)

# Default kamikaze attack target (world x, y, z AGL) — OBS-01 optical checkpoint
KAMIKAZE_DEFAULT_TARGET = (18.5, 2.5, 2.5)

# Static map footprint metadata for desktop aerial minimap (metres, exact match to assets/ui/citadel_map.png)
BASE_MAP_FEATURES = {
    "bounds": {"xmin": -44, "xmax": 44, "ymin": -44, "ymax": 44},
    "apron": {"xmin": -32, "xmax": 31, "ymin": -18, "ymax": 29},
    "roads": [
        {"x": -42, "y": -32, "w": 84, "h": 9},
    ],
    "buildings": [
        {"name": "CITADEL KEEP", "x": -36.0, "y": -12.0, "w": 20.0, "h": 24.0, "yaw": 0.0},
        {"name": "PAVILION N", "x": 2.0, "y": 15.5, "w": 16.0, "h": 10.0, "yaw": 0.0},
        {"name": "PAVILION E", "x": 19.75, "y": 7.75, "w": 9.5, "h": 11.5, "yaw": 0.0},
        {"name": "OBELISK", "x": -18.0, "y": 15.5, "w": 4.8, "h": 4.8, "yaw": 0.0},
    ],
    "pads": [
        {"id": "PAD-01", "x": 0.0, "y": 0.0, "r": 5.34},
        {"id": "PAD-02", "x": 14.5, "y": -9.5, "r": 5.34},
    ],
    "marks": [
        {"id": "MARK-01", "x": 9.5, "y": 8.5, "r": 1.6},
        {"id": "MARK-02", "x": -9.0, "y": 11.0, "r": 1.6},
        {"id": "MARK-03", "x": 7.5, "y": -6.5, "r": 1.6},
        {"id": "MARK-04", "x": -5.5, "y": -13.0, "r": 1.6},
        {"id": "OBS-01", "x": 18.5, "y": 2.5, "r": 2.0},
    ],
    "soldiers": [
        {"id": "D-01", "x": 6.2, "y": 3.2},
        {"id": "D-02", "x": -6.2, "y": 6.5},
        {"id": "D-03", "x": 10.5, "y": -3.5},
        {"id": "D-04", "x": -4.8, "y": -8.5},
    ],
}

# Shared obstacle footprints for A* planning & local avoidance (world ENU, metres)
OBSTACLES: list[dict] = [
    {"name": "KALE ANA BİNA", "x0": -36.0, "y0": -12.0, "x1": -16.0, "y1": 12.0, "max_h": 15.0},
    {"name": "KUZEY PAVYON", "x0": 2.0, "y0": 15.5, "x1": 18.0, "y1": 25.5, "max_h": 9.5},
    {"name": "DOĞU PAVYON", "x0": 19.75, "y0": 7.75, "x1": 29.25, "y1": 19.25, "max_h": 9.5},
    {"name": "DİKİLİTAŞ", "x0": -18.0, "y0": 15.5, "x1": -13.2, "y1": 20.3, "max_h": 13.0},
    {"name": "OBS-01 PANOSU", "x0": 17.8, "y0": 0.3, "x1": 19.4, "y1": 4.7, "max_h": 5.2},
    {"name": "KUZEY SUR", "x0": -40.0, "y0": 28.6, "x1": 40.0, "y1": 34.0, "max_h": 14.0},
]

# Safe flight envelope
DEFAULT_TAKEOFF_ALT = 3.5
MAX_ALT = 24.0
MAX_XY_SPEED = 4.5
MAX_Z_SPEED = 2.0
MAX_YAW_RATE = 1.1
GEOFENCE_XY = 36.0
LOW_BATTERY_RTH_PCT = 20.0
