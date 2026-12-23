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
PAD_02 = (14.0, -14.0)

WAYPOINTS: dict[str, dict] = {
    "PAD-01": {"x": 0.0, "y": 0.0, "z": 3.5, "label": "PAD-01 (Home)", "kind": "pad"},
    "PAD-02": {"x": 14.0, "y": -14.0, "z": 3.5, "label": "PAD-02 (Secondary)", "kind": "pad"},
    "MARK-01": {"x": 10.0, "y": 7.0, "z": 4.2, "label": "MARK-01 (NE Sector)", "kind": "mark"},
    "MARK-02": {"x": -9.0, "y": 10.5, "z": 4.5, "label": "MARK-02 (Tower Approach)", "kind": "mark"},
    "MARK-03": {"x": 8.0, "y": -4.0, "z": 3.8, "label": "MARK-03 (Central Apron)", "kind": "mark"},
    "MARK-04": {"x": -10.0, "y": -8.0, "z": 4.2, "label": "MARK-04 (Hangar Entry)", "kind": "mark"},
}

# Static map footprint metadata for GCS 2D tactical canvas (metres)
BASE_MAP_FEATURES = {
    "bounds": {"xmin": -46, "xmax": 46, "ymin": -42, "ymax": 42},
    "apron": {"xmin": -42, "xmax": 42, "ymin": -36, "ymax": 36},
    "roads": [
        {"x": -70, "y": -32, "w": 140, "h": 6},
        {"x": 32, "y": -55, "w": 6, "h": 110},
    ],
    "buildings": [
        {"name": "HANGAR", "x": -38.0, "y": -10.0, "w": 28.0, "h": 20.0, "yaw": 0.0},
        {"name": "ANNEX", "x": -28.0, "y": 10.2, "w": 12.0, "h": 6.0, "yaw": 0.0},
        {"name": "WAREHOUSE A", "x": 5.0, "y": 18.5, "w": 20.0, "h": 13.0, "yaw": 0.0},
        {"name": "WAREHOUSE B", "x": -24.5, "y": -30.5, "w": 17.0, "h": 11.0, "yaw": 0.04},
        {"name": "TOWER", "x": -19.7, "y": 16.3, "w": 5.4, "h": 5.4, "yaw": 0.0},
    ],
    "pads": [
        {"id": "PAD-01", "x": 0.0, "y": 0.0, "r": 5.25},
        {"id": "PAD-02", "x": 14.0, "y": -14.0, "r": 5.25},
    ],
    "marks": [
        {"id": "MARK-01", "x": 10.0, "y": 7.0, "r": 1.6},
        {"id": "MARK-02", "x": -9.0, "y": 10.5, "r": 1.6},
        {"id": "MARK-03", "x": 8.0, "y": -4.0, "r": 1.6},
        {"id": "MARK-04", "x": -10.0, "y": -8.0, "r": 1.6},
    ],
}

# Safe flight envelope
DEFAULT_TAKEOFF_ALT = 3.5
MAX_ALT = 24.0
MAX_XY_SPEED = 4.5
MAX_Z_SPEED = 2.0
MAX_YAW_RATE = 1.1
GEOFENCE_XY = 36.0
