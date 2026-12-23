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
        {"name": "CITADEL KEEP", "x": -36.0, "y": -12.0, "w": 20.0, "h": 24.0, "yaw": 0.0},
        {"name": "PAVILION N", "x": 5.0, "y": 16.5, "w": 18.0, "h": 11.0, "yaw": 0.0},
        {"name": "PAVILION S", "x": -22.0, "y": -29.0, "w": 16.0, "h": 10.0, "yaw": 0.0},
        {"name": "OBELISK", "x": -17.4, "y": 15.1, "w": 4.8, "h": 4.8, "yaw": 0.0},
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
