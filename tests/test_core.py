"""Core unit tests for Bones (A* planner, OpenCV multi-object vision, spatial config)."""

from __future__ import annotations

import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "bones_sim"))

from bones_sim import config
from bones_sim.path_planner import plan_path
from bones_sim.vision import detect_landmarks


def test_config_obstacles_valid() -> None:
    assert len(config.OBSTACLES) >= 5
    for ob in config.OBSTACLES:
        assert ob["x1"] > ob["x0"]
        assert ob["y1"] > ob["y0"]
        assert ob["max_h"] > 0.0
    assert 0.0 < config.LOW_BATTERY_RTH_PCT < 50.0


def test_astar_open_detour_and_overflight() -> None:
    # Open courtyard segment stays direct
    open_p = plan_path((0.0, 0.0), (8.0, 0.0), alt_agl=4.2)
    assert len(open_p) == 1

    # Direct segment through OBS-01 PANOSU MUST detour
    detour = plan_path((10.0, 2.5), (25.0, 2.5), alt_agl=3.5)
    assert len(detour) >= 2
    assert detour[-1] == (25.0, 2.5)

    # High overflight above OBS-01 roof stays straight
    high_p = plan_path((10.0, 2.5), (25.0, 2.5), alt_agl=8.5)
    assert len(high_p) == 1


def test_vision_detects_obs_pad_and_mark() -> None:
    frame = np.full((270, 480, 3), (95, 86, 68), dtype=np.uint8)

    # Draw synthetic OBS-01 concentric board (white backing + crimson ring + teal inner ring)
    cv2.rectangle(frame, (40, 40), (160, 160), (242, 242, 240), -1)
    cv2.circle(frame, (100, 100), 46, (205, 36, 34), -1)
    cv2.circle(frame, (100, 100), 28, (35, 165, 150), -1)
    cv2.circle(frame, (100, 100), 12, (225, 185, 55), -1)

    # Draw synthetic golden PAD-H ring
    cv2.circle(frame, (310, 150), 54, (235, 195, 58), 12)

    # Draw synthetic MARK medallion
    cv2.circle(frame, (420, 80), 20, (195, 42, 40), -1)

    dets = detect_landmarks(frame)
    labels = {d.label for d in dets}
    assert "OBS-01" in labels, f"Missing OBS-01 in {dets}"
    assert "PAD-H" in labels, f"Missing PAD-H in {dets}"
    assert "MARK" in labels, f"Missing MARK in {dets}"
    assert all(0.0 < d.conf <= 1.0 for d in dets)
