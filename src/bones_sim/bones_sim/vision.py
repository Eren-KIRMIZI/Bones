"""Modular OpenCV multi-landmark detector for Bones FPV / Gimbal perception.

Detects non-combat visual survey references in Citadel Valley:
- OBS-01: Concentric crimson/teal/gold optical checkpoint board
- PAD-H:  Circular golden landing pads (PAD-01 / PAD-02)
- MARK:   Crimson-gold courtyard observation medallions (MARK-01..04)
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class Detection:
    label: str
    x: int
    y: int
    w: int
    h: int
    conf: float

    @property
    def center_px(self) -> tuple[float, float]:
        return (self.x + self.w * 0.5, self.y + self.h * 0.5)


def detect_landmarks(rgb: np.ndarray) -> list[Detection]:
    """Run fast HSV + contour detection on an RGB8 uint8 frame."""
    if rgb is None or rgb.ndim != 3 or rgb.shape[2] != 3:
        return []
    h, w, _ = rgb.shape
    if w < 32 or h < 32:
        return []

    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    results: list[Detection] = []

    # 1. OBS-01 optical checkpoint board (crimson ring + teal inner ring)
    m1 = cv2.inRange(hsv, np.array([0, 95, 65]), np.array([12, 255, 255]))
    m2 = cv2.inRange(hsv, np.array([166, 95, 65]), np.array([180, 255, 255]))
    red_mask = cv2.morphologyEx(cv2.bitwise_or(m1, m2), cv2.MORPH_CLOSE, kernel)
    teal_mask = cv2.inRange(hsv, np.array([68, 55, 45]), np.array([105, 255, 255]))

    obs_boxes: list[tuple[int, int, int, int]] = []
    contours, _ = cv2.findContours(red_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best_obs: Detection | None = None
    for c in contours:
        area = cv2.contourArea(c)
        if area < 240 or area > (w * h * 0.65):
            continue
        x, y, bw, bh = cv2.boundingRect(c)
        aspect = bw / max(1.0, float(bh))
        if aspect < 0.55 or aspect > 1.75:
            continue
        roi_teal = cv2.countNonZero(teal_mask[y : y + bh, x : x + bw]) / max(1.0, float(bw * bh))
        fill_ratio = area / max(1.0, float(bw * bh))
        if roi_teal >= 0.03:
            conf = min(0.99, 0.45 + 0.30 * min(1.0, roi_teal * 4.0) + 0.24 * fill_ratio)
            cand = Detection("OBS-01", x, y, bw, bh, conf)
            if best_obs is None or cand.conf > best_obs.conf:
                best_obs = cand

    if best_obs is not None:
        results.append(best_obs)
        obs_boxes.append((best_obs.x, best_obs.y, best_obs.x + best_obs.w, best_obs.y + best_obs.h))

    # 2. PAD-H golden landing pad ring (seen from Gimbal / overview cameras)
    gold_mask = cv2.inRange(hsv, np.array([18, 115, 115]), np.array([34, 255, 255]))
    gold_mask = cv2.morphologyEx(gold_mask, cv2.MORPH_CLOSE, kernel)
    pad_contours, _ = cv2.findContours(gold_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in pad_contours:
        area = cv2.contourArea(c)
        if area < 420 or area > (w * h * 0.72):
            continue
        x, y, bw, bh = cv2.boundingRect(c)
        if _overlaps_any(x, y, x + bw, y + bh, obs_boxes):
            continue
        aspect = bw / max(1.0, float(bh))
        if aspect < 0.65 or aspect > 2.2:
            continue
        fill = area / max(1.0, float(bw * bh))
        if 0.16 <= fill <= 0.88:
            conf = min(0.94, 0.48 + 0.32 * min(1.0, fill * 1.35))
            results.append(Detection("PAD-H", x, y, bw, bh, conf))
            if len([d for d in results if d.label == "PAD-H"]) >= 2:
                break

    # 3. MARK medallions (compact crimson/amber discs outside OBS-01)
    for c in contours:
        area = cv2.contourArea(c)
        if area < 140 or area > 4200:
            continue
        x, y, bw, bh = cv2.boundingRect(c)
        if _overlaps_any(x, y, x + bw, y + bh, obs_boxes):
            continue
        aspect = bw / max(1.0, float(bh))
        if 0.7 <= aspect <= 1.65:
            perim = max(1.0, cv2.arcLength(c, True))
            circ = 4.0 * np.pi * area / (perim * perim)
            if circ >= 0.45:
                conf = min(0.92, 0.42 + 0.45 * min(1.0, circ))
                results.append(Detection("MARK", x, y, bw, bh, conf))
                if len([d for d in results if d.label == "MARK"]) >= 2:
                    break

    results.sort(key=lambda d: d.conf, reverse=True)
    return results


def _overlaps_any(x0: int, y0: int, x1: int, y1: int, boxes: list[tuple[int, int, int, int]]) -> bool:
    for bx0, by0, bx1, by1 in boxes:
        if x0 < bx1 and x1 > bx0 and y0 < by1 and y1 > by0:
            return True
    return False
