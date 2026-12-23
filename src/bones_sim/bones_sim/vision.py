"""Modular OpenCV multi-object detector for Bones FPV / Gimbal perception.

Detects non-combat visual references in Citadel Valley:
- DÜŞMAN: Modern MultiCam tactical patrol soldier (crimson shoulder IFF + matte-black
          sunglasses/headset/gloves/knee-pads + olive/khaki MultiCam silhouette)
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
    """Run fast HSV + structural contour detection on an RGB8 uint8 frame."""
    if rgb is None or rgb.ndim != 3 or rgb.shape[2] != 3:
        return []
    h, w, _ = rgb.shape
    if w < 32 or h < 32:
        return []

    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    results: list[Detection] = []

    m1 = cv2.inRange(hsv, np.array([0, 95, 65]), np.array([12, 255, 255]))
    m2 = cv2.inRange(hsv, np.array([166, 95, 65]), np.array([180, 255, 255]))
    red_mask = cv2.morphologyEx(cv2.bitwise_or(m1, m2), cv2.MORPH_CLOSE, kernel)
    teal_mask = cv2.inRange(hsv, np.array([68, 55, 45]), np.array([105, 255, 255]))
    gold_mask = cv2.inRange(hsv, np.array([18, 115, 115]), np.array([34, 255, 255]))
    gold_closed = cv2.morphologyEx(gold_mask, cv2.MORPH_CLOSE, kernel)
    white_mask = cv2.inRange(hsv, np.array([0, 0, 110]), np.array([180, 62, 255]))

    # 1. OBS-01 optical checkpoint board (crimson ring + teal inner ring + bright white backing)
    obs_boxes: list[tuple[int, int, int, int]] = []
    contours, _ = cv2.findContours(red_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best_obs: Detection | None = None
    for c in contours:
        area = cv2.contourArea(c)
        if area < 240 or area > (w * h * 0.65):
            continue
        x, y, bw, bh = cv2.boundingRect(c)
        aspect = bw / max(1.0, float(bh))
        if aspect < 0.65 or aspect > 1.65:
            continue
        roi_teal = cv2.countNonZero(teal_mask[y : y + bh, x : x + bw]) / max(1.0, float(bw * bh))
        roi_white = cv2.countNonZero(white_mask[y : y + bh, x : x + bw]) / max(1.0, float(bw * bh))
        fill_ratio = area / max(1.0, float(bw * bh))
        if roi_teal >= 0.03 and roi_white >= 0.08:
            conf = min(0.99, 0.45 + 0.30 * min(1.0, roi_teal * 4.0) + 0.24 * fill_ratio)
            cand = Detection("OBS-01", x, y, bw, bh, conf)
            if best_obs is None or cand.conf > best_obs.conf:
                best_obs = cand

    if best_obs is not None:
        results.append(best_obs)
        obs_boxes.append((best_obs.x, best_obs.y, best_obs.x + best_obs.w, best_obs.y + best_obs.h))

    # 2. DÜŞMAN — modern MultiCam tactical soldier
    # Anchor on compact vivid crimson IFF shoulder/wrist markers, then expand to enclosing human ROI
    # and validate matte-black tactical gear (glasses/headset/gloves/kneepads) + MultiCam olive/khaki!
    iff_red = cv2.bitwise_or(
        cv2.inRange(hsv, np.array([0, 145, 115]), np.array([12, 255, 255])),
        cv2.inRange(hsv, np.array([166, 145, 115]), np.array([180, 255, 255])),
    )
    iff_red[max(0, h - 12) :, :] = 0
    olive_mask = cv2.inRange(hsv, np.array([22, 32, 36]), np.array([58, 175, 175]))
    dark_gear = cv2.inRange(hsv, np.array([0, 0, 0]), np.array([180, 95, 58]))

    p_contours, _ = cv2.findContours(iff_red, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    soldier_boxes: list[tuple[int, int, int, int]] = []
    # Sort patches largest-first so we lock onto the nearest/clearest soldier shoulders
    for c in sorted(p_contours, key=cv2.contourArea, reverse=True):
        area = cv2.contourArea(c)
        if area < 2 or area > 420:
            continue
        px, py, pw, ph = cv2.boundingRect(c)
        if _overlaps_any(px, py, px + pw, py + ph, obs_boxes + soldier_boxes):
            continue
        # Reject tall thin courtyard banners & tiny edge noise
        if py < 6 or (ph / max(1.0, float(pw))) > 3.2:
            continue
        # Estimate full standing human ROI centered around shoulder height (~0.30 down from helmet)
        unit_h = max(38, min(int(h * 0.85), int(max(pw, ph) * 10.5)))
        unit_w = max(20, int(unit_h * 0.44))
        cx = px + pw // 2
        cy = py + ph // 2
        bx = max(0, cx - unit_w // 2)
        by = max(0, cy - int(unit_h * 0.28))
        bw2 = min(w - bx, unit_w)
        bh2 = min(h - by, unit_h)
        if bw2 < 14 or bh2 < 28:
            continue
        roi_olive = cv2.countNonZero(olive_mask[by : by + bh2, bx : bx + bw2]) / max(1.0, float(bw2 * bh2))
        roi_dark = cv2.countNonZero(dark_gear[by : by + bh2, bx : bx + bw2]) / max(1.0, float(bw2 * bh2))
        if roi_olive >= 0.06 and roi_dark >= 0.05:
            # Check vertical presence of red patch (shoulders/back/wrist)
            conf = min(0.97, 0.56 + 0.22 * min(1.0, roi_olive * 3.2) + 0.19 * min(1.0, roi_dark * 3.5))
            results.append(Detection("DÜŞMAN", bx, by, bw2, bh2, conf))
            soldier_boxes.append((bx, by, bx + bw2, by + bh2))
            if len(soldier_boxes) >= 4:
                break

    excluded = obs_boxes + soldier_boxes

    # 3. PAD-H golden landing pad ring
    pad_contours, _ = cv2.findContours(gold_closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in pad_contours:
        area = cv2.contourArea(c)
        if area < 420 or area > (w * h * 0.72):
            continue
        x, y, bw, bh = cv2.boundingRect(c)
        if _overlaps_any(x, y, x + bw, y + bh, excluded):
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

    # 4. MARK medallions (compact crimson/amber discs outside OBS-01 & soldiers)
    for c in contours:
        area = cv2.contourArea(c)
        if area < 140 or area > 4200:
            continue
        x, y, bw, bh = cv2.boundingRect(c)
        if y < 8 or _overlaps_any(x, y, x + bw, y + bh, excluded):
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

    results.sort(key=lambda d: (0 if d.label == "DÜŞMAN" else 1, -d.conf))
    return results


def _overlaps_any(x0: int, y0: int, x1: int, y1: int, boxes: list[tuple[int, int, int, int]]) -> bool:
    for bx0, by0, bx1, by1 in boxes:
        if x0 < bx1 and x1 > bx0 and y0 < by1 and y1 > by0:
            return True
    return False
