"""Custom HD PySide6 widgets for the Bones Desktop Control Panel."""

from __future__ import annotations

from collections import deque
import math
from pathlib import Path
import time

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import (
    QBrush,
    QColor,
    QFont,
    QImage,
    QLinearGradient,
    QPainter,
    QPainterPath,
    QPen,
    QPixmap,
    QPolygonF,
)
from PySide6.QtWidgets import QWidget

from bones_sim import config
from bones_sim.gui_theme import SNAPSHOT_DIR, UI_ASSETS_DIR
from bones_sim.path_planner import plan_path
from bones_sim.vision import Detection, detect_landmarks

class StatusBarWidget(QWidget):
    """HD shaded status bar with subtle sheen, crisp border, and centered text."""

    def __init__(self, fill_hex: str, text: str, parent=None) -> None:
        super().__init__(parent)
        self.setFixedHeight(19)
        self._value = 0.0
        self._color = QColor(fill_hex)
        self._text = text

    def set_state(self, value: float, text: str, fill_hex: str | None = None) -> None:
        self._value = max(0.0, min(100.0, float(value)))
        self._text = text
        if fill_hex is not None:
            self._color = QColor(fill_hex)
        self.update()

    def paintEvent(self, event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        r = QRectF(0.5, 0.5, self.width() - 1.0, self.height() - 1.0)

        # Dark recessed trough
        p.setBrush(QBrush(QColor("#141618")))
        p.setPen(QPen(QColor("#3c424a"), 1.0))
        p.drawRoundedRect(r, 2.5, 2.5)

        # Shaded fill chunk with subtle metallic top highlight
        if self._value > 0.2:
            fw = max(4.0, (self.width() - 2.0) * (self._value / 100.0))
            fr = QRectF(1.0, 1.0, fw, self.height() - 2.0)
            grad = QLinearGradient(0, fr.top(), 0, fr.bottom())
            grad.setColorAt(0.0, self._color.lighter(126))
            grad.setColorAt(0.52, self._color)
            grad.setColorAt(1.0, self._color.darker(128))
            p.setBrush(QBrush(grad))
            p.setPen(Qt.NoPen)
            p.drawRoundedRect(fr, 2.0, 2.0)

        # Crisp text with subtle dark drop-shadow for high legibility
        font = QFont("Noto Sans", 8.5, QFont.Bold)
        p.setFont(font)
        p.setPen(QColor(0, 0, 0, 200))
        p.drawText(QRectF(1.0, 1.0, self.width(), self.height()), Qt.AlignCenter, self._text)
        p.setPen(QColor("#f4f6f9"))
        p.drawText(QRectF(0.0, 0.0, self.width(), self.height()), Qt.AlignCenter, self._text)
        p.end()


class MarkStatusWidget(QWidget):
    """Görsel işaretleme / gözlem beacon'ı durum göstergesi (LED + halka efekti)."""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setFixedHeight(86)
        self.setMinimumWidth(250)
        self._active = False
        self._mark_ts = 0.0

    def set_active(self, active: bool) -> None:
        if active and not self._active:
            self._mark_ts = time.monotonic()
        self._active = bool(active)
        self.update()

    def paintEvent(self, event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(self.rect(), QColor("#141619"))

        body = QRectF(16, 12, w - 32, h - 52)
        grad = QLinearGradient(0, body.top(), 0, body.bottom())
        grad.setColorAt(0.0, QColor("#2d3d40"))
        grad.setColorAt(0.45, QColor("#1f2a2c"))
        grad.setColorAt(1.0, QColor("#14191b"))
        p.setBrush(QBrush(grad))
        p.setPen(QPen(QColor("#4f6d70"), 1.2))
        p.drawRoundedRect(body, 7, 7)

        # Three observation beacon LEDs (status indicator only)
        age = time.monotonic() - self._mark_ts
        pulse = 0.5 + 0.5 * math.sin(time.monotonic() * 7.0)
        for i in range(3):
            cx = 46.0 + i * 44.0
            cy = 34.0
            lit = self._active and (i == 1 or pulse > 0.35)
            p.setBrush(QColor("#5ad6c8") if lit else QColor("#243134"))
            p.setPen(QPen(QColor("#75c9c0" if lit else "#425054"), 1.0))
            p.drawEllipse(QPointF(cx, cy), 11.0, 11.0)
            if self._active and age < 2.4:
                a = max(0.0, 1.0 - age / 2.4)
                p.setBrush(Qt.NoBrush)
                p.setPen(QPen(QColor(90, 214, 200, int(150 * a)), 1.4))
                p.drawEllipse(QPointF(cx, cy), 11.0 + (1.0 - a) * 12.0, 11.0 + (1.0 - a) * 12.0)

        p.setPen(QColor("#dce8e8"))
        p.setFont(QFont("DejaVu Sans Mono", 9, QFont.Bold))
        status = "BEACON AKTİF" if self._active else "BEACON HAZIR"
        p.drawText(QRectF(16, h - 42, w - 32, 20), Qt.AlignVCenter | Qt.AlignLeft, status)
        if self._active:
            p.setBrush(QColor("#4ab3a7"))
            p.setPen(Qt.NoPen)
            p.drawRoundedRect(QRectF(16, h - 22, w - 32, 8), 3, 3)
        p.end()


class MagazineWidget(QWidget):
    """Mühimmat şarj durumu ve ateş flaşı gösterici (kurşun / kamikaze magazin)."""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setFixedHeight(86)
        self.setMinimumWidth(250)
        self._ammo = 6
        self._capacity = 6
        self._reloading = False
        self._last_shot_ts = 0.0

    def set_ammo(self, ammo: int, capacity: int, reloading: bool = False) -> None:
        self._ammo = max(0, int(ammo))
        self._capacity = max(1, int(capacity))
        self._reloading = bool(reloading)
        self.update()

    def register_shot(self) -> None:
        self._last_shot_ts = time.monotonic()
        self.update()

    def paintEvent(self, event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(self.rect(), QColor("#141619"))

        now = time.monotonic()
        shot_age = now - self._last_shot_ts
        flash_t = max(0.0, 1.0 - shot_age / 0.28) if shot_age < 0.28 else 0.0
        kick_y = int(round(3.0 * flash_t))

        body = QRectF(14, 10 + kick_y, w - 28, h - 42)
        grad = QLinearGradient(0, body.top(), 0, body.bottom())
        grad.setColorAt(0.0, QColor("#2a3239"))
        grad.setColorAt(0.5, QColor("#1b2126"))
        grad.setColorAt(1.0, QColor("#13171b"))
        p.setBrush(QBrush(grad))
        border_col = QColor(255, 168, 72) if flash_t > 0.15 else QColor("#495663")
        p.setPen(QPen(border_col, 1.4 if flash_t > 0.15 else 1.1))
        p.drawRoundedRect(body, 6, 6)

        # Individual stylized charge / cartridge cells
        slots = max(1, min(12, self._capacity))
        pad_x = 10.0
        gap = 5.0
        cell_w = max(8.0, (body.width() - pad_x * 2.0 - gap * (slots - 1)) / slots)
        cell_h = body.height() - 16.0
        pulse = 0.5 + 0.5 * math.sin(now * 9.0)
        for i in range(slots):
            cx = body.left() + pad_x + i * (cell_w + gap)
            cy = body.top() + 8.0
            cell_rect = QRectF(cx, cy, cell_w, cell_h)
            if self._reloading:
                a = int(95 + 115 * pulse)
                p.setBrush(QColor(74, 142, 212, a))
                p.setPen(QPen(QColor("#78b4f0"), 1.0))
            elif i < self._ammo:
                cg = QLinearGradient(cx, cy, cx, cy + cell_h)
                cg.setColorAt(0.0, QColor("#ffd07a"))
                cg.setColorAt(0.35, QColor("#d98b32"))
                cg.setColorAt(1.0, QColor("#7a4a18"))
                p.setBrush(QBrush(cg))
                p.setPen(QPen(QColor("#ffe2a8"), 0.8))
            else:
                p.setBrush(QColor("#111418"))
                p.setPen(QPen(QColor("#363d45"), 0.9))
            p.drawRoundedRect(cell_rect, 2.5, 2.5)

        # Progress bar below magazine body (no label overlap!)
        fill = max(0.0, min(1.0, self._ammo / max(1, self._capacity)))
        track = QRectF(14, h - 26, w - 28, 6)
        p.setBrush(QColor("#1e2328"))
        p.setPen(Qt.NoPen)
        p.drawRoundedRect(track, 2.5, 2.5)
        bar_w = track.width() * (pulse if self._reloading else fill)
        bar = QRectF(track.left(), track.top(), bar_w, track.height())
        if self._reloading:
            p.setBrush(QBrush(QColor("#4a90d9")))
        elif self._ammo > 0:
            p.setBrush(QBrush(QColor("#e5a23e")))
        else:
            p.setBrush(QBrush(QColor("#6e4320")))
        p.drawRoundedRect(bar, 2.5, 2.5)

        # Crisp status line cleanly below bar
        p.setPen(QColor("#dce4ec"))
        p.setFont(QFont("DejaVu Sans Mono", 8.5, QFont.Bold))
        p.drawText(QRectF(14, h - 18, (w - 28) * 0.58, 16), Qt.AlignVCenter | Qt.AlignLeft, f"ŞARJÖR {self._ammo}/{self._capacity}")
        if self._reloading:
            p.setPen(QColor("#7fb3e8"))
            p.drawText(QRectF(14, h - 18, w - 28, 16), Qt.AlignVCenter | Qt.AlignRight, "DOLUYOR...")
        elif self._ammo <= 0:
            p.setPen(QColor("#f08a6c"))
            p.drawText(QRectF(14, h - 18, w - 28, 16), Qt.AlignVCenter | Qt.AlignRight, "BOŞ")
        else:
            p.setPen(QColor("#99a6b3"))
            p.drawText(QRectF(14, h - 18, w - 28, 16), Qt.AlignVCenter | Qt.AlignRight, "HAZIR")

        # Subtle orange-white muzzle flash glow on virtual shot
        if flash_t > 0.02:
            p.setBrush(QColor(255, 198, 96, int(145 * flash_t)))
            p.setPen(Qt.NoPen)
            p.drawEllipse(QPointF(w - 24.0, body.center().y()), 16.0 + 18.0 * (1.0 - flash_t), 10.0 + 8.0 * flash_t)
            p.setBrush(QColor(255, 248, 220, int(195 * flash_t)))
            p.drawEllipse(QPointF(w - 24.0, body.center().y()), 7.0, 5.0)
        p.end()


class BonesPortraitWidget(QWidget):
    """HD portrait displaying the actual 3D Gazebo render of our Bones UAV."""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setFixedSize(82, 82)
        self.armed = False
        self._pixmap: QPixmap | None = None
        img_path = UI_ASSETS_DIR / "bones_portrait.png"
        if img_path.exists():
            pm = QPixmap(str(img_path))
            if not pm.isNull():
                self._pixmap = pm

    def set_armed(self, armed: bool) -> None:
        if self.armed != armed:
            self.armed = armed
            self.update()

    def paintEvent(self, event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setRenderHint(QPainter.SmoothPixmapTransform)

        rect = QRectF(1.0, 1.0, self.width() - 2.0, self.height() - 2.0)
        clip = QPainterPath()
        clip.addRoundedRect(rect, 4.0, 4.0)
        p.setClipPath(clip)

        if self._pixmap is not None:
            p.drawPixmap(rect, self._pixmap, QRectF(self._pixmap.rect()))
        else:
            p.fillRect(rect, QColor("#2a2622"))
            p.setPen(QColor("#d2d7de"))
            p.drawText(rect, Qt.AlignCenter, "BONES")

        # Subtle bottom gradient badge with callsign
        grad = QLinearGradient(0, self.height() - 22, 0, self.height())
        grad.setColorAt(0.0, QColor(14, 15, 17, 0))
        grad.setColorAt(1.0, QColor(14, 15, 17, 215))
        p.fillRect(QRectF(0, self.height() - 22, self.width(), 22), QBrush(grad))
        p.setPen(QColor("#f0ece4"))
        p.setFont(QFont("Noto Sans", 7.5, QFont.Bold))
        p.drawText(QRectF(4, self.height() - 16, self.width() - 8, 14), Qt.AlignCenter, "BONES · BN-01")

        p.setClipping(False)
        # Beveled bronze/steel status border
        border_col = QColor("#b88c42") if self.armed else QColor("#4d545e")
        p.setPen(QPen(border_col, 2.0))
        p.setBrush(Qt.NoBrush)
        p.drawRoundedRect(rect, 4.0, 4.0)
        p.end()


class AerialMiniMapWidget(QWidget):
    """HD interactive top-down aerial map rendered from the actual Gazebo Citadel Valley."""

    route_changed = Signal()
    mark_target_changed = Signal(float, float)
    attack_target_changed = Signal(float, float)

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumSize(316, 316)
        self.setCursor(Qt.CrossCursor)
        self.setMouseTracking(True)
        self.waypoints: list[dict] = []
        self.mark_target: tuple[float, float] | None = None
        self.attack_target: tuple[float, float] | None = None
        self.nav_target_marker: tuple[float, float] | None = None
        self.nav_target_active = False
        self.telemetry: dict = {}
        self.enemy_alert_active = False
        self.default_alt = 4.2
        self.stay_safe = True
        self.hover_world: tuple[float, float] | None = None
        self._drag_idx: int | None = None
        self.setToolTip("Sol tık: nokta ekle · Sürükle: taşı · Sağ tık: noktayı sil / geri al · Shift + sol tık: işaret ve kamikaze hedefi")

        self._map_pixmap: QPixmap | None = None
        map_path = UI_ASSETS_DIR / "citadel_map.png"
        if map_path.exists():
            pm = QPixmap(str(map_path))
            if not pm.isNull():
                self._map_pixmap = pm

    def _map_rect(self) -> QRectF:
        # Preserve exact square 1:1 world aspect so coordinates match Gazebo pixel-for-pixel
        side = min(self.width(), self.height())
        ox = (self.width() - side) / 2.0
        oy = (self.height() - side) / 2.0
        return QRectF(ox, oy, side, side)

    def _to_px(self, wx: float, wy: float) -> QPointF:
        b = config.BASE_MAP_FEATURES["bounds"]
        mr = self._map_rect()
        nx = (wx - b["xmin"]) / (b["xmax"] - b["xmin"])
        ny = (b["ymax"] - wy) / (b["ymax"] - b["ymin"])
        return QPointF(mr.left() + nx * mr.width(), mr.top() + ny * mr.height())

    def _to_world(self, px: float, py: float) -> tuple[float, float]:
        b = config.BASE_MAP_FEATURES["bounds"]
        mr = self._map_rect()
        nx = (px - mr.left()) / max(1.0, mr.width())
        ny = (py - mr.top()) / max(1.0, mr.height())
        wx = b["xmin"] + nx * (b["xmax"] - b["xmin"])
        wy = b["ymax"] - ny * (b["ymax"] - b["ymin"])
        if self.stay_safe:
            wx = max(-31.0, min(30.0, wx))
            wy = max(-18.0, min(28.0, wy))
        return round(wx, 1), round(wy, 1)

    def _find_wp_at(self, px: float, py: float, radius: float = 12.0) -> int | None:
        best_i = None
        best_d = radius
        for i, wp in enumerate(self.waypoints):
            pt = self._to_px(float(wp["x"]), float(wp["y"]))
            d = math.hypot(px - pt.x(), py - pt.y())
            if d <= best_d:
                best_d = d
                best_i = i
        return best_i

    def mouseMoveEvent(self, event) -> None:
        px, py = event.position().x(), event.position().y()
        self.hover_world = self._to_world(px, py)
        if self._drag_idx is not None and 0 <= self._drag_idx < len(self.waypoints):
            wx, wy = self.hover_world
            self.waypoints[self._drag_idx]["x"] = wx
            self.waypoints[self._drag_idx]["y"] = wy
            self.route_changed.emit()
            self.setCursor(Qt.ClosedHandCursor)
        else:
            hit = self._find_wp_at(px, py)
            self.setCursor(Qt.OpenHandCursor if hit is not None else Qt.CrossCursor)
        self.update()

    def mouseReleaseEvent(self, event) -> None:
        if event.button() == Qt.LeftButton and self._drag_idx is not None:
            self._drag_idx = None
            self.setCursor(Qt.OpenHandCursor)
            self.route_changed.emit()
            self.update()

    def leaveEvent(self, event) -> None:
        self.hover_world = None
        self._drag_idx = None
        self.update()

    def mousePressEvent(self, event) -> None:
        px, py = event.position().x(), event.position().y()
        if event.button() == Qt.LeftButton and (event.modifiers() & Qt.ShiftModifier):
            wx, wy = self._to_world(px, py)
            self.mark_target = (wx, wy)
            self.mark_target_changed.emit(wx, wy)
            self.attack_target = (wx, wy)
            self.attack_target_changed.emit(wx, wy)
            self.update()
            return
        hit = self._find_wp_at(px, py)
        if event.button() == Qt.LeftButton:
            if hit is not None:
                self._drag_idx = hit
                self.setCursor(Qt.ClosedHandCursor)
                return
            wx, wy = self._to_world(px, py)
            wp_id = f"WP-{len(self.waypoints) + 1:02d}"
            self.waypoints.append({"id": wp_id, "x": wx, "y": wy, "z": self.default_alt, "mark": True})
            self.route_changed.emit()
            self.update()
        elif event.button() == Qt.RightButton:
            if hit is not None:
                self.waypoints.pop(hit)
                self.route_changed.emit()
                self.update()
            elif self.waypoints:
                self.waypoints.pop()
                self.route_changed.emit()
                self.update()

    def paintEvent(self, event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setRenderHint(QPainter.SmoothPixmapTransform)

        p.fillRect(self.rect(), QColor("#151719"))
        mr = self._map_rect()

        # Draw real 3D Gazebo overhead satellite render
        if self._map_pixmap is not None:
            p.drawPixmap(mr, self._map_pixmap, QRectF(self._map_pixmap.rect()))
        else:
            p.fillRect(mr, QColor("#364526"))

        # Subtle tactical coordinate grid (20 m spacing, low opacity so real terrain shines)
        p.setPen(QPen(QColor(255, 255, 255, 24), 1.0))
        for coord in (-20, 0, 20):
            p1 = self._to_px(coord, -44)
            p2 = self._to_px(coord, 44)
            p.drawLine(p1, p2)
            p3 = self._to_px(-44, coord)
            p4 = self._to_px(44, coord)
            p.drawLine(p3, p4)

        # Live flight trail with crisp dark backing
        trail = self.telemetry.get("trail", [])
        if len(trail) > 1:
            path = QPainterPath()
            first = self._to_px(trail[0][0], trail[0][1])
            path.moveTo(first)
            for pt_w in trail[1:]:
                path.lineTo(self._to_px(pt_w[0], pt_w[1]))
            p.setBrush(Qt.NoBrush)
            p.setPen(QPen(QColor(0, 0, 0, 120), 3.2))
            p.drawPath(path)
            p.setPen(QPen(QColor("#69d2e8"), 1.8))
            p.drawPath(path)

        # Live Lidar 360° scan hits (world XY metres)
        lidar_pts = (self.telemetry.get("sensors") or {}).get("lidar_points", []) or []
        if lidar_pts:
            p.setBrush(QBrush(QColor(255, 118, 66, 220)))
            p.setPen(QPen(QColor(20, 12, 10, 180), 0.7))
            for lx, ly in lidar_pts:
                lpt = self._to_px(float(lx), float(ly))
                p.drawEllipse(lpt, 2.3, 2.3)

        # Safe observation / visual marking beacon ring (translucent, no target crosshair)
        if self.mark_target is not None:
            ax, ay = self._to_px(*self.mark_target)
            pulse = 0.5 + 0.5 * math.sin(time.monotonic() * 4.0)
            p.setBrush(QBrush(QColor(90, 214, 200, int(35 + 35 * pulse))))
            p.setPen(QPen(QColor("#6fe0d2"), 1.8))
            p.drawEllipse(QPointF(ax, ay), 12 + 4 * pulse, 12 + 4 * pulse)
            p.setBrush(QBrush(QColor("#e8d474", 220)))
            p.setPen(QPen(QColor("#1c2220"), 1.0))
            p.drawEllipse(QPointF(ax, ay), 3.0, 3.0)

        # Independent Target_Marker beacon on minimap (cyan sphere + amber ring)
        if self.nav_target_marker is not None:
            tpt = self._to_px(*self.nav_target_marker)
            tx, ty = tpt.x(), tpt.y()
            pulse = 0.5 + 0.5 * math.sin(time.monotonic() * 4.5)
            alpha = 180 if self.nav_target_active else 110
            p.setBrush(QBrush(QColor(34, 210, 240, int(alpha * 0.45))))
            p.setPen(QPen(QColor(250, 198, 60, alpha), 1.8))
            p.drawEllipse(QPointF(tx, ty), 8.5 + 3.5 * pulse, 8.5 + 3.5 * pulse)
            p.setBrush(QBrush(QColor(46, 232, 255, 235)))
            p.setPen(Qt.NoPen)
            p.drawEllipse(QPointF(tx, ty), 3.6, 3.6)
            p.setPen(QColor("#a8f4ff"))
            p.setFont(QFont("DejaVu Sans Mono", 6.5, QFont.Bold))
            p.drawText(QPointF(tx + 9, ty - 6), "TARGET")

        # Kamikaze attack target marker (pulsing red crosshair on the map)
        if self.attack_target is not None:
            ax, ay = self._to_px(*self.attack_target)
            pulse = 0.5 + 0.5 * math.sin(time.monotonic() * 5.0)
            p.setBrush(QBrush(QColor(232, 56, 56, int(120 + 80 * pulse))))
            p.setPen(QPen(QColor("#ff9b9b"), 2.0))
            p.drawEllipse(QPointF(ax, ay), 14 + 5 * pulse, 14 + 5 * pulse)
            p.setBrush(QBrush(QColor(255, 235, 235, 230)))
            p.setPen(Qt.NoPen)
            p.drawLine(QPointF(ax - 20, ay), QPointF(ax - 7, ay))
            p.drawLine(QPointF(ax + 7, ay), QPointF(ax + 20, ay))
            p.drawLine(QPointF(ax, ay - 20), QPointF(ax, ay - 7))
            p.drawLine(QPointF(ax, ay + 7), QPointF(ax, ay + 20))

        # Stylized armored soldier markers on minimap (red squares/diamonds)
        for sol in config.BASE_MAP_FEATURES.get("soldiers", []):
            spt = self._to_px(float(sol["x"]), float(sol["y"]))
            dm = QPolygonF([
                QPointF(spt.x(), spt.y() - 5.2),
                QPointF(spt.x() + 5.2, spt.y()),
                QPointF(spt.x(), spt.y() + 5.2),
                QPointF(spt.x() - 5.2, spt.y()),
            ])
            p.setBrush(QBrush(QColor("#e83838" if self.enemy_alert_active else "#a62b2b")))
            p.setPen(QPen(QColor("#240909"), 1.2))
            p.drawPolygon(dm)

        # Drawn autonomous route + A* collision-free detour preview
        if self.waypoints:
            pos = self.telemetry.get("position", {"x": 0.0, "y": 0.0})
            start_xy = (float(pos.get("x", 0.0)), float(pos.get("y", 0.0)))
            astar_pts: list[tuple[float, float]] = [start_xy]
            cur_xy = start_xy
            for wp in self.waypoints:
                seg = plan_path(cur_xy, (float(wp["x"]), float(wp["y"])), float(wp.get("z", self.default_alt)))
                astar_pts.extend(seg)
                cur_xy = (float(wp["x"]), float(wp["y"]))

            # Smooth A* obstacle-avoiding route (emerald-cyan dashed)
            ap = QPainterPath()
            ap.moveTo(self._to_px(astar_pts[0][0], astar_pts[0][1]))
            for ax, ay in astar_pts[1:]:
                ap.lineTo(self._to_px(ax, ay))
            p.setBrush(Qt.NoBrush)
            p.setPen(QPen(QColor(0, 0, 0, 165), 3.2, Qt.DashLine))
            p.drawPath(ap)
            p.setPen(QPen(QColor("#f5de62"), 1.75, Qt.DashLine))
            p.drawPath(ap)

            # Small hollow markers at A* detour corners
            user_set = {(round(float(w["x"]), 1), round(float(w["y"]), 1)) for w in self.waypoints}
            for ax, ay in astar_pts[1:]:
                if (round(ax, 1), round(ay, 1)) not in user_set:
                    apt = self._to_px(ax, ay)
                    p.setBrush(QBrush(QColor("#4fd8a6")))
                    p.setPen(QPen(QColor("#0f241c"), 1.0))
                    p.drawEllipse(apt, 3.0, 3.0)

            for idx, wp in enumerate(self.waypoints):
                pt = self._to_px(wp["x"], wp["y"])
                dm = QPolygonF([
                    QPointF(pt.x(), pt.y() - 6.0),
                    QPointF(pt.x() + 6.0, pt.y()),
                    QPointF(pt.x(), pt.y() + 6.0),
                    QPointF(pt.x() - 6.0, pt.y()),
                ])
                p.setBrush(QBrush(QColor("#f7df59")))
                p.setPen(QPen(QColor("#1c170b"), 1.3))
                p.drawPolygon(dm)

                # Pill label for crisp index readability over roofs or courtyard
                lbl = str(idx + 1)
                bx, by = pt.x() + 7, pt.y() - 12
                p.setBrush(QBrush(QColor(16, 18, 20, 210)))
                p.setPen(QPen(QColor("#8c7c32"), 0.8))
                p.drawRoundedRect(QRectF(bx, by, 14 if len(lbl) == 1 else 18, 12), 2.0, 2.0)
                p.setPen(QColor("#fff7c2"))
                p.setFont(QFont("Noto Sans", 7.0, QFont.Bold))
                p.drawText(QRectF(bx, by, 14 if len(lbl) == 1 else 18, 12), Qt.AlignCenter, lbl)

        # Live Bones UAV heading chevron (crisp white-rimmed cyan craft arrow)
        pos = self.telemetry.get("position", {"x": 0.0, "y": 0.0})
        yaw_deg = float(self.telemetry.get("attitude", {}).get("yaw_deg", 25.0))
        dpt = self._to_px(float(pos.get("x", 0.0)), float(pos.get("y", 0.0)))
        p.save()
        p.translate(dpt)
        p.rotate(-yaw_deg)
        chev = QPolygonF([QPointF(10, 0), QPointF(-7, -6), QPointF(-3.5, 0), QPointF(-7, 6)])
        p.setBrush(QBrush(QColor("#4ad8f0")))
        p.setPen(QPen(QColor("#0d1216"), 1.6))
        p.drawPolygon(chev)
        p.restore()

        # Subtle HUD badges: North indicator (top-left), scale bar (bottom-right), cursor XY (bottom-left)
        # Top-left compass badge
        p.setBrush(QBrush(QColor(16, 18, 20, 205)))
        p.setPen(QPen(QColor("#525962"), 1.0))
        p.drawRoundedRect(QRectF(mr.left() + 6, mr.top() + 6, 30, 18), 2.5, 2.5)
        p.setPen(QColor("#eef2f6"))
        p.setFont(QFont("Noto Sans", 7.5, QFont.Bold))
        p.drawText(QRectF(mr.left() + 6, mr.top() + 6, 30, 18), Qt.AlignCenter, "▲ K")

        # Bottom-right 10m scale bar
        px_per_m = mr.width() / 88.0
        bar_px = 10.0 * px_per_m
        sx = mr.right() - bar_px - 10
        sy = mr.bottom() - 12
        p.setBrush(QBrush(QColor(16, 18, 20, 195)))
        p.setPen(Qt.NoPen)
        p.drawRoundedRect(QRectF(sx - 5, sy - 11, bar_px + 10, 18), 2.5, 2.5)
        p.setPen(QPen(QColor("#e8edf2"), 1.8))
        p.drawLine(QPointF(sx, sy), QPointF(sx + bar_px, sy))
        p.drawLine(QPointF(sx, sy - 3), QPointF(sx, sy + 2))
        p.drawLine(QPointF(sx + bar_px, sy - 3), QPointF(sx + bar_px, sy + 2))
        p.setFont(QFont("Noto Sans", 6.8, QFont.Bold))
        p.drawText(QRectF(sx, sy - 11, bar_px, 10), Qt.AlignCenter, "10 m")

        # Bottom-left live cursor coordinates
        if self.hover_world is not None:
            ctext = f"X:{self.hover_world[0]:5.1f}  Y:{self.hover_world[1]:5.1f}"
            p.setBrush(QBrush(QColor(16, 18, 20, 205)))
            p.setPen(QPen(QColor("#484f58"), 0.8))
            p.drawRoundedRect(QRectF(mr.left() + 6, mr.bottom() - 22, 104, 16), 2.5, 2.5)
            p.setPen(QColor("#d4dbe2"))
            p.setFont(QFont("DejaVu Sans Mono", 7.0))
            p.drawText(QRectF(mr.left() + 8, mr.bottom() - 22, 100, 16), Qt.AlignCenter, ctext)

        # Crisp outer frame
        p.setBrush(Qt.NoBrush)
        p.setPen(QPen(QColor("#4a5058"), 1.2))
        p.drawRect(QRectF(mr.left() + 0.5, mr.top() + 0.5, mr.width() - 1.0, mr.height() - 1.0))
        p.end()


class LiveChartWidget(QWidget):
    """Zero-dependency HD scrolling telemetry chart (matte charcoal utility aesthetic)."""

    def __init__(self, title: str, unit: str, color_hex: str, y_min: float = 0.0, y_max: float = 10.0, maxlen: int = 90, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(98)
        self._title = title
        self._unit = unit
        self._color = QColor(color_hex)
        self._base_min = float(y_min)
        self._base_max = float(y_max)
        self._data: deque[float] = deque(maxlen=maxlen)

    def push(self, value: float) -> None:
        self._data.append(float(value))
        self.update()

    def clear(self) -> None:
        self._data.clear()
        self.update()

    def paintEvent(self, event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = float(self.width()), float(self.height())
        r = QRectF(0.5, 0.5, w - 1.0, h - 1.0)
        p.fillRect(r, QColor("#15181b"))

        pad_l, pad_r, pad_t, pad_b = 42.0, 8.0, 22.0, 8.0
        cw = max(10.0, w - pad_l - pad_r)
        ch = max(10.0, h - pad_t - pad_b)

        # Dynamic scaling with nice floor/ceiling padding
        if self._data:
            dmin = min(self._base_min, min(self._data))
            dmax = self._base_max if self._unit == "%" else max(self._base_max, max(self._data) * 1.10)
            if dmax - dmin < 0.5:
                dmax = dmin + 1.0
            cur = self._data[-1]
        else:
            dmin, dmax, cur = self._base_min, self._base_max, 0.0

        # Subtle horizontal grid lines + left axis labels
        p.setFont(QFont("DejaVu Sans Mono", 6.8))
        for i in range(4):
            frac = i / 3.0
            gy = pad_t + ch * (1.0 - frac)
            gv = dmin + (dmax - dmin) * frac
            p.setPen(QPen(QColor("#262b31"), 1.0))
            p.drawLine(QPointF(pad_l, gy), QPointF(pad_l + cw, gy))
            p.setPen(QColor("#7e8690"))
            fmt = f"{gv:.0f}" if dmax >= 50 else f"{gv:.1f}"
            p.drawText(QRectF(2.0, gy - 6.0, pad_l - 6.0, 12.0), Qt.AlignRight | Qt.AlignVCenter, fmt)

        # Plot polyline + soft translucent area fill
        if len(self._data) > 1:
            n = len(self._data)
            pts: list[QPointF] = []
            for idx, val in enumerate(self._data):
                px = pad_l + (idx / max(1, n - 1)) * cw
                py = pad_t + (1.0 - (val - dmin) / max(1e-6, dmax - dmin)) * ch
                pts.append(QPointF(px, max(pad_t, min(pad_t + ch, py))))
            line_path = QPainterPath()
            line_path.moveTo(pts[0])
            for pt in pts[1:]:
                line_path.lineTo(pt)
            fill_path = QPainterPath(line_path)
            fill_path.lineTo(pts[-1].x(), pad_t + ch)
            fill_path.lineTo(pts[0].x(), pad_t + ch)
            fill_path.closeSubpath()
            fc = QColor(self._color)
            fc.setAlpha(46)
            p.fillPath(fill_path, QBrush(fc))
            p.setBrush(Qt.NoBrush)
            p.setPen(QPen(self._color, 1.8))
            p.drawPath(line_path)
            # Current dot
            p.setBrush(QBrush(self._color))
            p.setPen(QPen(QColor("#111315"), 1.0))
            p.drawEllipse(pts[-1], 2.8, 2.8)

        # Header title + live readout
        p.setPen(QColor("#c7cdd5"))
        p.setFont(QFont("Noto Sans", 8.0, QFont.Bold))
        p.drawText(QRectF(8, 3, w * 0.55, 16), Qt.AlignLeft | Qt.AlignVCenter, self._title)
        p.setPen(self._color.lighter(115))
        p.setFont(QFont("DejaVu Sans Mono", 8.2, QFont.Bold))
        vfmt = f"{cur:.0f} {self._unit}" if dmax >= 100 else f"{cur:.1f} {self._unit}"
        p.drawText(QRectF(w * 0.45, 3, w * 0.55 - 8, 16), Qt.AlignRight | Qt.AlignVCenter, vfmt)

        p.setBrush(Qt.NoBrush)
        p.setPen(QPen(QColor("#3c424a"), 1.0))
        p.drawRect(r)
        p.end()



class CameraHudWidget(QWidget):
    """Canlı FPV / Gimbal kamera görüntüsü + OpenCV OBS-01 algılama ve havacılık HUD."""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumSize(420, 220)
        self._pixmap: QPixmap | None = None
        self._last_qimg: QImage | None = None
        self._telemetry: dict = {}
        self._cam_label = "FPV (BURUN)"
        self.detect_enabled = True
        self.tracking_active = False
        self._detections: list[Detection] = []
        self._det_box: tuple[int, int, int, int, float] | None = None  # Primary OBS-01 box for IBVS
        self._frame_size = (480, 270)
        self._mark_seq = 0
        self._mark_flash_start = 0.0
        self._mark_flash_until = 0.0
        self._shot_seq = 0
        self._shot_flash_start = 0.0
        self._shot_flash_until = 0.0
        self._vfx_hud: dict = {"active": False, "flash_alpha": 0.0, "shockwave_r": 0.0,
                               "shockwave_alpha": 0.0, "smoke_alpha": 0.0, "shake_dx": 0.0, "shake_dy": 0.0}
        self._arcade_hud: dict = {"active": False}
        self._arcade_hud_was_active = False
        self._last_det_run_ts = 0.0
        self._vfx_hud_was_active = False

    def set_vfx_hud(self, state: dict) -> None:
        is_act = bool(state.get("active", False))
        self._vfx_hud = state
        if is_act or self._vfx_hud_was_active:
            self._vfx_hud_was_active = is_act
            self.update()

    def set_arcade_hud(self, state: dict) -> None:
        is_act = bool(state.get("active", False))
        self._arcade_hud = state
        if is_act or self._arcade_hud_was_active:
            self._arcade_hud_was_active = is_act
            self.update()

    def _run_detector(self, qimg: QImage) -> tuple[list[Detection], tuple[int, int, int, int, float] | None]:
        """Run modular OpenCV multi-landmark detector (OBS-01, PAD-H, MARK)."""
        try:
            rgb_img = qimg.convertToFormat(QImage.Format_RGB888)
            w, h = rgb_img.width(), rgb_img.height()
            if w < 32 or h < 32:
                return [], None
            self._frame_size = (w, h)
            ptr = rgb_img.constBits()
            arr = np.frombuffer(ptr, dtype=np.uint8, count=rgb_img.sizeInBytes()).reshape((h, rgb_img.bytesPerLine()))
            rgb = arr[:, : w * 3].reshape((h, w, 3))
            dets = detect_landmarks(rgb)
            obs = next((d for d in dets if d.label == "OBS-01"), None)
            obs_box = (obs.x, obs.y, obs.w, obs.h, obs.conf) if obs is not None else None
            return dets, obs_box
        except Exception:
            return [], None

    def set_frame(self, qimg: QImage) -> None:
        self._last_qimg = qimg
        self._pixmap = QPixmap.fromImage(qimg)
        if self.detect_enabled:
            # Decouple OpenCV detection (~5 Hz) from video display (12-15 FPS) for smooth flight feed
            now = time.monotonic()
            if (now - self._last_det_run_ts) >= 0.20:
                self._last_det_run_ts = now
                self._detections, self._det_box = self._run_detector(qimg)
        else:
            self._detections, self._det_box = [], None
        self.update()

    def save_snapshot(self) -> Path | None:
        if self._last_qimg is None:
            return None
        SNAPSHOT_DIR.mkdir(parents=True, exist_ok=True)
        fp = SNAPSHOT_DIR / f"bones_{time.strftime('%Y%m%d_%H%M%S')}.png"
        self.grab().save(str(fp))
        return fp

    def set_camera_label(self, label: str) -> None:
        self._cam_label = label
        self._pixmap = None
        self._detections = []
        self._det_box = None
        self.update()

    def set_telemetry(self, t: dict) -> None:
        self._telemetry = t
        mark = t.get("mark") or {}
        seq = int(mark.get("seq", 0) or 0)
        # Initialise at 0 so the first telemetry frame (seq=0) never fires an effect
        if seq > self._mark_seq and mark.get("active"):
            self._mark_seq = seq
            self._mark_flash_start = time.monotonic()
            self._mark_flash_until = self._mark_flash_start + 1.2
        mun = t.get("munitions") or {}
        shot_seq = int(mun.get("shot_seq", 0) or 0)
        if shot_seq > self._shot_seq:
            self._shot_seq = shot_seq
            self._shot_flash_start = time.monotonic()
            self._shot_flash_until = self._shot_flash_start + 0.22
        self.update()

    def paintEvent(self, event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setRenderHint(QPainter.SmoothPixmapTransform)
        r = QRectF(0.5, 0.5, self.width() - 1.0, self.height() - 1.0)
        p.fillRect(r, QColor("#121417"))

        draw_rect = None
        vfx_state = self._vfx_hud or {}
        sx_jit = float(vfx_state.get("shake_dx", 0.0))
        sy_jit = float(vfx_state.get("shake_dy", 0.0))
        if self._pixmap is not None and not self._pixmap.isNull():
            # FastTransformation cuts per-frame CPU scaling cost on VMware while keeping live flight smooth
            scaled = self._pixmap.scaled(self.size(), Qt.KeepAspectRatio, Qt.FastTransformation)
            ox = (self.width() - scaled.width()) / 2.0 + sx_jit
            oy = (self.height() - scaled.height()) / 2.0 + sy_jit
            draw_rect = QRectF(ox, oy, scaled.width(), scaled.height())
            p.drawPixmap(int(ox), int(oy), scaled)
        else:
            p.setPen(QColor("#8c949e"))
            p.setFont(QFont("Noto Sans", 9.5))
            p.drawText(r, Qt.AlignCenter, f"{self._cam_label} görüntüsü bekleniyor...\n(Gazebo simülasyonu bağlı olduğunda otomatik başlar)")

        # OpenCV multi-object overlay (DÜŞMAN in crisp RED box, OBS-01, PAD-H, MARK)
        enemy_count = 0
        if self.detect_enabled and self._detections and draw_rect is not None:
            fw, fh = self._frame_size
            sx = draw_rect.width() / max(1.0, float(fw))
            sy = draw_rect.height() / max(1.0, float(fh))
            palette = {
                "DÜŞMAN": (QColor("#ff3535"), QColor(92, 12, 12, 235), QColor("#ffe2e2")),
                "OBS-01": (QColor("#4ee0a6"), QColor(14, 34, 26, 220), QColor("#b8ffdf")),
                "PAD-H": (QColor("#e8c456"), QColor(42, 34, 12, 215), QColor("#fff0b5")),
                "MARK": (QColor("#62b8ea"), QColor(12, 28, 42, 215), QColor("#c8ebff")),
            }
            for det in self._detections:
                if det.label == "DÜŞMAN":
                    enemy_count += 1
                rx = draw_rect.left() + det.x * sx
                ry = draw_rect.top() + det.y * sy
                rw = det.w * sx
                rh = det.h * sy
                is_obs_track = self.tracking_active and det.label == "OBS-01"
                col, bg, fg = palette.get(det.label, palette["MARK"])
                if is_obs_track:
                    col, bg, fg = QColor("#f5b942"), QColor(42, 30, 10, 225), QColor("#ffe6a8")
                p.setBrush(Qt.NoBrush)
                pen_w = 2.6 if det.label == "DÜŞMAN" else (2.2 if is_obs_track else 1.7)
                p.setPen(QPen(col, pen_w))
                p.drawRect(QRectF(rx, ry, rw, rh))
                if is_obs_track:
                    p.setPen(QPen(QColor(245, 185, 66, 190), 1.3, Qt.DashLine))
                    p.drawLine(QPointF(self.width() / 2.0, self.height() / 2.0), QPointF(rx + rw / 2.0, ry + rh / 2.0))
                if det.label == "DÜŞMAN":
                    lbl = f"DÜŞMAN ALGILANDI · %{int(round(det.conf * 100))}"
                else:
                    tag = "TAKİP" if is_obs_track else "TESPİT"
                    lbl = f"{det.label} {tag} · %{int(round(det.conf * 100))}"
                bw_lbl = max(116, len(lbl) * 6 + 12)
                lbl_y = max(draw_rect.top(), ry - 16)
                lbl_rect = QRectF(rx, lbl_y, bw_lbl, 15)
                if enemy_count > 0:
                    badge_rect = QRectF(self.width() - 210, 4, 206, 26)
                    if lbl_rect.intersects(badge_rect):
                        lbl_y = min(draw_rect.bottom() - 15, ry + rh + 2)
                        lbl_rect = QRectF(rx, lbl_y, bw_lbl, 15)
                p.fillRect(lbl_rect, bg)
                p.setPen(fg)
                p.setFont(QFont("DejaVu Sans Mono", 6.8, QFont.Bold))
                p.drawText(QRectF(rx + 4, lbl_y, bw_lbl - 6, 15), Qt.AlignVCenter | Qt.AlignLeft, lbl)

        if enemy_count > 0:
            alert_txt = f"⚠ DÜŞMAN ALGILANDI ({enemy_count})"
            p.setBrush(QBrush(QColor(150, 20, 20, 232)))
            p.setPen(QPen(QColor("#ff6b6b"), 1.2))
            p.drawRoundedRect(QRectF(self.width() - 208, 6, 202, 22), 2.5, 2.5)
            p.setPen(QColor("#fff0f0"))
            p.setFont(QFont("Noto Sans", 8.5, QFont.Bold))
            p.drawText(QRectF(self.width() - 206, 6, 198, 22), Qt.AlignCenter, alert_txt)

        # Safe visual marking beacon: expanding translucent observation ring + LED glow
        now_p = time.monotonic()
        if now_p < self._mark_flash_until:
            age = max(0.0, now_p - self._mark_flash_start)
            a = max(0.0, 1.0 - age / 1.2)
            cx, cy = self.width() / 2.0, self.height() / 2.0
            p.setBrush(Qt.NoBrush)
            p.setPen(QPen(QColor(95, 220, 206, int(180 * a)), 2.2))
            p.drawEllipse(QPointF(cx, cy), 16.0 + (1.0 - a) * 62.0, 16.0 + (1.0 - a) * 62.0)
            p.setBrush(QColor(180, 255, 244, int(130 * a)))
            p.setPen(Qt.NoPen)
            p.drawEllipse(QPointF(cx, cy), 7.0, 7.0)

        # Firing tracer: short fading streak from nose toward the primary detection
        now_p = time.monotonic()
        if now_p < self._shot_flash_until:
            age = max(0.0, now_p - self._shot_flash_start)
            a = max(0.0, 1.0 - age / 0.22)
            target_det = next((d for d in self._detections if d.label == "OBS-01"), None)
            if target_det is None and self._detections:
                target_det = self._detections[0]
            if target_det is not None:
                fw, fh = self._frame_size
                sx = draw_rect.width() / max(1.0, float(fw)) if draw_rect is not None else 1.0
                sy = draw_rect.height() / max(1.0, float(fh)) if draw_rect is not None else 1.0
                ox = draw_rect.left() if draw_rect is not None else 0.0
                oy = draw_rect.top() if draw_rect is not None else 0.0
                tx = ox + (target_det.x + target_det.w * 0.5) * sx
                ty = oy + (target_det.y + target_det.h * 0.5) * sy
                cx2, cy2 = self.width() / 2.0, self.height() / 2.0
                p.setPen(QPen(QColor(255, 200, 90, int(200 * a)), 2.2))
                p.drawLine(QPointF(cx2, cy2), QPointF(tx, ty))
                p.setBrush(QBrush(QColor(255, 200, 90, int(160 * a))))
                p.setPen(Qt.NoPen)
                p.drawEllipse(QPointF(tx, ty), 4.0 + 6.0 * a, 4.0 + 6.0 * a)

        # Independent cinematic VFX HUD overlay (bloom flash, shockwave ring, smoke tint)
        if vfx_state.get("active"):
            cx_v = self.width() / 2.0 + sx_jit * 0.5
            cy_v = self.height() / 2.0 + sy_jit * 0.5
            smoke_a = float(vfx_state.get("smoke_alpha", 0.0))
            if smoke_a > 0.01:
                p.fillRect(r, QColor(42, 40, 38, int(255 * min(0.45, smoke_a))))
            sw_a = float(vfx_state.get("shockwave_alpha", 0.0))
            sw_r = float(vfx_state.get("shockwave_r", 0.0))
            if sw_a > 0.02:
                rad = 18.0 + sw_r * min(self.width(), self.height()) * 0.62
                p.setBrush(Qt.NoBrush)
                p.setPen(QPen(QColor(255, 222, 148, int(225 * sw_a)), max(1.5, 6.0 * sw_a)))
                p.drawEllipse(QPointF(cx_v, cy_v), rad, rad * 0.78)
            fl_a = float(vfx_state.get("flash_alpha", 0.0))
            if fl_a > 0.02:
                p.fillRect(r, QColor(255, 232, 180, int(190 * min(1.0, fl_a))))

        # Gamified Hologram Range & Virtual VFX overlay (completely decoupled from flight/OpenCV)
        arc = self._arcade_hud or {}
        if arc.get("active"):
            w_hud, h_hud = float(self.width()), float(self.height())
            # 1. Hologram target indicators at their predefined screen anchors
            for tv in arc.get("targets_view") or []:
                ax, ay = tv["anchor"]
                px, py = ax * w_hud, ay * h_hud
                if tv["state"] == "ACTIVE":
                    is_sel = bool(tv.get("selected"))
                    col = QColor("#ff7b3b") if is_sel else QColor(64, 224, 238, 195)
                    rad_h = 15.0 if is_sel else 11.5
                    p.setBrush(QColor(col.red(), col.green(), col.blue(), 42))
                    p.setPen(QPen(col, 2.0 if is_sel else 1.3))
                    p.drawEllipse(QPointF(px, py), rad_h, rad_h)
                    p.setBrush(col)
                    p.setPen(Qt.NoPen)
                    p.drawEllipse(QPointF(px, py), 3.0, 3.0)
                    p.setFont(QFont("DejaVu Sans Mono", 6.8, QFont.Bold))
                    p.setPen(col)
                    p.drawText(QRectF(px - 22, py + rad_h + 1, 44, 12), Qt.AlignCenter, f"H-{tv['id']}")
                else:
                    p.setBrush(Qt.NoBrush)
                    p.setPen(QPen(QColor(160, 170, 180, 90), 1.0, Qt.DashLine))
                    p.drawEllipse(QPointF(px, py), 9.0, 9.0)

            # 2. Muzzle flash glow (bottom-center emitter point)
            mz_a = float(arc.get("muzzle_flash_alpha", 0.0))
            ox_m, oy_m = w_hud * 0.5, h_hud - 28.0
            if mz_a > 0.02:
                p.setBrush(QColor(255, 168, 58, int(145 * mz_a)))
                p.setPen(Qt.NoPen)
                p.drawEllipse(QPointF(ox_m, oy_m), 26.0 * mz_a + 10.0, 16.0 * mz_a + 8.0)
                p.setBrush(QColor(255, 246, 210, int(225 * mz_a)))
                p.drawEllipse(QPointF(ox_m, oy_m), 9.0 * mz_a + 4.0, 6.0 * mz_a + 3.0)

            # 3. Traveling glowing orange-white tracer streak
            if arc.get("tracer_active"):
                tp = float(arc.get("tracer_progress", 0.0))
                tax, tay = arc.get("tracer_anchor", (0.5, 0.36))
                tx_end, ty_end = tax * w_hud, tay * h_hud
                tail_p = max(0.0, tp - 0.34)
                p1 = QPointF(ox_m + (tx_end - ox_m) * tail_p, oy_m + (ty_end - oy_m) * tail_p)
                p2 = QPointF(ox_m + (tx_end - ox_m) * tp, oy_m + (ty_end - oy_m) * tp)
                p.setPen(QPen(QColor(255, 118, 28, 175), 6.0, Qt.SolidLine, Qt.RoundCap))
                p.drawLine(p1, p2)
                p.setPen(QPen(QColor(255, 244, 200, 245), 2.4, Qt.SolidLine, Qt.RoundCap))
                p.drawLine(p1, p2)

            # 4. Impact smoke puff, radiating sparks, scattering dark debris chips & hit-marker
            hit_a = float(arc.get("hit_marker_alpha", 0.0))
            if hit_a > 0.02:
                hp = float(arc.get("hit_progress", 0.0))
                hax, hay = arc.get("hit_anchor", (0.5, 0.36))
                hx, hy = hax * w_hud, hay * h_hud
                # Translucent billowing grey smoke puff
                p.setBrush(QColor(150, 146, 140, int(115 * hit_a)))
                p.setPen(Qt.NoPen)
                sr_base = 12.0 + hp * 28.0
                p.drawEllipse(QPointF(hx - 6.0 * hp, hy - 8.0 * hp), sr_base, sr_base * 0.78)
                p.drawEllipse(QPointF(hx + 10.0 * hp, hy - 4.0 * hp), sr_base * 0.72, sr_base * 0.60)
                # Scattering dark debris chips + radiating orange sparks
                for dx_d, dy_d, seg_l, rot_d, kind_d in arc.get("debris_2d") or []:
                    spread = 16.0 + hp * 58.0
                    px_d = hx + dx_d * spread
                    py_d = hy + dy_d * spread + (hp * hp * 18.0 if kind_d == "chip" else 0.0)
                    if kind_d == "spark":
                        p.setPen(QPen(QColor(255, 168, 52, int(235 * hit_a)), 1.8, Qt.SolidLine, Qt.RoundCap))
                        p.drawLine(
                            QPointF(px_d, py_d),
                            QPointF(px_d + math.cos(rot_d) * seg_l, py_d + math.sin(rot_d) * seg_l),
                        )
                    else:
                        p.setBrush(QColor(34, 28, 26, int(220 * hit_a)))
                        p.setPen(Qt.NoPen)
                        p.drawRect(QRectF(px_d - 2.2, py_d - 1.5, 4.4, 3.0))
                # Crisp hit-marker cross (X)
                p.setPen(QPen(QColor(255, 232, 180, int(245 * hit_a)), 2.2))
                for sx_s, sy_s in ((-1, -1), (1, -1), (-1, 1), (1, 1)):
                    p.drawLine(
                        QPointF(hx + sx_s * 5.0, hy + sy_s * 5.0),
                        QPointF(hx + sx_s * (13.0 + 4.0 * hp), hy + sy_s * (13.0 + 4.0 * hp)),
                    )

            # 5. Floating score/combo popup
            pop_txt = str(arc.get("score_popup_text", ""))
            pop_a = float(arc.get("score_popup_alpha", 0.0))
            if pop_txt and pop_a > 0.02:
                pp = float(arc.get("score_popup_progress", 0.0))
                hax, hay = arc.get("hit_anchor", (0.5, 0.36))
                p.setFont(QFont("DejaVu Sans Mono", 11, QFont.Bold))
                p.setPen(QColor(255, 214, 102, int(250 * pop_a)))
                p.drawText(
                    QRectF(hax * w_hud - 60, hay * h_hud - 28 - pp * 28.0, 120, 22),
                    Qt.AlignCenter,
                    pop_txt,
                )

            # 6. Compact top-right arcade score/combo/wave pill
            mode_tag = "OTO" if arc.get("auto_running") else ("OTO·HAZIR" if arc.get("mode") == "AUTO" else "MANUEL")
            pill_txt = (
                f"{mode_tag}  ·  SKOR {arc.get('score', 0)}  ·  x{arc.get('combo', 0)}"
                f"  ·  HEDEF {arc.get('active_targets', 0)}/{arc.get('target_count', 0)}"
            )
            pill_w = min(w_hud - 224.0, 320.0)
            if pill_w > 160.0 and enemy_count == 0:
                pr = QRectF(w_hud - pill_w - 6.0, 6.0, pill_w, 19.0)
                p.setBrush(QColor(14, 18, 24, 205))
                p.setPen(QPen(QColor("#e5a23e") if arc.get("auto_running") else QColor("#456173"), 1.0))
                p.drawRoundedRect(pr, 3.0, 3.0)
                p.setFont(QFont("DejaVu Sans Mono", 7.3, QFont.Bold))
                p.setPen(QColor("#f5e3b8") if arc.get("auto_running") else QColor("#cfe3f0"))
                p.drawText(pr, Qt.AlignCenter, pill_txt)

            # 7. Cinematic KAMIKAZE fade/vignette + end card + respawn countdown
            if arc.get("cinematic_active"):
                fade = float(arc.get("cinematic_fade", 0.5))
                p.fillRect(r, QColor(10, 10, 12, int(255 * min(0.84, fade))))
                card_w = min(w_hud - 36.0, 370.0)
                card_h = 112.0
                card = QRectF((w_hud - card_w) * 0.5, (h_hud - card_h) * 0.5, card_w, card_h)
                p.setBrush(QColor(18, 20, 24, 236))
                p.setPen(QPen(QColor("#d96b38"), 1.6))
                p.drawRoundedRect(card, 6.0, 6.0)
                p.setFont(QFont("Noto Sans", 11.5, QFont.Bold))
                p.setPen(QColor("#ffbe85"))
                p.drawText(QRectF(card.left() + 10, card.top() + 12, card.width() - 20, 24), Qt.AlignCenter, str(arc.get("cinematic_title", "")))
                p.setFont(QFont("DejaVu Sans Mono", 8.2, QFont.Bold))
                p.setPen(QColor("#e2e8f0"))
                p.drawText(QRectF(card.left() + 10, card.top() + 40, card.width() - 20, 20), Qt.AlignCenter, str(arc.get("cinematic_summary", "")))
                dmg = str(arc.get("cinematic_damage", "HAFİF (Sanal)"))
                p.setPen(QColor("#ff8e66"))
                p.drawText(QRectF(card.left() + 10, card.top() + 62, card.width() - 20, 18), Qt.AlignCenter, f"Görsel Etki Sınıfı: {dmg}")
                p.setPen(QColor("#9be0b5"))
                p.drawText(
                    QRectF(card.left() + 10, card.top() + 84, card.width() - 20, 18),
                    Qt.AlignCenter,
                    f"Yeniden Doğuş: {float(arc.get('respawn_countdown', 0.0)):.1f} sn",
                )

        # Subtle aviation crosshair overlay (hidden behind cinematic end card)
        if not (self._arcade_hud or {}).get("cinematic_active"):
            cx, cy = self.width() / 2.0, self.height() / 2.0
            p.setPen(QPen(QColor(235, 240, 246, 140), 1.1))
            p.drawLine(QPointF(cx - 16, cy), QPointF(cx - 5, cy))
            p.drawLine(QPointF(cx + 5, cy), QPointF(cx + 16, cy))
            p.drawLine(QPointF(cx, cy - 12), QPointF(cx, cy - 4))
            p.drawLine(QPointF(cx, cy + 4), QPointF(cx, cy + 12))

        # Minimal top/bottom HUD strip
        pos = self._telemetry.get("position", {})
        vel = self._telemetry.get("velocity", {})
        att = self._telemetry.get("attitude", {})
        hud_top = f"{self._cam_label}  ·  BAŞ {int(round(att.get('yaw_deg', 0))):03d}°"
        hud_bot = f"İRT {pos.get('alt_agl', 0):.1f} m  |  HIZ {vel.get('ground_speed', 0):.1f} m/sn"
        p.setFont(QFont("DejaVu Sans Mono", 8.0, QFont.Bold))
        p.fillRect(QRectF(6, 6, 200, 18), QColor(12, 14, 16, 185))
        p.setPen(QColor("#e8edf2"))
        p.drawText(QRectF(12, 6, 190, 18), Qt.AlignVCenter | Qt.AlignLeft, hud_top)
        p.fillRect(QRectF(6, self.height() - 24, 210, 18), QColor(12, 14, 16, 185))
        p.drawText(QRectF(12, self.height() - 24, 200, 18), Qt.AlignVCenter | Qt.AlignLeft, hud_bot)

        p.setBrush(Qt.NoBrush)
        p.setPen(QPen(QColor("#3f454d"), 1.0))
        p.drawRect(r)
        p.end()


