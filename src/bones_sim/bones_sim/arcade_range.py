"""Gamified, purely virtual Hologram Range & Cinematic Event Loop for Bones.

Completely decoupled from flight_controller, PID, EKF, URDF, navigation, and
OpenCV detection. Operates solely on its own glowing holographic target props
in Gazebo Sim and HUD overlays to deliver:
  - Manual / Automatic demo modes with Start / Stop control
  - Configurable hologram target count (1..8) with shatter & auto-respawn
  - Virtual glowing tracer streak, muzzle flash, sparks, debris chips, smoke,
    brief scorch ring decal, synthesized SFX, hit-marker, and score/combo popup
  - Automatic cinematic KAMIKAZE VFX event on game milestones (reusing VfxPlayer)
    with fade/vignette end card, visual damage badge, and respawn countdown
  - Pooled, TTL-cleaned Gazebo entities via NativeGzClient (no subprocess storms)
"""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
import math
from pathlib import Path
import random
import shutil
import subprocess
import threading
import time
from typing import Protocol
import wave

import numpy as np

from bones_sim import config
from bones_sim.gz_native import NativeGzClient
from bones_sim.vfx_player import (
    VfxPlayer,
    build_debris_sdf,
    build_scorch_decal_sdf,
)

MODE_MANUAL = "MANUAL"
MODE_AUTO = "AUTO"

TARGET_ACTIVE = "ACTIVE"
TARGET_SHATTERED = "SHATTERED"

FIRE_SFX_PATH = Path.home() / ".local" / "share" / "bones" / "sfx" / "arcade_fire.wav"
HIT_SFX_PATH = Path.home() / ".local" / "share" / "bones" / "sfx" / "arcade_hit.wav"

# Predefined open courtyard coordinates for virtual hologram props (avoiding pads & walls)
HOLOGRAM_SLOTS: tuple[tuple[float, float, float], ...] = (
    (7.5, 4.0, 2.0),
    (11.0, 0.5, 2.4),
    (8.0, -4.5, 2.1),
    (13.5, 4.8, 2.8),
    (13.0, -4.0, 2.6),
    (5.5, 7.5, 2.3),
    (6.0, -7.2, 2.2),
    (15.2, 0.2, 3.0),
)

# Corresponding normalized screen anchor positions (x, y in 0.16..0.84) for crisp HUD tracer visuals
SCREEN_ANCHORS: tuple[tuple[float, float], ...] = (
    (0.62, 0.42),
    (0.50, 0.36),
    (0.36, 0.46),
    (0.74, 0.35),
    (0.28, 0.38),
    (0.68, 0.56),
    (0.33, 0.58),
    (0.52, 0.27),
)

_HOLO_COLORS: tuple[tuple[str, str], ...] = (
    ("0.22 0.88 0.96 1", "0.18 0.78 0.90 1"),  # cyan
    ("0.32 0.96 0.68 1", "0.22 0.84 0.58 1"),  # emerald
    ("0.98 0.78 0.26 1", "0.90 0.64 0.18 1"),  # amber
    ("0.64 0.72 1.00 1", "0.48 0.58 0.96 1"),  # ice blue
)


def _make_model_sdf(model_name: str, visuals_xml: str) -> str:
    return (
        f'<sdf version="1.11"><model name="{model_name}"><static>true</static>'
        f'<link name="holo_link">{visuals_xml}</link></model></sdf>'
    )


def _vis_box(name: str, pose: str, size: str, col: str, emis: str, trans: float = 0.0) -> str:
    t_tag = f"<transparency>{trans:.2f}</transparency>" if trans > 0.0 else ""
    return (
        f'<visual name="{name}"><pose>{pose}</pose><cast_shadows>false</cast_shadows>'
        f'<geometry><box><size>{size}</size></box></geometry>'
        f'<material><ambient>{col}</ambient><diffuse>{col}</diffuse>'
        f'<emissive>{emis}</emissive>{t_tag}</material></visual>'
    )


def _vis_sphere(name: str, pose: str, radius: float, col: str, emis: str, trans: float = 0.0) -> str:
    t_tag = f"<transparency>{trans:.2f}</transparency>" if trans > 0.0 else ""
    return (
        f'<visual name="{name}"><pose>{pose}</pose><cast_shadows>false</cast_shadows>'
        f'<geometry><sphere><radius>{radius:.3f}</radius></sphere></geometry>'
        f'<material><ambient>{col}</ambient><diffuse>{col}</diffuse>'
        f'<emissive>{emis}</emissive>{t_tag}</material></visual>'
    )


def _vis_cyl(name: str, pose: str, radius: float, length: float, col: str, emis: str, trans: float = 0.0) -> str:
    t_tag = f"<transparency>{trans:.2f}</transparency>" if trans > 0.0 else ""
    return (
        f'<visual name="{name}"><pose>{pose}</pose><cast_shadows>false</cast_shadows>'
        f'<geometry><cylinder><radius>{radius:.3f}</radius><length>{length:.3f}</length></cylinder></geometry>'
        f'<material><ambient>{col}</ambient><diffuse>{col}</diffuse>'
        f'<emissive>{emis}</emissive>{t_tag}</material></visual>'
    )


def build_hologram_target_sdf(name: str, slot_idx: int = 0, highlighted: bool = False) -> str:
    """Translucent glowing holographic target beacon (OGRE 1-safe, no collisions)."""
    col, emis = ("1.0 0.42 0.22 1", "1.0 0.36 0.16 1") if highlighted else _HOLO_COLORS[slot_idx % len(_HOLO_COLORS)]
    n_seg = 8
    radius = 0.62 if highlighted else 0.54
    seg_len = 2.0 * math.pi * radius / n_seg * 0.92
    vis = _vis_sphere("core", "0 0 0 0 0 0", 0.22 if highlighted else 0.18, col, emis, 0.25)
    vis += _vis_cyl("pedestal", "0 0 -0.95 0 0 0", 0.035, 1.5, col, emis, 0.62)
    vis += _vis_cyl("base_ring", "0 0 -1.68 0 0 0", 0.42, 0.04, col, emis, 0.55)
    for i in range(n_seg):
        a = 2.0 * math.pi * i / n_seg
        px, py = math.cos(a) * radius, math.sin(a) * radius
        vis += _vis_box(
            f"h{i}",
            f"{px:.2f} {py:.2f} 0 0 0 {a + math.pi / 2:.3f}",
            f"{seg_len:.2f} 0.05 0.08",
            col,
            emis,
            0.30 if highlighted else 0.42,
        )
    return _make_model_sdf(name, vis)


def build_tracer_streak_sdf(name: str, dx: float, dy: float, dz: float) -> str:
    """Glowing orange-white elongated tracer segment oriented along (dx, dy, dz)."""
    dist = max(0.8, math.sqrt(dx * dx + dy * dy + dz * dz))
    length = min(2.4, max(0.95, dist * 0.36))
    yaw = math.atan2(dy, dx)
    horiz = math.hypot(dx, dy)
    pitch = -math.atan2(dz, max(1e-4, horiz))
    vis = (
        _vis_box("core", f"0 0 0 0 {pitch:.3f} {yaw:.3f}", f"{length:.2f} 0.055 0.055", "1 0.96 0.80 1", "1 0.95 0.72 1", 0.05)
        + _vis_box("glow", f"0 0 0 0 {pitch:.3f} {yaw:.3f}", f"{length * 1.18:.2f} 0.13 0.13", "1 0.46 0.10 1", "1 0.42 0.08 1", 0.52)
    )
    return _make_model_sdf(name, vis)


def build_hit_puff_sdf(name: str) -> str:
    """Compact orange sparks + dark chips + grey translucent smoke puff for virtual hit feedback."""
    vis = build_debris_sdf(name, stage=1)
    puffs = (
        (0.0, 0.0, 0.15, 0.42, "0.34 0.34 0.36 1"),
        (0.32, -0.20, 0.45, 0.34, "0.42 0.42 0.44 1"),
        (-0.28, 0.24, 0.58, 0.30, "0.48 0.48 0.50 1"),
    )
    inner = "".join(
        _vis_sphere(f"sm{i}", f"{px:.2f} {py:.2f} {pz:.2f} 0 0 0", r, c, "0.05 0.05 0.05 1", 0.42)
        for i, (px, py, pz, r, c) in enumerate(puffs)
    )
    # Inject smoke visuals cleanly before </link>
    return vis.replace("</link>", inner + "</link>")


def ensure_arcade_sfx_wavs(fire_path: Path = FIRE_SFX_PATH, hit_path: Path = HIT_SFX_PATH) -> tuple[Path, Path]:
    """Synthesize short crisp arcade fire snap and hologram shatter chime WAV files."""
    sr = 22050
    rng = np.random.default_rng(7)
    if not (fire_path.exists() and fire_path.stat().st_size > 500):
        fire_path.parent.mkdir(parents=True, exist_ok=True)
        dur = 0.18
        t = np.linspace(0.0, dur, int(sr * dur), endpoint=False, dtype=np.float32)
        freq = 280.0 + 920.0 * np.exp(-t * 28.0)
        tone = np.sin(2.0 * np.pi * np.cumsum(freq) / sr) * np.exp(-t * 22.0) * 0.45
        noise = rng.normal(0.0, 1.0, t.shape).astype(np.float32) * np.exp(-t * 36.0) * 0.42
        sig = np.clip(tone + noise, -0.92, 0.92)
        with wave.open(str(fire_path), "wb") as wf:
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(sr)
            wf.writeframes((sig * 32767.0).astype(np.int16).tobytes())

    if not (hit_path.exists() and hit_path.stat().st_size > 500):
        hit_path.parent.mkdir(parents=True, exist_ok=True)
        dur = 0.28
        t = np.linspace(0.0, dur, int(sr * dur), endpoint=False, dtype=np.float32)
        chime = (
            np.sin(2.0 * np.pi * 880.0 * t) * 0.30
            + np.sin(2.0 * np.pi * 1320.0 * t) * 0.22
        ) * np.exp(-t * 14.0)
        crackle = rng.normal(0.0, 1.0, t.shape).astype(np.float32) * np.exp(-t * 20.0) * 0.28
        sig = np.clip(chime + crackle, -0.92, 0.92)
        with wave.open(str(hit_path), "wb") as wf:
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(sr)
            wf.writeframes((sig * 32767.0).astype(np.int16).tobytes())

    return fire_path, hit_path


def _play_wav_async(path: Path) -> None:
    player = shutil.which("pw-play") or shutil.which("aplay")
    if not player or not path.exists():
        return
    try:
        subprocess.Popen([player, str(path)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except Exception:
        pass


@dataclass
class ArcadeTarget:
    target_id: int
    entity_name: str
    slot_idx: int
    position: tuple[float, float, float]
    screen_anchor: tuple[float, float]
    state: str = TARGET_ACTIVE
    respawn_at: float = 0.0
    hits: int = 0


@dataclass
class _PooledFx:
    entity_name: str
    expires_at: float


class ArcadeBackend(Protocol):
    def spawn(self, name: str, sdf: str, x: float, y: float, z: float) -> bool: ...
    def remove(self, name: str) -> bool: ...


class GazeboArcadeBackend:
    """Native Gazebo Transport adapter with protobuf SDF passing (zero quote escaping)."""

    def __init__(self, world_name: str = config.WORLD_NAME) -> None:
        self.client = NativeGzClient(world_name=world_name)

    def spawn(self, name: str, sdf: str, x: float, y: float, z: float) -> bool:
        return self.client.spawn_sdf(name, sdf, x, y, z)

    def remove(self, name: str) -> bool:
        return self.client.remove_model(name)


def _visual_damage_label(combo: int, wave_num: int) -> str:
    score_band = combo + wave_num
    if score_band >= 7:
        return "AĞIR (Sanal)"
    if score_band >= 4:
        return "ORTA (Sanal)"
    return "HAFİF (Sanal)"


class ArcadeRangeController:
    """Standalone gamified hologram range & cinematic event controller.

    Safe by construction:
      - Zero imports or calls into flight_controller, PID, EKF, URDF, or OpenCV.
      - Strictly manages its own glowing hologram targets & pooled VFX entities.
    """

    def __init__(
        self,
        vfx_player: VfxPlayer | None = None,
        backend: ArcadeBackend | None = None,
        target_count: int = 4,
        fire_interval_s: float = 1.45,
        respawn_delay_s: float = 2.8,
        kamikaze_every_n_hits: int = 5,
        cinematic_duration_s: float = 3.2,
        max_active_fx: int = 6,
        async_gz: bool = True,
        use_sfx: bool = True,
    ) -> None:
        self.vfx_player = vfx_player
        self.backend: ArcadeBackend = backend if backend is not None else GazeboArcadeBackend()
        self.async_gz = bool(async_gz)
        self.audio_enabled = bool(use_sfx)

        self.target_count = max(1, min(len(HOLOGRAM_SLOTS), int(target_count)))
        self.fire_interval_s = max(0.35, float(fire_interval_s))
        self.respawn_delay_s = max(0.4, float(respawn_delay_s))
        self.kamikaze_every_n_hits = max(2, int(kamikaze_every_n_hits))
        self.cinematic_duration_s = max(0.5, float(cinematic_duration_s))
        self.max_active_fx = max(2, int(max_active_fx))

        self._lock = threading.Lock()
        self._pool = ThreadPoolExecutor(max_workers=2, thread_name_prefix="arcade-gz") if self.async_gz else None
        self._rng = random.Random(42)

        self.mode: str = MODE_MANUAL
        self.auto_running: bool = False
        self.targets: list[ArcadeTarget] = []
        self.selected_target_id: int | None = None

        self.score: int = 0
        self.high_score: int = 0
        self.combo: int = 0
        self.hits: int = 0
        self.hits_since_cinematic: int = 0
        self.wave: int = 1
        self.started_at: float = 0.0
        self.last_status: str = "HAZIR"

        self._next_auto_fire_at: float = 0.0
        self._fx_slot_cursor: int = 0
        self._active_fx: dict[str, _PooledFx] = {}
        self._spawned_targets: set[str] = set()

        # Lightweight HUD animation state (renders smoothly at 30+ FPS even on VMware)
        self._tracer_start: float = 0.0
        self._tracer_dur: float = 0.28
        self._tracer_anchor: tuple[float, float] = (0.50, 0.36)
        self._muzzle_until: float = 0.0
        self._hit_start: float = 0.0
        self._hit_until: float = 0.0
        self._hit_anchor: tuple[float, float] = (0.50, 0.36)
        self._popup_text: str = ""
        self._popup_start: float = 0.0
        self._popup_until: float = 0.0
        self._debris_2d: list[tuple[float, float, float, float, str]] = []  # (dx, dy, len, rot, kind)

        # Cinematic KAMIKAZE end-card / respawn state
        self._cinematic_start: float = 0.0
        self._cinematic_until: float = 0.0
        self._cinematic_summary: str = ""
        self._cinematic_damage: str = ""
        self._cinematic_coord: tuple[float, float, float] = (8.5, 4.5, 2.2)

    # ------------------------------------------------------------------ async helper
    def _dispatch(self, fn, *args) -> None:
        if self._pool is not None:
            self._pool.submit(self._safe_call, fn, *args)
        else:
            self._safe_call(fn, *args)

    @staticmethod
    def _safe_call(fn, *args) -> None:
        try:
            fn(*args)
        except Exception:
            pass

    def _next_fx_name(self) -> str:
        idx = self._fx_slot_cursor % self.max_active_fx
        self._fx_slot_cursor += 1
        return f"arcade_fx_{idx}"

    def _spawn_pooled_fx(self, sdf: str, x: float, y: float, z: float, ttl_s: float, now: float) -> str:
        name = self._next_fx_name()
        # Recycle slot immediately if previously active (prevents entity leak & caps scene cost)
        if name in self._active_fx:
            self._dispatch(self.backend.remove, name)
        self._active_fx[name] = _PooledFx(entity_name=name, expires_at=now + max(0.2, ttl_s))
        self._dispatch(self.backend.spawn, name, sdf, x, y, z)
        return name

    def _play_sfx(self, kind: str) -> None:
        if not self.audio_enabled:
            return
        try:
            fire_wav, hit_wav = ensure_arcade_sfx_wavs()
            _play_wav_async(fire_wav if kind == "fire" else hit_wav)
        except Exception:
            pass

    # ------------------------------------------------------------------ public API
    def set_mode(self, mode: str, now: float | None = None) -> None:
        m = MODE_AUTO if str(mode).upper() == MODE_AUTO else MODE_MANUAL
        t = time.monotonic() if now is None else float(now)
        with self._lock:
            self.mode = m
            if m == MODE_MANUAL and self.auto_running:
                self.auto_running = False
                self.last_status = "MANUEL MOD"
            elif m == MODE_AUTO and not self.auto_running:
                self.last_status = "OTOMATİK HAZIR (Başlat'a basın)"
            self._ensure_targets_locked(t)

    def set_target_count(self, count: int, now: float | None = None) -> int:
        n = max(1, min(len(HOLOGRAM_SLOTS), int(count)))
        t = time.monotonic() if now is None else float(now)
        with self._lock:
            self.target_count = n
            self._rebuild_targets_locked(t)
            return self.target_count

    def spawn_targets(self, now: float | None = None) -> int:
        t = time.monotonic() if now is None else float(now)
        with self._lock:
            self._rebuild_targets_locked(t)
            return len(self.targets)

    def start_auto(self, now: float | None = None) -> None:
        t = time.monotonic() if now is None else float(now)
        with self._lock:
            self.mode = MODE_AUTO
            self.auto_running = True
            if self.started_at <= 0.0:
                self.started_at = t
            self._ensure_targets_locked(t)
            if self._get_active_selected_locked() is None:
                self._select_next_locked()
            self._next_auto_fire_at = t + 0.35
            self.last_status = "OTOMATİK DÖNGÜ AKTİF"

    def stop_auto(self) -> None:
        with self._lock:
            self.auto_running = False
            self.last_status = "DURDURULDU"

    def toggle_auto(self, now: float | None = None) -> bool:
        if self.auto_running:
            self.stop_auto()
            return False
        self.start_auto(now=now)
        return True

    def reset(self, now: float | None = None) -> None:
        t = time.monotonic() if now is None else float(now)
        with self._lock:
            self.auto_running = False
            self.score = 0
            self.combo = 0
            self.hits = 0
            self.hits_since_cinematic = 0
            self.wave = 1
            self.started_at = 0.0
            self._cinematic_until = 0.0
            self._tracer_start = 0.0
            self._hit_until = 0.0
            self._popup_until = 0.0
            self._muzzle_until = 0.0
            self._clear_fx_locked()
            self._rebuild_targets_locked(t)
            self.last_status = "SIFIRLANDI"

    def select_next_target(self) -> int | None:
        with self._lock:
            tgt = self._select_next_locked()
            return tgt.target_id if tgt is not None else None

    def trigger_virtual_fire(self, now: float | None = None) -> bool:
        """Play a purely virtual glowing tracer & hologram shatter effect on a hologram target."""
        t = time.monotonic() if now is None else float(now)
        with self._lock:
            if t < self._cinematic_until:
                return False
            self._ensure_targets_locked(t)
            tgt = self._get_active_selected_locked()
            if tgt is None:
                tgt = self._select_next_locked()
            if tgt is None:
                return False
            self._fire_at_hologram_locked(tgt, t)
            return True

    def trigger_cinematic_kamikaze(self, now: float | None = None, reason: str = "arcade_cinematic") -> bool:
        """Trigger independent cinematic VFX explosion, end card, and wave respawn countdown."""
        t = time.monotonic() if now is None else float(now)
        with self._lock:
            if t < self._cinematic_until:
                return False
            self._ensure_targets_locked(t)
            tgt = self._get_active_selected_locked() or (self.targets[0] if self.targets else None)
            pos = tgt.position if tgt is not None else (8.5, 4.5, 2.2)
            self._start_cinematic_locked(pos, t, reason=reason)
            return True

    def tick(self, now: float | None = None) -> None:
        """Advance automatic demo loop, target respawns, FX TTL cleanup, and cinematic end card."""
        t = time.monotonic() if now is None else float(now)
        with self._lock:
            # 1. Clean up expired pooled 3D FX entities
            expired = [k for k, fx in self._active_fx.items() if t >= fx.expires_at]
            for k in expired:
                self._active_fx.pop(k, None)
                self._dispatch(self.backend.remove, k)

            # 2. If cinematic KAMIKAZE event is playing, wait for countdown end then refresh wave
            if self._cinematic_until > 0.0 and t >= self._cinematic_until:
                self._cinematic_until = 0.0
                self.wave += 1
                self.hits_since_cinematic = 0
                self._rebuild_targets_locked(t)
                if self.auto_running:
                    self._next_auto_fire_at = t + 0.65
                    self.last_status = f"DALGA {self.wave} BAŞLADI"
                else:
                    self.last_status = f"YENİDEN DOĞDU · DALGA {self.wave}"
                return

            if t < self._cinematic_until:
                return

            # 3. Respawn shattered hologram targets whose timer elapsed
            for tgt in self.targets:
                if tgt.state == TARGET_SHATTERED and t >= tgt.respawn_at:
                    tgt.state = TARGET_ACTIVE
                    tgt.respawn_at = 0.0
                    sdf = build_hologram_target_sdf(tgt.entity_name, tgt.slot_idx, highlighted=(tgt.target_id == self.selected_target_id))
                    self._dispatch(self.backend.spawn, tgt.entity_name, sdf, *tgt.position)
                    self._spawned_targets.add(tgt.entity_name)

            # 4. Automatic demo loop: select target -> virtual tracer -> shatter -> milestone cinematic
            if self.mode == MODE_AUTO and self.auto_running and t >= self._next_auto_fire_at:
                tgt = self._get_active_selected_locked() or self._select_next_locked()
                if tgt is not None:
                    self._fire_at_hologram_locked(tgt, t)
                    if self.hits_since_cinematic >= self.kamikaze_every_n_hits:
                        self._start_cinematic_locked(tgt.position, t, reason="arcade_auto_kamikaze")
                    else:
                        self._next_auto_fire_at = t + self.fire_interval_s
                else:
                    self._next_auto_fire_at = t + 0.35

    def active_entity_count(self) -> int:
        with self._lock:
            return len(self._active_fx) + len(self._spawned_targets)

    def shutdown(self) -> None:
        with self._lock:
            self.auto_running = False
            self._clear_fx_locked()
            self._remove_all_targets_locked()
        if self._pool is not None:
            self._pool.shutdown(wait=False, cancel_futures=False)

    def sample_hud_state(self, now: float | None = None) -> dict:
        t = time.monotonic() if now is None else float(now)
        with self._lock:
            active_t = sum(1 for x in self.targets if x.state == TARGET_ACTIVE)
            shattered_t = len(self.targets) - active_t
            elapsed = (t - self.started_at) if self.started_at > 0.0 else 0.0

            tr_age = t - self._tracer_start
            tracer_active = (self._tracer_start > 0.0) and (0.0 <= tr_age <= self._tracer_dur)
            tracer_p = min(1.0, max(0.0, tr_age / self._tracer_dur)) if tracer_active else 0.0

            muzzle_a = max(0.0, min(1.0, (self._muzzle_until - t) / 0.14)) if t < self._muzzle_until else 0.0
            hit_a = max(0.0, min(1.0, (self._hit_until - t) / 0.55)) if t < self._hit_until else 0.0
            hit_p = min(1.0, max(0.0, (t - self._hit_start) / 0.55)) if t < self._hit_until else 1.0
            pop_a = max(0.0, min(1.0, (self._popup_until - t) / 0.85)) if t < self._popup_until else 0.0
            pop_p = min(1.0, max(0.0, (t - self._popup_start) / 0.85)) if t < self._popup_until else 1.0

            cin_active = t < self._cinematic_until
            cin_left = max(0.0, self._cinematic_until - t) if cin_active else 0.0
            cin_age = (t - self._cinematic_start) if cin_active else 0.0
            if cin_active:
                cin_fade = min(0.82, max(0.18, (cin_age / 0.55) * 0.82))
            else:
                cin_fade = 0.0

            return {
                "active": bool(self.auto_running or self.targets or tracer_active or hit_a > 0.0 or cin_active),
                "mode": self.mode,
                "auto_running": self.auto_running,
                "status": self.last_status,
                "target_count": self.target_count,
                "active_targets": active_t,
                "shattered_targets": shattered_t,
                "selected_target_id": self.selected_target_id,
                "score": self.score,
                "high_score": self.high_score,
                "combo": self.combo,
                "hits": self.hits,
                "hits_until_kamikaze": max(0, self.kamikaze_every_n_hits - self.hits_since_cinematic),
                "wave": self.wave,
                "elapsed_s": round(elapsed, 1),
                "pooled_fx": len(self._active_fx),
                "tracer_active": tracer_active,
                "tracer_progress": round(tracer_p, 3),
                "tracer_anchor": self._tracer_anchor,
                "muzzle_flash_alpha": round(muzzle_a, 3),
                "hit_marker_alpha": round(hit_a, 3),
                "hit_progress": round(hit_p, 3),
                "hit_anchor": self._hit_anchor,
                "debris_2d": list(self._debris_2d) if hit_a > 0.0 else [],
                "score_popup_text": self._popup_text if pop_a > 0.0 else "",
                "score_popup_alpha": round(pop_a, 3),
                "score_popup_progress": round(pop_p, 3),
                "cinematic_active": cin_active,
                "cinematic_fade": round(cin_fade, 3),
                "cinematic_title": "SİMÜLASYON OLAYI TAMAMLANDI",
                "cinematic_summary": self._cinematic_summary,
                "cinematic_damage": self._cinematic_damage,
                "respawn_countdown": round(cin_left, 1),
                "targets_view": [
                    {
                        "id": x.target_id,
                        "anchor": x.screen_anchor,
                        "state": x.state,
                        "selected": x.target_id == self.selected_target_id,
                    }
                    for x in self.targets
                ],
            }

    # ------------------------------------------------------------------ internals
    def _ensure_targets_locked(self, now: float) -> None:
        if len(self.targets) != self.target_count:
            self._rebuild_targets_locked(now)

    def _remove_all_targets_locked(self) -> None:
        for name in list(self._spawned_targets):
            self._dispatch(self.backend.remove, name)
        self._spawned_targets.clear()
        self.targets.clear()
        self.selected_target_id = None

    def _clear_fx_locked(self) -> None:
        for name in list(self._active_fx.keys()):
            self._dispatch(self.backend.remove, name)
        self._active_fx.clear()

    def _rebuild_targets_locked(self, now: float) -> None:
        self._remove_all_targets_locked()
        for idx in range(self.target_count):
            pos = HOLOGRAM_SLOTS[idx % len(HOLOGRAM_SLOTS)]
            anc = SCREEN_ANCHORS[idx % len(SCREEN_ANCHORS)]
            ename = f"holo_tgt_{idx + 1}"
            tgt = ArcadeTarget(
                target_id=idx + 1,
                entity_name=ename,
                slot_idx=idx,
                position=pos,
                screen_anchor=anc,
                state=TARGET_ACTIVE,
            )
            self.targets.append(tgt)
            sdf = build_hologram_target_sdf(ename, idx, highlighted=(idx == 0))
            self._dispatch(self.backend.spawn, ename, sdf, *pos)
            self._spawned_targets.add(ename)
        self.selected_target_id = self.targets[0].target_id if self.targets else None

    def _get_active_selected_locked(self) -> ArcadeTarget | None:
        if self.selected_target_id is None:
            return None
        for tgt in self.targets:
            if tgt.target_id == self.selected_target_id and tgt.state == TARGET_ACTIVE:
                return tgt
        return None

    def _select_next_locked(self) -> ArcadeTarget | None:
        active = [x for x in self.targets if x.state == TARGET_ACTIVE]
        if not active:
            self.selected_target_id = None
            return None
        # Choose a different hologram target when multiple are available
        candidates = [x for x in active if x.target_id != self.selected_target_id] or active
        choice = self._rng.choice(candidates)
        self.selected_target_id = choice.target_id
        return choice

    def _fire_at_hologram_locked(self, tgt: ArcadeTarget, now: float) -> None:
        tx, ty, tz = tgt.position
        origin = (0.0, 0.0, max(2.2, tz + 0.6))
        mx, my, mz = (
            (origin[0] + tx) * 0.52,
            (origin[1] + ty) * 0.52,
            (origin[2] + tz) * 0.52,
        )
        # 3D pooled tracer streak + impact debris/sparks/smoke + temporary ground scorch decal
        self._spawn_pooled_fx(
            build_tracer_streak_sdf(f"tr_{tgt.target_id}", tx - origin[0], ty - origin[1], tz - origin[2]),
            mx, my, mz, ttl_s=0.32, now=now,
        )
        self._spawn_pooled_fx(build_hit_puff_sdf(f"hit_{tgt.target_id}"), tx, ty, tz, ttl_s=1.15, now=now)
        self._spawn_pooled_fx(
            build_scorch_decal_sdf(f"dec_{tgt.target_id}", radius=0.82),
            tx, ty, max(0.05, float(config.PAD_TOP_Z)), ttl_s=2.6, now=now,
        )

        # Shatter hologram target & schedule respawn
        tgt.state = TARGET_SHATTERED
        tgt.hits += 1
        tgt.respawn_at = now + self.respawn_delay_s
        self._dispatch(self.backend.remove, tgt.entity_name)
        self._spawned_targets.discard(tgt.entity_name)

        # Score, combo & high-score update
        self.hits += 1
        self.hits_since_cinematic += 1
        self.combo += 1
        points = 100 * min(8, self.combo)
        self.score += points
        if self.score > self.high_score:
            self.high_score = self.score

        # Crisp 2D HUD animation state (orange tracer streak, hit-marker, debris chips, popup)
        self._tracer_start = now
        self._tracer_anchor = tgt.screen_anchor
        self._muzzle_until = now + 0.14
        self._hit_start = now
        self._hit_until = now + 0.55
        self._hit_anchor = tgt.screen_anchor
        self._popup_text = f"+{points}  x{self.combo}"
        self._popup_start = now
        self._popup_until = now + 0.85
        self._debris_2d = [
            (
                self._rng.uniform(-1.0, 1.0),
                self._rng.uniform(-0.85, 0.95),
                self._rng.uniform(4.0, 11.0),
                self._rng.uniform(0.0, math.pi),
                "spark" if i % 2 == 0 else "chip",
            )
            for i in range(18)
        ]

        # Synthesized SFX
        self._play_sfx("fire")
        self._play_sfx("hit")

        # Select next active hologram for visual continuity
        self._select_next_locked()
        self.last_status = f"İSABET! {tgt.entity_name.upper()} · +{points} (x{self.combo})"

    def _start_cinematic_locked(self, pos: tuple[float, float, float], now: float, reason: str) -> None:
        self._cinematic_coord = pos
        self._cinematic_start = now
        self._cinematic_until = now + self.cinematic_duration_s
        self._cinematic_damage = _visual_damage_label(self.combo, self.wave)
        self._cinematic_summary = (
            f"Dalga {self.wave}  ·  Skor {self.score}  ·  "
            f"Kombo x{self.combo}  ·  ({pos[0]:.1f}, {pos[1]:.1f})"
        )
        # Clear remaining hologram targets visually for the cinematic sweep
        self._remove_all_targets_locked()
        self.last_status = f"SİNEMATİK KAMIKAZE OLAYI ({self._cinematic_damage})"
        if self.vfx_player is not None and self.vfx_player.enabled:
            self.vfx_player.trigger(pos[0], pos[1], pos[2], reason=reason)
