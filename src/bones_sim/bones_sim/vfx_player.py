"""Independent Cinematic VFX & Event Player for Bones (decoupled from flight physics).

Features:
- Timeline-driven visual & audio event pipeline:
  1. Bright point light / flash + ambient hero_key light modulation (restored on cleanup).
  2. Multi-layered fire, ember & translucent rising smoke visual emitters (OGRE 1-safe).
  3. Expanding translucent shockwave sphere/ring (3D Gazebo stages + Camera HUD overlay).
  4. Damped camera shake offset exported to CameraHudWidget.
  5. Synthesized short WAV sound effect played asynchronously via pw-play / aplay.
- Strict lifecycle & auto-cleanup of every spawned entity and light change.
- Toggleable (enabled/disabled) and replayable at arbitrary world coordinates.
- Appends structured JSONL telemetry records to ~/.local/share/bones/vfx_events.jsonl.
- Tracks rolling baseline FPS and active-effect FPS for performance diagnostics.

Zero imports from flight_controller or physics plugins.
"""

from __future__ import annotations

from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import shutil
import subprocess
import threading
import time
from typing import Callable, Protocol
import wave

import numpy as np

from bones_sim import config
from bones_sim.gz_native import NativeGzClient

DEFAULT_LOG_PATH = Path.home() / ".local" / "share" / "bones" / "vfx_events.jsonl"
DEFAULT_SFX_PATH = Path.home() / ".local" / "share" / "bones" / "sfx" / "vfx_event.wav"
DEFAULT_DEMO_POS = (8.5, 4.5, 2.2)

# Original hero_key light properties from assets/worlds/bones_base.sdf (restored strictly after flash)
_HERO_KEY_BASE = {
    "name": "hero_key",
    "diffuse": (0.78, 0.72, 0.62, 1.0),
    "specular": (0.44, 0.38, 0.30, 1.0),
    "range": 12.0,
    "constant": 0.40,
    "linear": 0.08,
    "quadratic": 0.018,
}


def _iso_utc(unix_ts: float) -> str:
    return datetime.fromtimestamp(unix_ts, tz=timezone.utc).isoformat()


def _make_sdf(model_name: str, visuals_xml: str, extra_xml: str = "") -> str:
    # Single-line SDF safe for gz service text-proto escaping
    return (
        f'<sdf version="1.11"><model name="{model_name}"><static>true</static>'
        f'<link name="fx_link">{visuals_xml}{extra_xml}</link></model></sdf>'
    )


def _visual_sphere(name: str, pose: str, radius: float, amb: str, diff: str, emis: str,
                   trans: float = 0.0) -> str:
    t_tag = f"<transparency>{trans:.2f}</transparency>" if trans > 0.0 else ""
    return (
        f'<visual name="{name}"><pose>{pose}</pose><cast_shadows>false</cast_shadows>{t_tag}'
        f'<geometry><sphere><radius>{radius:.3f}</radius></sphere></geometry>'
        f'<material><ambient>{amb}</ambient><diffuse>{diff}</diffuse>'
        f'<emissive>{emis}</emissive></material></visual>'
    )


def _visual_cylinder(name: str, pose: str, radius: float, length: float, amb: str, diff: str,
                     emis: str, trans: float = 0.0) -> str:
    t_tag = f"<transparency>{trans:.2f}</transparency>" if trans > 0.0 else ""
    return (
        f'<visual name="{name}"><pose>{pose}</pose><cast_shadows>false</cast_shadows>{t_tag}'
        f'<geometry><cylinder><radius>{radius:.3f}</radius><length>{length:.3f}</length></cylinder></geometry>'
        f'<material><ambient>{amb}</ambient><diffuse>{diff}</diffuse>'
        f'<emissive>{emis}</emissive></material></visual>'
    )


def _visual_box(name: str, pose: str, size: str, amb: str, diff: str, emis: str,
                trans: float = 0.0) -> str:
    t_tag = f"<transparency>{trans:.2f}</transparency>" if trans > 0.0 else ""
    return (
        f'<visual name="{name}"><pose>{pose}</pose><cast_shadows>false</cast_shadows>{t_tag}'
        f'<geometry><box><size>{size}</size></box></geometry>'
        f'<material><ambient>{amb}</ambient><diffuse>{diff}</diffuse>'
        f'<emissive>{emis}</emissive></material></visual>'
    )


def build_flash_sdf(name: str) -> str:
    # Compact hot core + dynamic point light (no huge opaque outer ball hiding scene)
    vis = (
        _visual_sphere("core", "0 0 0 0 0 0", 0.42, "1 0.96 0.80 1", "1 0.96 0.82 1", "1 0.92 0.65 1", 0.10)
        + _visual_sphere("flare_x", "0.35 0 0 0 0 0", 0.22, "1 0.72 0.22 1", "1 0.70 0.20 1", "1 0.65 0.14 1", 0.25)
        + _visual_sphere("flare_y", "-0.32 0.22 0.18 0 0 0", 0.20, "1 0.65 0.18 1", "1 0.62 0.16 1", "1 0.58 0.12 1", 0.25)
    )
    light = (
        '<light name="fx_point" type="point"><pose>0 0 0.6 0 0 0</pose>'
        '<diffuse>1.0 0.74 0.36 1</diffuse><specular>1.0 0.85 0.55 1</specular>'
        '<attenuation><range>38</range><constant>0.22</constant>'
        '<linear>0.030</linear><quadratic>0.007</quadratic></attenuation>'
        '<cast_shadows>false</cast_shadows></light>'
    )
    return _make_sdf(name, vis, light)


def build_fire_sdf(name: str, stage: int) -> str:
    scale = 0.85 + 0.34 * stage
    rise = 0.28 * stage
    plumes = [
        (0.0, 0.0, rise + 0.10, 0.48 * scale, "1 0.56 0.08 1", "1 0.52 0.06 1"),
        (0.42 * scale, 0.20 * scale, rise + 0.25, 0.36 * scale, "1 0.34 0.04 1", "0.95 0.30 0.04 1"),
        (-0.38 * scale, 0.28 * scale, rise + 0.20, 0.34 * scale, "0.98 0.44 0.06 1", "0.92 0.38 0.05 1"),
        (0.14 * scale, -0.44 * scale, rise + 0.32, 0.38 * scale, "1 0.40 0.05 1", "0.95 0.36 0.04 1"),
        (-0.18 * scale, -0.15 * scale, rise + 0.68, 0.28 * scale, "1 0.82 0.22 1", "1 0.74 0.16 1"),
        (0.24 * scale, 0.05 * scale, rise + 0.82, 0.22 * scale, "1 0.64 0.14 1", "1 0.58 0.10 1"),
    ]
    vis = "".join(
        _visual_sphere(f"f{i}", f"{px:.2f} {py:.2f} {pz:.2f} 0 0 0", r, c, c, e, 0.18)
        for i, (px, py, pz, r, c, e) in enumerate(plumes)
    )
    # Radiating bright ember sparks
    for i in range(8):
        a = i * math.pi / 4.0 + stage * 0.32
        er = 0.95 + 0.85 * stage
        ex, ey, ez = math.cos(a) * er, math.sin(a) * er, rise + 0.25 + 0.24 * (i % 3)
        vis += _visual_sphere(f"e{i}", f"{ex:.2f} {ey:.2f} {ez:.2f} 0 0 0", 0.08, "1 0.90 0.40 1", "1 0.86 0.32 1", "1 0.80 0.24 1", 0.0)
    return _make_sdf(name, vis)


def build_smoke_sdf(name: str, stage: int) -> str:
    # Layered billowing dark-grey & ash smoke cloud rising vertically
    base_z = 0.75 + stage * 0.85
    spread = 0.48 + stage * 0.42
    r_base = 0.42 + stage * 0.20
    puffs = [
        (0.0, 0.0, base_z, r_base * 1.12, "0.18 0.18 0.20 1"),
        (spread, 0.32 * spread, base_z + 0.42, r_base * 0.88, "0.28 0.28 0.30 1"),
        (-0.82 * spread, 0.48 * spread, base_z + 0.58, r_base * 0.84, "0.22 0.22 0.24 1"),
        (0.24 * spread, -0.78 * spread, base_z + 0.82, r_base * 0.90, "0.34 0.34 0.36 1"),
        (-0.34 * spread, -0.28 * spread, base_z + 1.32, r_base * 0.98, "0.40 0.40 0.42 1"),
        (0.45 * spread, -0.10 * spread, base_z + 1.65, r_base * 0.76, "0.46 0.46 0.48 1"),
    ]
    vis = "".join(
        _visual_sphere(f"s{i}", f"{px:.2f} {py:.2f} {pz:.2f} 0 0 0", r, c, c, "0.04 0.04 0.04 1", 0.38)
        for i, (px, py, pz, r, c) in enumerate(puffs)
    )
    return _make_sdf(name, vis)


def build_shockwave_sdf(name: str, stage: int) -> str:
    # Hollow segmented torus ring (OGRE 1-safe: keeps interior fire & smoke completely visible!)
    radius = (1.15, 2.35, 3.85)[min(2, max(0, stage))]
    thick = (0.14, 0.11, 0.08)[min(2, max(0, stage))]
    height = (0.10, 0.08, 0.06)[min(2, max(0, stage))]
    n_seg = 16
    seg_len = 2.0 * math.pi * radius / n_seg * 1.04
    vis = ""
    col = ("1 0.88 0.52 1", "0.98 0.78 0.40 1", "0.92 0.70 0.36 1")[min(2, max(0, stage))]
    emis = ("0.95 0.76 0.34 1", "0.78 0.58 0.24 1", "0.52 0.38 0.18 1")[min(2, max(0, stage))]
    for i in range(n_seg):
        a = 2.0 * math.pi * i / n_seg
        px, py = math.cos(a) * radius, math.sin(a) * radius
        vis += _visual_box(
            f"r{i}", f"{px:.2f} {py:.2f} 0 0 0 {a + math.pi / 2:.3f}",
            f"{seg_len:.2f} {thick:.2f} {height:.2f}", col, col, emis, 0.35,
        )
    return _make_sdf(name, vis)


def build_debris_sdf(name: str, stage: int) -> str:
    """Dark scattering debris chips + radiating orange spark streaks (OGRE 1-safe)."""
    spread = 0.65 + 0.95 * max(0, stage)
    rise = 0.55 + 0.35 * max(0, stage) if stage < 2 else 0.18
    vis = ""
    # 10 irregular dark debris chips arcing outward
    for i in range(10):
        ang = i * (2.0 * math.pi / 10.0) + stage * 0.41
        dist = spread * (0.55 + 0.45 * ((i * 3) % 5) / 4.0)
        dx = math.cos(ang) * dist
        dy = math.sin(ang) * dist
        dz = max(0.05, rise * (0.45 + 0.55 * ((i * 7) % 5) / 4.0) - (0.32 if stage >= 2 else 0.0))
        sx = 0.09 + 0.04 * (i % 3)
        sy = 0.06 + 0.03 * ((i + 1) % 3)
        sz = 0.025 + 0.015 * (i % 2)
        rot_r = 0.4 * (i % 4) + stage * 0.7
        rot_p = 0.5 * ((i + 1) % 3) + stage * 0.6
        vis += _visual_box(
            f"d{i}",
            f"{dx:.2f} {dy:.2f} {dz:.2f} {rot_r:.2f} {rot_p:.2f} {ang:.2f}",
            f"{sx:.3f} {sy:.3f} {sz:.3f}",
            "0.11 0.10 0.09 1", "0.14 0.12 0.11 1", "0.02 0.01 0.01 1",
            0.0 if stage < 2 else 0.35,
        )
    # 6 bright orange spark streaks on early stages
    if stage < 2:
        for i in range(6):
            ang = i * (2.0 * math.pi / 6.0) + 0.25 + stage * 0.28
            dist = spread * (0.85 + 0.30 * (i % 2))
            sx, sy = math.cos(ang) * dist, math.sin(ang) * dist
            sz = 0.30 + 0.32 * ((i * 5) % 4) / 3.0 + stage * 0.20
            vis += _visual_box(
                f"sp{i}",
                f"{sx:.2f} {sy:.2f} {sz:.2f} 0 0.35 {ang:.2f}",
                "0.30 0.03 0.03",
                "1 0.74 0.24 1", "1 0.70 0.20 1", "1 0.64 0.16 1",
                0.15,
            )
    return _make_sdf(name, vis)


def build_scorch_decal_sdf(name: str, radius: float = 1.45) -> str:
    """Thin temporary dark impact ring/decal resting near the ground/event center."""
    r = max(0.35, float(radius))
    vis = (
        _visual_cylinder("scorch_core", "0 0 0.02 0 0 0", r * 0.58, 0.015, "0.06 0.05 0.05 1", "0.08 0.07 0.06 1", "0.02 0.01 0.00 1", 0.35)
        + _visual_cylinder("scorch_outer", "0 0 0.01 0 0 0", r, 0.010, "0.14 0.12 0.10 1", "0.16 0.14 0.12 1", "0.0 0.0 0.0 1", 0.58)
    )
    return _make_sdf(name, vis)


def ensure_sfx_wav(path: Path = DEFAULT_SFX_PATH) -> Path:
    """Synthesize a crisp cinematic sub-boom + filtered noise whoosh WAV (pure numpy + stdlib)."""
    if path.exists() and path.stat().st_size > 1000:
        return path
    path.parent.mkdir(parents=True, exist_ok=True)
    sr = 22050
    dur = 1.15
    t = np.linspace(0.0, dur, int(sr * dur), endpoint=False, dtype=np.float32)
    # Pitch-dropping sub thump (110 Hz -> 34 Hz)
    freq = 34.0 + 76.0 * np.exp(-t * 5.2)
    phase = 2.0 * np.pi * np.cumsum(freq) / sr
    boom = np.sin(phase) * np.exp(-t * 3.8) * 0.70
    # Smooth whoosh / debris crackle envelope
    rng = np.random.default_rng(42)
    noise = rng.normal(0.0, 1.0, t.shape).astype(np.float32)
    kernel = np.ones(14, dtype=np.float32) / 14.0
    low_noise = np.convolve(noise, kernel, mode="same")
    whoosh = low_noise * np.exp(-t * 2.6) * (1.0 - np.exp(-t * 35.0)) * 0.65
    sig = np.clip(boom + whoosh, -0.95, 0.95)
    pcm = (sig * 32767.0).astype(np.int16)
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(sr)
        wf.writeframes(pcm.tobytes())
    return path


@dataclass
class VfxEventRecord:
    event_id: int
    reason: str
    start_iso: str
    end_iso: str
    start_unix: float
    end_unix: float
    duration_s: float
    position: dict[str, float]
    components: list[str]
    completed: bool
    baseline_fps: float | None = None
    avg_fps_during: float | None = None

    def to_json(self) -> str:
        return json.dumps(asdict(self), ensure_ascii=False)


class VfxBackend(Protocol):
    def spawn(self, name: str, sdf: str, x: float, y: float, z: float) -> bool: ...
    def remove(self, name: str) -> bool: ...
    def set_hero_light(self, diffuse: tuple[float, float, float, float],
                       specular: tuple[float, float, float, float],
                       rng: float) -> bool: ...


class GazeboVfxBackend:
    """OGRE 1-safe Gazebo Sim 10 scene adapter using native gz.transport (subprocess fallback)."""

    def __init__(self, world_name: str = config.WORLD_NAME) -> None:
        self.world_name = world_name
        self.client = NativeGzClient(world_name=world_name)

    def spawn(self, name: str, sdf: str, x: float, y: float, z: float) -> bool:
        return self.client.spawn_sdf(name, sdf, x, y, z)

    def remove(self, name: str) -> bool:
        return self.client.remove_model(name)

    def set_hero_light(self, diffuse: tuple[float, float, float, float],
                       specular: tuple[float, float, float, float],
                       rng: float) -> bool:
        return self.client.set_light(
            _HERO_KEY_BASE["name"],
            diffuse,
            specular,
            rng=rng,
            light_type="POINT",
            constant=_HERO_KEY_BASE["constant"],
            linear=_HERO_KEY_BASE["linear"],
            quadratic=_HERO_KEY_BASE["quadratic"],
        )

    def apply_env_preset(self, preset: str) -> bool:
        return self.client.apply_env_preset(preset)


def _play_sfx_async(wav_path: Path) -> None:
    player = shutil.which("pw-play") or shutil.which("aplay")
    if not player or not wav_path.exists():
        return
    try:
        subprocess.Popen([player, str(wav_path)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except Exception:
        pass


@dataclass
class VfxTimeline:
    """Declarative cinematic timeline definition (seconds)."""

    duration_s: float = 3.2
    flash_end_s: float = 0.45
    shake_end_s: float = 0.90
    shockwave_stages_s: tuple[float, float, float] = (0.0, 0.30, 0.65)
    shockwave_end_s: float = 1.05
    fire_stages_s: tuple[float, float, float] = (0.0, 0.42, 0.85)
    fire_end_s: float = 1.38
    debris_stages_s: tuple[float, float, float] = (0.05, 0.40, 0.92)
    debris_end_s: float = 2.25
    decal_end_s: float = 3.15
    smoke_stages_s: tuple[float, float, float] = (0.22, 0.88, 1.75)
    smoke_end_s: float = 3.05
    components: list[str] = field(default_factory=lambda: [
        "point_light_flash", "ambient_light_shift", "fire_emitters",
        "debris_chips", "scorch_decal",
        "smoke_emitters", "shockwave_ring", "camera_shake", "audio_sfx",
    ])


class VfxPlayer:
    """Standalone cinematic VFX timeline player with auto-cleanup, FPS tracking & JSONL logging."""

    def __init__(
        self,
        backend: VfxBackend | None = None,
        log_path: Path = DEFAULT_LOG_PATH,
        sfx_path: Path = DEFAULT_SFX_PATH,
        timeline: VfxTimeline | None = None,
        use_sfx: bool = True,
        on_event_logged: Callable[[VfxEventRecord], None] | None = None,
    ) -> None:
        self.backend: VfxBackend = backend if backend is not None else GazeboVfxBackend()
        self.log_path = Path(log_path)
        self.sfx_path = Path(sfx_path)
        self.timeline = timeline or VfxTimeline()
        self.enabled = True
        self.audio_enabled = use_sfx
        self.on_event_logged = on_event_logged

        self._lock = threading.Lock()
        self._cancel_evt = threading.Event()
        self._worker: threading.Thread | None = None
        self._seq = 0
        self._active = False
        self._phase = "BOŞTA"
        self._start_mono = 0.0
        self._start_unix = 0.0
        self._pos = DEFAULT_DEMO_POS
        self._last_pos = DEFAULT_DEMO_POS
        self._last_reason = "demo"
        self._active_entities: set[str] = set()
        self._light_modified = False
        self._events_logged = 0

        # Rolling FPS instrumentation
        self._last_frame_mono = 0.0
        self._baseline_samples: deque[float] = deque(maxlen=60)
        self._active_samples: deque[float] = deque(maxlen=120)
        self.baseline_fps: float | None = None
        self.last_vfx_fps: float | None = None

    @property
    def is_active(self) -> bool:
        with self._lock:
            return self._active

    @property
    def phase(self) -> str:
        with self._lock:
            return self._phase

    @property
    def active_entity_count(self) -> int:
        with self._lock:
            return len(self._active_entities)

    @property
    def events_logged(self) -> int:
        with self._lock:
            return self._events_logged

    @property
    def last_position(self) -> tuple[float, float, float]:
        with self._lock:
            return self._last_pos

    def set_enabled(self, enabled: bool) -> None:
        self.enabled = bool(enabled)
        if not self.enabled:
            self.cancel()

    def record_frame(self, now: float | None = None) -> None:
        """Record a rendered frame timestamp to measure baseline vs active-VFX FPS."""
        t = time.monotonic() if now is None else float(now)
        with self._lock:
            if self._last_frame_mono > 0.0:
                dt = t - self._last_frame_mono
                if 0.002 <= dt <= 2.0:
                    fps = 1.0 / dt
                    if self._active:
                        self._active_samples.append(fps)
                    else:
                        self._baseline_samples.append(fps)
                        self.baseline_fps = round(sum(self._baseline_samples) / len(self._baseline_samples), 1)
            self._last_frame_mono = t

    def trigger(self, x: float | None = None, y: float | None = None, z: float | None = None,
                reason: str = "demo", blocking: bool = False) -> int | None:
        """Start (or restart) the cinematic VFX timeline at (x, y, z). Returns event_id or None if disabled."""
        if not self.enabled:
            return None
        # Cleanly cancel any previous run first so replay never leaks entities
        self.cancel(wait=True)

        tx, ty, tz = self._last_pos if (x is None or y is None or z is None) else (float(x), float(y), float(z))
        with self._lock:
            self._seq += 1
            eid = self._seq
            self._active = True
            self._phase = "PARLAMA"
            self._pos = (tx, ty, tz)
            self._last_pos = (tx, ty, tz)
            self._last_reason = reason
            self._start_mono = time.monotonic()
            self._start_unix = time.time()
            self._active_samples.clear()
            self._cancel_evt.clear()

        if self.audio_enabled:
            threading.Thread(target=self._play_audio, daemon=True).start()

        if blocking:
            self._run_timeline(eid, tx, ty, tz, reason, self._start_unix, self._start_mono)
        else:
            self._worker = threading.Thread(
                target=self._run_timeline,
                args=(eid, tx, ty, tz, reason, self._start_unix, self._start_mono),
                daemon=True,
                name=f"vfx-player-{eid}",
            )
            self._worker.start()
        return eid

    def replay(self, blocking: bool = False) -> int | None:
        lx, ly, lz = self.last_position
        return self.trigger(lx, ly, lz, reason="replay", blocking=blocking)

    def trigger_approach_pulse(self, level: int = 1, duration_s: float = 0.65) -> None:
        """Non-destructive cinematic HUD pulse + subtle ambient glow when approaching Target_Marker."""
        if not self.enabled:
            return
        with self._lock:
            if self._active:
                return
            self._approach_pulse_start = time.monotonic()
            self._approach_pulse_until = self._approach_pulse_start + max(0.2, float(duration_s))
            self._approach_pulse_level = max(1, min(3, int(level)))

    def run_scenario(self, events: list[dict], blocking: bool = False) -> None:
        """Play a sequence of timed cinematic VFX events: [{'delay_s': 0.0, 'x': 8.5, 'y': 4.5, 'z': 2.2, 'reason': '...'}]."""
        if not self.enabled or not events:
            return

        def _worker() -> None:
            for ev in events:
                if not self.enabled:
                    break
                delay = max(0.0, float(ev.get("delay_s", 0.0)))
                if delay > 0.0:
                    time.sleep(delay)
                self.trigger(
                    float(ev.get("x", self._last_pos[0])),
                    float(ev.get("y", self._last_pos[1])),
                    float(ev.get("z", self._last_pos[2])),
                    reason=str(ev.get("reason", "scenario")),
                    blocking=True,
                )

        if blocking:
            _worker()
        else:
            threading.Thread(target=_worker, daemon=True, name="vfx-scenario").start()

    def cancel(self, wait: bool = False) -> None:
        self._cancel_evt.set()
        w = self._worker
        if wait and w is not None and w.is_alive() and w is not threading.current_thread():
            w.join(timeout=2.5)
        self._cleanup_scene()
        with self._lock:
            self._active = False
            self._phase = "BOŞTA"

    def shutdown(self) -> None:
        self.cancel(wait=True)

    def sample_hud_state(self, now: float | None = None) -> dict:
        """Return lightweight overlay & camera-shake parameters for the GUI camera widget."""
        t_now = time.monotonic() if now is None else float(now)
        with self._lock:
            ap_until = getattr(self, "_approach_pulse_until", 0.0)
            ap_start = getattr(self, "_approach_pulse_start", 0.0)
            ap_lvl = getattr(self, "_approach_pulse_level", 1)
            if not self._active:
                if t_now < ap_until:
                    dur = max(0.1, ap_until - ap_start)
                    p_t = min(1.0, max(0.0, (t_now - ap_start) / dur))
                    amp = 0.25 + 0.20 * ap_lvl
                    return {
                        "active": True, "phase": f"YAKLAŞMA S-{ap_lvl}", "t": round(t_now - ap_start, 3),
                        "flash_alpha": round((1.0 - p_t) * 0.28 * amp, 3),
                        "shockwave_r": round(p_t, 3),
                        "shockwave_alpha": round((1.0 - p_t) * 0.72 * amp, 3),
                        "smoke_alpha": 0.0,
                        "shake_dx": round(math.sin((t_now - ap_start) * 52.0) * 2.2 * ap_lvl * (1.0 - p_t), 2),
                        "shake_dy": round(math.cos((t_now - ap_start) * 41.0) * 1.6 * ap_lvl * (1.0 - p_t), 2),
                    }
                return {
                    "active": False, "phase": self._phase, "t": 0.0,
                    "flash_alpha": 0.0, "shockwave_r": 0.0, "shockwave_alpha": 0.0,
                    "smoke_alpha": 0.0, "shake_dx": 0.0, "shake_dy": 0.0,
                }
            age = max(0.0, t_now - self._start_mono)
            phase = self._phase
        tl = self.timeline
        flash = max(0.0, 1.0 - age / max(0.05, tl.flash_end_s)) ** 1.6 if age < tl.flash_end_s else 0.0
        sw_p = min(1.0, age / max(0.05, tl.shockwave_end_s)) if age < tl.shockwave_end_s else 1.0
        sw_a = (1.0 - sw_p) * 0.85 if age < tl.shockwave_end_s else 0.0
        if age < 0.25:
            smoke_a = (age / 0.25) * 0.28
        elif age < tl.smoke_end_s:
            smoke_a = max(0.0, 0.28 * (1.0 - (age - 0.25) / max(0.1, tl.smoke_end_s - 0.25)))
        else:
            smoke_a = 0.0
        if age < tl.shake_end_s:
            decay = math.exp(-age * 4.2)
            dx = math.sin(age * 68.0) * 10.5 * decay
            dy = math.cos(age * 53.0 + 0.7) * 8.0 * decay
        else:
            dx = dy = 0.0
        return {
            "active": age < tl.duration_s,
            "phase": phase,
            "t": age,
            "flash_alpha": round(flash, 3),
            "shockwave_r": round(sw_p, 3),
            "shockwave_alpha": round(sw_a, 3),
            "smoke_alpha": round(smoke_a, 3),
            "shake_dx": round(dx, 2),
            "shake_dy": round(dy, 2),
        }

    def _play_audio(self) -> None:
        try:
            wav = ensure_sfx_wav(self.sfx_path)
            _play_sfx_async(wav)
        except Exception:
            pass

    def _spawn(self, name: str, sdf: str, x: float, y: float, z: float) -> None:
        if self.backend.spawn(name, sdf, x, y, z):
            with self._lock:
                self._active_entities.add(name)

    def _remove(self, name: str) -> None:
        self.backend.remove(name)
        with self._lock:
            self._active_entities.discard(name)

    def _cleanup_scene(self) -> None:
        with self._lock:
            names = list(self._active_entities)
            restore_light = self._light_modified
            self._active_entities.clear()
            self._light_modified = False
        for n in names:
            self.backend.remove(n)
        if restore_light:
            self.backend.set_hero_light(
                _HERO_KEY_BASE["diffuse"], _HERO_KEY_BASE["specular"], _HERO_KEY_BASE["range"]
            )

    def _append_log(self, rec: VfxEventRecord) -> None:
        try:
            self.log_path.parent.mkdir(parents=True, exist_ok=True)
            with self.log_path.open("a", encoding="utf-8") as fh:
                fh.write(rec.to_json() + "\n")
            with self._lock:
                self._events_logged += 1
        except Exception:
            pass
        if self.on_event_logged is not None:
            try:
                self.on_event_logged(rec)
            except Exception:
                pass

    def _run_timeline(self, eid: int, x: float, y: float, z: float, reason: str,
                      start_unix: float, start_mono: float) -> None:
        tl = self.timeline
        done_flags: set[str] = set()
        active_by_group: dict[str, str] = {}
        completed = False

        def swap_stage(group: str, new_name: str, sdf: str, sz: float) -> None:
            old = active_by_group.get(group)
            self._spawn(new_name, sdf, x, y, sz)
            active_by_group[group] = new_name
            if old and old != new_name:
                self._remove(old)

        # Dispatch async Gazebo service calls off the timeline loop so stages stay crisp (~3.2 s)
        with ThreadPoolExecutor(max_workers=4, thread_name_prefix="vfx-gz") as pool:
            futs = []

            def async_swap(group: str, new_name: str, sdf: str, sz: float) -> None:
                old = active_by_group.get(group)
                active_by_group[group] = new_name
                futs.append(pool.submit(self._spawn, new_name, sdf, x, y, sz))
                if old and old != new_name:
                    futs.append(pool.submit(self._remove, old))

            try:
                while not self._cancel_evt.is_set():
                    age = time.monotonic() - start_mono

                    # 1. Bright point light + ambient hero_key modulation
                    if "flash_on" not in done_flags:
                        done_flags.add("flash_on")
                        with self._lock:
                            self._phase = "PARLAMA & ŞOK"
                            self._light_modified = True
                        futs.append(pool.submit(
                            self.backend.set_hero_light,
                            (1.0, 0.78, 0.42, 1.0), (1.0, 0.90, 0.65, 1.0), 42.0,
                        ))
                        async_swap("flash", f"vfx_flash_{eid}", build_flash_sdf(f"vfx_flash_{eid}"), z)
                    if age >= tl.flash_end_s and "flash_off" not in done_flags:
                        done_flags.add("flash_off")
                        if "flash" in active_by_group:
                            futs.append(pool.submit(self._remove, active_by_group.pop("flash")))
                        futs.append(pool.submit(
                            self.backend.set_hero_light,
                            _HERO_KEY_BASE["diffuse"], _HERO_KEY_BASE["specular"], _HERO_KEY_BASE["range"],
                        ))
                        with self._lock:
                            self._light_modified = False

                    # 2. Expanding hollow shockwave ring stages
                    for idx, st_t in enumerate(tl.shockwave_stages_s):
                        key = f"sw_{idx}"
                        if age >= st_t and key not in done_flags:
                            done_flags.add(key)
                            nm = f"vfx_shock_{eid}_{idx}"
                            async_swap("shock", nm, build_shockwave_sdf(nm, idx), z)
                    if age >= tl.shockwave_end_s and "sw_end" not in done_flags:
                        done_flags.add("sw_end")
                        if "shock" in active_by_group:
                            futs.append(pool.submit(self._remove, active_by_group.pop("shock")))

                    # 3. Fire + ember emitter stages
                    for idx, st_t in enumerate(tl.fire_stages_s):
                        key = f"fire_{idx}"
                        if age >= st_t and key not in done_flags:
                            done_flags.add(key)
                            nm = f"vfx_fire_{eid}_{idx}"
                            async_swap("fire", nm, build_fire_sdf(nm, idx), z)
                    if age >= tl.fire_end_s and "fire_end" not in done_flags:
                        done_flags.add("fire_end")
                        if "fire" in active_by_group:
                            futs.append(pool.submit(self._remove, active_by_group.pop("fire")))
                        with self._lock:
                            self._phase = "DUMAN DAĞILIYOR"

                    # 4. Translucent rising smoke stages
                    for idx, st_t in enumerate(tl.smoke_stages_s):
                        key = f"smoke_{idx}"
                        if age >= st_t and key not in done_flags:
                            done_flags.add(key)
                            nm = f"vfx_smoke_{eid}_{idx}"
                            async_swap("smoke", nm, build_smoke_sdf(nm, idx), z)
                    if age >= tl.smoke_end_s and "smoke_end" not in done_flags:
                        done_flags.add("smoke_end")
                        if "smoke" in active_by_group:
                            futs.append(pool.submit(self._remove, active_by_group.pop("smoke")))

                    # 5. Dark scattering debris chips + orange sparks + ground decal
                    for idx, st_t in enumerate(tl.debris_stages_s):
                        key = f"deb_{idx}"
                        if age >= st_t and key not in done_flags:
                            done_flags.add(key)
                            nm = f"vfx_debris_{eid}_{idx}"
                            async_swap("debris", nm, build_debris_sdf(nm, idx), max(0.25, z - 0.15))
                    if age >= tl.debris_end_s and "deb_end" not in done_flags:
                        done_flags.add("deb_end")
                        if "debris" in active_by_group:
                            futs.append(pool.submit(self._remove, active_by_group.pop("debris")))
                    if "decal_on" not in done_flags and age >= 0.08:
                        done_flags.add("decal_on")
                        decal_nm = f"vfx_decal_{eid}"
                        decal_z = max(0.05, float(config.PAD_TOP_Z))
                        active_by_group["decal"] = decal_nm
                        futs.append(pool.submit(self._spawn, decal_nm, build_scorch_decal_sdf(decal_nm), x, y, decal_z))
                    if age >= tl.decal_end_s and "decal_end" not in done_flags:
                        done_flags.add("decal_end")
                        if "decal" in active_by_group:
                            futs.append(pool.submit(self._remove, active_by_group.pop("decal")))

                    if age >= tl.duration_s:
                        completed = True
                        break
                    time.sleep(0.05)
            finally:
                for f in futs:
                    try:
                        f.result(timeout=2.0)
                    except Exception:
                        pass
                self._cleanup_scene()
                end_unix = time.time()
                with self._lock:
                    self._active = False
                    self._phase = "TAMAMLANDI" if completed else "İPTAL EDİLDİ"
                    vfx_fps = round(sum(self._active_samples) / len(self._active_samples), 1) if self._active_samples else None
                    base_fps = self.baseline_fps
                    self.last_vfx_fps = vfx_fps
                rec = VfxEventRecord(
                    event_id=eid,
                    reason=reason,
                    start_iso=_iso_utc(start_unix),
                    end_iso=_iso_utc(end_unix),
                    start_unix=round(start_unix, 3),
                    end_unix=round(end_unix, 3),
                    duration_s=round(end_unix - start_unix, 3),
                    position={"x": round(x, 3), "y": round(y, 3), "z": round(z, 3)},
                    components=list(tl.components),
                    completed=completed,
                    baseline_fps=base_fps,
                    avg_fps_during=vfx_fps,
                )
                self._append_log(rec)
