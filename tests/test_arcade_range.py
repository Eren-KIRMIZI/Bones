"""Unit tests for the standalone gamified Hologram Range & Cinematic Event Loop."""

from __future__ import annotations

import sys
import wave
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "bones_sim"))

from bones_sim.arcade_range import (
    MODE_AUTO,
    MODE_MANUAL,
    TARGET_ACTIVE,
    TARGET_SHATTERED,
    ArcadeRangeController,
    build_hit_puff_sdf,
    build_hologram_target_sdf,
    build_tracer_streak_sdf,
    ensure_arcade_sfx_wavs,
)
from bones_sim.vfx_player import VfxPlayer, VfxTimeline


class FakeArcadeBackend:
    def __init__(self) -> None:
        self.spawned: list[str] = []
        self.removed: list[str] = []
        self.active: set[str] = set()

    def spawn(self, name: str, sdf: str, x: float, y: float, z: float) -> bool:
        self.spawned.append(name)
        self.active.add(name)
        return True

    def remove(self, name: str) -> bool:
        self.removed.append(name)
        self.active.discard(name)
        return True


class FakeVfxBackend:
    def __init__(self) -> None:
        self.active: set[str] = set()
        self.light_calls: list[tuple] = []

    def spawn(self, name: str, sdf: str, x: float, y: float, z: float) -> bool:
        self.active.add(name)
        return True

    def remove(self, name: str) -> bool:
        self.active.discard(name)
        return True

    def set_hero_light(self, diffuse, specular, rng: float) -> bool:
        self.light_calls.append((diffuse, rng))
        return True


def _make_ctrl(tmp_path: Path, **kwargs):
    arc_backend = FakeArcadeBackend()
    vfx_backend = FakeVfxBackend()
    vfx = VfxPlayer(
        backend=vfx_backend,
        log_path=tmp_path / "arc_vfx.jsonl",
        sfx_path=tmp_path / "arc_vfx.wav",
        timeline=VfxTimeline(
            duration_s=0.18,
            flash_end_s=0.05,
            shake_end_s=0.08,
            shockwave_stages_s=(0.0, 0.04, 0.08),
            shockwave_end_s=0.12,
            fire_stages_s=(0.0, 0.04, 0.08),
            fire_end_s=0.12,
            debris_stages_s=(0.02, 0.06, 0.10),
            debris_end_s=0.14,
            decal_end_s=0.16,
            smoke_stages_s=(0.03, 0.07, 0.11),
            smoke_end_s=0.16,
        ),
        use_sfx=False,
    )
    ctrl = ArcadeRangeController(
        vfx_player=vfx,
        backend=arc_backend,
        async_gz=False,
        use_sfx=False,
        **kwargs,
    )
    return ctrl, arc_backend, vfx, vfx_backend


def test_sdf_builders_and_sfx_wavs(tmp_path: Path) -> None:
    holo = build_hologram_target_sdf("holo_1", slot_idx=0, highlighted=True)
    assert '<model name="holo_1">' in holo and "holo_link" in holo
    tracer = build_tracer_streak_sdf("tr_1", 7.0, 3.0, 1.0)
    assert '<model name="tr_1">' in tracer and "glow" in tracer
    hit = build_hit_puff_sdf("hit_1")
    assert hit.count("</link>") == 1 and "sm0" in hit and "d0" in hit

    fw, hw = ensure_arcade_sfx_wavs(tmp_path / "f.wav", tmp_path / "h.wav")
    for p in (fw, hw):
        assert p.exists()
        with wave.open(str(p), "rb") as wf:
            assert wf.getnchannels() == 1
            assert wf.getframerate() == 22050


def test_manual_fire_shatter_score_respawn_and_cleanup(tmp_path: Path) -> None:
    ctrl, backend, vfx, _ = _make_ctrl(tmp_path, target_count=3, respawn_delay_s=2.0)
    ctrl.set_mode(MODE_MANUAL, now=10.0)
    assert len(ctrl.targets) == 3
    assert sum(1 for t in ctrl.targets if t.state == TARGET_ACTIVE) == 3

    assert ctrl.trigger_virtual_fire(now=10.5) is True
    snap = ctrl.sample_hud_state(now=10.6)
    assert snap["score"] == 100
    assert snap["combo"] == 1
    assert snap["high_score"] == 100
    assert snap["active_targets"] == 2
    assert snap["shattered_targets"] == 1
    assert snap["tracer_active"] is True
    assert snap["hit_marker_alpha"] > 0.0
    assert snap["score_popup_text"] == "+100  x1"
    assert len(snap["debris_2d"]) == 18

    # Respawn after delay elapses
    ctrl.tick(now=12.6)
    assert sum(1 for t in ctrl.targets if t.state == TARGET_ACTIVE) == 3

    # Target count change cleanly rebuilds holograms
    ctrl.set_target_count(6, now=13.0)
    assert len(ctrl.targets) == 6

    # Shutdown removes every spawned entity
    ctrl.shutdown()
    vfx.shutdown()
    assert len(backend.active) == 0


def test_auto_mode_loop_milestone_kamikaze_and_wave_resume(tmp_path: Path) -> None:
    ctrl, backend, vfx, vfx_backend = _make_ctrl(
        tmp_path,
        target_count=4,
        fire_interval_s=1.0,
        respawn_delay_s=2.5,
        kamikaze_every_n_hits=3,
        cinematic_duration_s=2.0,
        max_active_fx=4,
    )
    ctrl.start_auto(now=100.0)
    assert ctrl.mode == MODE_AUTO
    assert ctrl.auto_running is True

    # 1st, 2nd, 3rd automatic virtual hits -> 3rd hit triggers cinematic KAMIKAZE event
    t = 100.4
    for expected_hits in (1, 2, 3):
        ctrl.tick(now=t)
        assert ctrl.hits == expected_hits
        t += 1.05

    snap_cin = ctrl.sample_hud_state(now=102.8)
    assert snap_cin["cinematic_active"] is True
    assert snap_cin["cinematic_title"] == "SİMÜLASYON OLAYI TAMAMLANDI"
    assert snap_cin["respawn_countdown"] > 0.0
    assert snap_cin["score"] == 100 + 200 + 300
    assert snap_cin["pooled_fx"] <= 4

    # Wait for cinematic VFX worker to finish cleanly
    vfx.cancel(wait=True)
    assert len(vfx_backend.active) == 0

    # After cinematic countdown expires, wave increments and targets respawn automatically
    ctrl.tick(now=104.8)
    assert ctrl.wave == 2
    assert len(ctrl.targets) == 4
    assert all(x.state == TARGET_ACTIVE for x in ctrl.targets)
    assert ctrl.auto_running is True

    # Reset clears score/wave while preserving high_score
    ctrl.reset(now=106.0)
    assert ctrl.score == 0
    assert ctrl.high_score == 600
    assert ctrl.wave == 1
    assert ctrl.auto_running is False

    # Confirm no target stuck shattered after reset and shutdown leaks nothing
    assert all(x.state != TARGET_SHATTERED for x in ctrl.targets)
    ctrl.shutdown()
    vfx.shutdown()
    assert len(backend.active) == 0
