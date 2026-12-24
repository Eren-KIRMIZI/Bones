"""Unit tests for independent VfxPlayer and WaypointArrivalController."""

from __future__ import annotations

import json
import sys
import wave
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "bones_sim"))

from bones_sim.vfx_player import VfxPlayer, VfxTimeline, ensure_sfx_wav
from bones_sim.waypoint_arrival import (
    STATE_ARRIVED_DESPAWNED,
    STATE_EN_ROUTE,
    STATE_IDLE,
    TARGET_MARKER_NAME,
    WaypointArrivalController,
)


class FakeVfxBackend:
    def __init__(self) -> None:
        self.spawned: list[str] = []
        self.removed: list[str] = []
        self.active: set[str] = set()
        self.light_calls: list[tuple] = []

    def spawn(self, name: str, sdf: str, x: float, y: float, z: float) -> bool:
        self.spawned.append(name)
        self.active.add(name)
        return True

    def remove(self, name: str) -> bool:
        self.removed.append(name)
        self.active.discard(name)
        return True

    def set_hero_light(self, diffuse, specular, rng: float) -> bool:
        self.light_calls.append((diffuse, rng))
        return True


class FakeEntityAdapter:
    def __init__(self) -> None:
        self.markers: dict[str, tuple[float, float, float]] = {}
        self.removed: list[str] = []
        self.respawns: list[tuple[float, float, float, float]] = []

    def spawn_marker(self, name: str, sdf: str, x: float, y: float, z: float) -> bool:
        self.markers[name] = (x, y, z)
        return True

    def remove_entity(self, name: str) -> bool:
        self.removed.append(name)
        self.markers.pop(name, None)
        return True

    def respawn_drone(self, x: float, y: float, z: float, yaw: float) -> bool:
        self.respawns.append((x, y, z, yaw))
        return True


def _fast_timeline() -> VfxTimeline:
    return VfxTimeline(
        duration_s=0.35,
        flash_end_s=0.10,
        shake_end_s=0.18,
        shockwave_stages_s=(0.0, 0.08, 0.16),
        shockwave_end_s=0.22,
        fire_stages_s=(0.0, 0.09, 0.18),
        fire_end_s=0.24,
        debris_stages_s=(0.02, 0.10, 0.20),
        debris_end_s=0.28,
        decal_end_s=0.32,
        smoke_stages_s=(0.05, 0.14, 0.22),
        smoke_end_s=0.32,
    )


def test_vfx_player_lifecycle_cleanup_and_jsonl(tmp_path: Path) -> None:
    backend = FakeVfxBackend()
    log_file = tmp_path / "vfx_events.jsonl"
    player = VfxPlayer(
        backend=backend,
        log_path=log_file,
        sfx_path=tmp_path / "vfx.wav",
        timeline=_fast_timeline(),
        use_sfx=False,
    )

    # Record baseline frames
    t = 100.0
    for _ in range(10):
        player.record_frame(t)
        t += 0.05  # 20 FPS
    assert player.baseline_fps == 20.0

    # Trigger and complete synchronously
    eid = player.trigger(5.0, 3.0, 2.0, reason="pytest_demo", blocking=True)
    assert eid == 1
    assert not player.is_active
    assert player.active_entity_count == 0
    assert len(backend.active) == 0, f"Leaked entities: {backend.active}"
    # Hero light must be modulated AND restored back to range 12.0
    assert len(backend.light_calls) >= 2
    assert backend.light_calls[-1][1] == 12.0

    # Replay works cleanly
    eid2 = player.replay(blocking=True)
    assert eid2 == 2
    assert len(backend.active) == 0

    # JSONL log contains two valid records with required fields
    lines = log_file.read_text(encoding="utf-8").strip().splitlines()
    assert len(lines) == 2
    rec = json.loads(lines[0])
    assert rec["reason"] == "pytest_demo"
    assert rec["completed"] is True
    assert rec["position"] == {"x": 5.0, "y": 3.0, "z": 2.0}
    assert "start_iso" in rec and "end_iso" in rec
    assert rec["baseline_fps"] == 20.0

    # Disabled player ignores trigger
    player.set_enabled(False)
    assert player.trigger(1.0, 1.0, 1.0, blocking=True) is None


def test_vfx_sfx_wav_generation(tmp_path: Path) -> None:
    wav_path = ensure_sfx_wav(tmp_path / "test_boom.wav")
    assert wav_path.exists()
    with wave.open(str(wav_path), "rb") as wf:
        assert wf.getnchannels() == 1
        assert wf.getframerate() == 22050
        assert wf.getnframes() > 20000


def test_waypoint_arrival_despawn_vfx_and_reset(tmp_path: Path) -> None:
    vfx_backend = FakeVfxBackend()
    player = VfxPlayer(
        backend=vfx_backend,
        log_path=tmp_path / "arrival_vfx.jsonl",
        timeline=_fast_timeline(),
        use_sfx=False,
    )
    adapter = FakeEntityAdapter()
    cmds: list[dict] = []
    states: list[str] = []
    ctrl = WaypointArrivalController(
        vfx_player=player,
        send_cmd=cmds.append,
        adapter=adapter,
        on_state_change=lambda st, _d: states.append(st),
        threshold_m=0.5,
    )

    ctrl.set_target(8.0, 4.0, 2.5, show_marker=True, async_gz=False)
    assert TARGET_MARKER_NAME in adapter.markers

    ctrl.start_goto_target(async_gz=False)
    assert ctrl.state == STATE_EN_ROUTE
    assert cmds[-1]["action"] == "GOTO"

    # Outside threshold (dist = 1.0 m) -> no trigger
    d = ctrl.update_position((7.0, 4.0, 2.5), async_gz=False)
    assert abs(d - 1.0) < 1e-6
    assert ctrl.state == STATE_EN_ROUTE
    assert not ctrl.drone_hidden

    # Inside threshold (dist = 0.3 m < 0.5 m) -> triggers on_destination_reached once!
    ctrl.update_position((7.7, 4.0, 2.5), async_gz=False)
    assert ctrl.state == STATE_ARRIVED_DESPAWNED
    assert ctrl.drone_hidden is True
    assert "Bones" in adapter.removed
    assert any(c["action"] == "EMERGENCY_STOP" for c in cmds)
    assert any(c["action"] == "DISARM" for c in cmds)
    assert player.events_logged == 1
    assert len(vfx_backend.active) == 0

    # Calling update again does not double-trigger
    ctrl.update_position((8.0, 4.0, 2.5), async_gz=False)
    assert player.events_logged == 1

    # Reset restores drone at PAD-01 and returns to IDLE
    ctrl.reset(async_gz=False)
    assert ctrl.state == STATE_IDLE
    assert ctrl.drone_hidden is False
    assert len(adapter.respawns) == 1
    assert any(c["action"] == "RESET_FAULT" for c in cmds)
