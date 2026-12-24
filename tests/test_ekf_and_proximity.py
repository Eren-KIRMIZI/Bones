"""Unit tests for EKF state estimator (incl. GPS-denied fallback) and proximity cinematic cues."""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "bones_sim"))

from bones_sim.state_estimator import EkfStateEstimator
from bones_sim.vfx_player import VfxPlayer, VfxTimeline
from bones_sim.waypoint_arrival import STATE_ARRIVED_DESPAWNED, WaypointArrivalController


class _NoopVfxBackend:
    def __init__(self) -> None:
        self.active: set[str] = set()

    def spawn(self, name: str, sdf: str, x: float, y: float, z: float) -> bool:
        self.active.add(name)
        return True

    def remove(self, name: str) -> bool:
        self.active.discard(name)
        return True

    def set_hero_light(self, diffuse, specular, rng: float) -> bool:
        return True


class _NoopAdapter:
    def __init__(self) -> None:
        self.removed: list[str] = []

    def spawn_marker(self, name: str, sdf: str, x: float, y: float, z: float) -> bool:
        return True

    def remove_entity(self, name: str) -> bool:
        self.removed.append(name)
        return True

    def respawn_drone(self, x: float, y: float, z: float, yaw: float) -> bool:
        return True


def test_ekf_gps_fusion_and_bias_estimation() -> None:
    rng = np.random.default_rng(7)
    ekf = EkfStateEstimator(initial_pos=(0.0, 0.0, 0.36))
    dt = 0.05
    true_bias = np.array([0.25, -0.15, 0.0])
    pos = np.array([0.0, 0.0, 0.36])
    vel = np.array([1.2, 0.6, 0.0])

    for i in range(120):
        pos = pos + vel * dt
        meas_acc = tuple(true_bias + rng.normal(0.0, 0.05, 3))
        ekf.predict(meas_acc, dt)
        if i % 2 == 0:
            gps = tuple(pos + rng.normal(0.0, 0.25, 3))
            assert ekf.update_gps(gps)
        ekf.update_baro(float(pos[2] + rng.normal(0.0, 0.1)))

    snap = ekf.snapshot()
    assert snap.mode == "FUSED_GPS"
    assert snap.gps_healthy is True
    err = math.dist(snap.pos, tuple(pos))
    assert err < 0.75, f"EKF position error too high: {err:.3f} m"


def test_ekf_gps_denied_outage_and_recovery() -> None:
    ekf = EkfStateEstimator(initial_pos=(0.0, 0.0, 3.0), gps_timeout_s=1.0)
    dt = 0.05
    ekf.update_gps((0.0, 0.0, 3.0))
    xy_std_before = math.sqrt(float(ekf.P[0, 0] + ekf.P[1, 1]))

    # Simulate 2.0 s GPS outage with optical flow + barometer aiding
    for _ in range(40):
        ekf.predict((0.0, 0.0, 0.0), dt)
        ekf.update_baro(3.0)
        ekf.update_optical_flow(1.0, 0.0)

    snap_out = ekf.snapshot()
    xy_std_after = math.sqrt(float(ekf.P[0, 0] + ekf.P[1, 1]))
    assert snap_out.gps_healthy is False
    assert snap_out.mode == "GPS_DENIED_BARO"
    # Horizontal uncertainty must grow without GPS position fixes
    assert xy_std_after > xy_std_before
    # Optical flow kept X estimate near 2.0 m
    assert abs(snap_out.pos[0] - 2.0) < 0.65

    # Recover GPS -> rejects huge outlier, accepts real position
    assert not ekf.update_gps((999.0, -999.0, 50.0), gate_sigma=5.0)
    assert ekf.update_gps((2.0, 0.0, 3.0))
    assert ekf.snapshot().mode == "FUSED_GPS"


def test_proximity_cinematic_stages_and_scenario_runner(tmp_path: Path) -> None:
    backend = _NoopVfxBackend()
    log_path = tmp_path / "scenario.jsonl"
    tl = VfxTimeline(
        duration_s=0.20, flash_end_s=0.06, shake_end_s=0.10,
        shockwave_stages_s=(0.0, 0.05, 0.10), shockwave_end_s=0.14,
        fire_stages_s=(0.0, 0.06, 0.12), fire_end_s=0.15,
        smoke_stages_s=(0.04, 0.09, 0.14), smoke_end_s=0.18,
    )
    player = VfxPlayer(backend=backend, log_path=log_path, timeline=tl, use_sfx=False)
    stages_seen: list[int] = []
    cmds: list[dict] = []
    ctrl = WaypointArrivalController(
        vfx_player=player,
        send_cmd=cmds.append,
        adapter=_NoopAdapter(),
        on_proximity_stage=lambda lvl, _d: stages_seen.append(lvl),
        threshold_m=0.5,
        proximity_stages_m=(12.0, 6.0, 3.0),
    )
    ctrl.set_target(10.0, 0.0, 2.0, show_marker=True, async_gz=False)
    ctrl.start_goto_target(async_gz=False)

    # Walk inward crossing 12m, 6m, 3m and finally < 0.5m
    ctrl.update_position((-1.5, 0.0, 2.0), async_gz=False)  # 11.5m -> stage 1
    ctrl.update_position((4.5, 0.0, 2.0), async_gz=False)   # 5.5m  -> stage 2
    ctrl.update_position((7.5, 0.0, 2.0), async_gz=False)   # 2.5m  -> stage 3
    assert stages_seen == [1, 2, 3]
    ctrl.update_position((9.7, 0.0, 2.0), async_gz=False)   # 0.3m  -> arrival VFX
    assert ctrl.state == STATE_ARRIVED_DESPAWNED

    # Run a 2-event cinematic scenario timeline
    player.run_scenario([
        {"delay_s": 0.0, "x": 1.0, "y": 2.0, "z": 1.5, "reason": "sc_1"},
        {"delay_s": 0.0, "x": 3.0, "y": 4.0, "z": 2.5, "reason": "sc_2"},
    ], blocking=True)
    recs = [json.loads(line) for line in log_path.read_text(encoding="utf-8").splitlines()]
    assert [r["reason"] for r in recs] == ["destination_reached", "sc_1", "sc_2"]
    assert len(backend.active) == 0
