"""Unit & Monte Carlo tests for safety_logic and EkfStateEstimator."""

from __future__ import annotations

import math
import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "bones_sim"))

from bones_sim.safety_logic import (
    can_transition,
    evaluate_sensor_health,
    validate_command,
)
from bones_sim.state_estimator import EkfStateEstimator


def test_mode_transition_guard() -> None:
    assert can_transition("DISARMED", "ARMED")
    assert can_transition("ARMED", "TAKING_OFF")
    assert can_transition("MISSION", "EMERGENCY_STOP")
    assert can_transition("EMERGENCY_STOP", "DISARMED")
    # Unsafe jumps blocked
    assert not can_transition("EMERGENCY_STOP", "MISSION")
    assert not can_transition("EMERGENCY_STOP", "TAKING_OFF")
    assert not can_transition("DETONATED", "TAKING_OFF")


def test_validate_command_invariants() -> None:
    assert not validate_command("UNKNOWN_ACTION", "DISARMED", 100.0, 0.0)[0]
    assert not validate_command("TAKEOFF", "EMERGENCY_STOP", 100.0, 0.0)[0]
    assert validate_command("RESET_FAULT", "EMERGENCY_STOP", 100.0, 0.0)[0]
    assert not validate_command("RESET_FAULT", "HOVERING", 100.0, 3.0)[0]
    assert not validate_command("DISARM", "HOVERING", 80.0, 2.5)[0]
    assert validate_command("DISARM", "LANDING", 80.0, 0.1)[0]
    assert not validate_command("TAKEOFF", "ARMED", 4.0, 0.0)[0]
    assert not validate_command("TAKEOFF", "ARMED", 90.0, 0.0, cpp_safety_level="CRITICAL")[0]
    assert not validate_command("GOTO", "HOVERING", 90.0, 3.0, cpp_safety_level="CRITICAL")[0]
    assert validate_command("TAKEOFF", "ARMED", 90.0, 0.0, cpp_safety_level="OK")[0]
    assert not validate_command("PAUSE", "DISARMED", 90.0, 0.0)[0]
    assert validate_command("RESUME", "PAUSED", 90.0, 3.0)[0]


def test_sensor_health_watchdog() -> None:
    ok = evaluate_sensor_health(now=10.0, odom_stamp=9.8, imu_stamp=9.9, lidar_stamp=9.5, cpp_stamp=9.7)
    assert ok.odom_ok and ok.imu_ok and ok.lidar_ok and ok.cpp_monitor_ok
    assert ok.stale_sensors == []

    stale = evaluate_sensor_health(now=10.0, odom_stamp=6.0, imu_stamp=9.9, lidar_stamp=4.0, cpp_stamp=0.0)
    assert not stale.odom_ok and stale.imu_ok and not stale.lidar_ok and not stale.cpp_monitor_ok
    assert stale.stale_sensors == ["ODOM", "LIDAR"]
    d = stale.to_dict()
    assert d["cpp_age_s"] == 999.0 and d["stale"] == ["ODOM", "LIDAR"]


def test_ekf_monte_carlo_fusion_and_gps_denied() -> None:
    """12-seed Monte Carlo validation: GPS fusion RMS < 0.45 m, GPS-denied stays bounded."""
    dt = 0.05
    gps_rms_list: list[float] = []
    denied_std_growth: list[float] = []
    outliers_rejected = 0

    for seed in range(12):
        rng = random.Random(1000 + seed)
        ekf = EkfStateEstimator(initial_pos=(0.0, 0.0, 1.0))
        x = y = z = 0.0
        z = 1.0
        vx, vy, vz = 0.6, -0.35, 0.0
        err_sq_sum = 0.0
        n_gps = 0
        std_before = 0.0
        std_during = 0.0

        for step in range(200):
            ax = 0.12 * math.sin(step * dt * 0.8)
            ay = 0.08 * math.cos(step * dt * 0.6)
            az = 0.0
            vx += ax * dt
            vy += ay * dt
            x += vx * dt
            y += vy * dt
            z += vz * dt

            ekf.predict((ax + rng.gauss(0.0, 0.08), ay + rng.gauss(0.0, 0.08), az + rng.gauss(0.0, 0.08)), dt)
            ekf.update_baro(z + rng.gauss(0.0, 0.08))

            if 80 <= step < 140:
                if step == 80:
                    std_before = math.sqrt(float(ekf.P[0, 0] + ekf.P[1, 1]))
                ekf.update_optical_flow(vx + rng.gauss(0.0, 0.05), vy + rng.gauss(0.0, 0.05))
                if step == 139:
                    std_during = math.sqrt(float(ekf.P[0, 0] + ekf.P[1, 1]))
                    assert ekf.snapshot().gps_healthy is False
            else:
                if step == 170:
                    accepted = ekf.update_gps((x + 25.0, y - 20.0, z))
                    if not accepted:
                        outliers_rejected += 1
                else:
                    ekf.update_gps((
                        x + rng.gauss(0.0, 0.18),
                        y + rng.gauss(0.0, 0.18),
                        z + rng.gauss(0.0, 0.22),
                    ))
                snap = ekf.snapshot()
                err_sq_sum += (snap.pos[0] - x) ** 2 + (snap.pos[1] - y) ** 2 + (snap.pos[2] - z) ** 2
                n_gps += 1

        gps_rms_list.append(math.sqrt(err_sq_sum / max(1, n_gps)))
        denied_std_growth.append(std_during - std_before)

    mean_rms = sum(gps_rms_list) / len(gps_rms_list)
    assert mean_rms < 0.45, f"EKF Monte Carlo GPS RMS too high: {mean_rms:.3f} m"
    assert outliers_rejected == 12, f"Expected all 12 severe GPS outliers rejected, got {outliers_rejected}"
    assert all(g > -0.05 for g in denied_std_growth) and mean_rms > 0.0
    # Verify pure dead-reckoning (no optical flow) strictly grows XY position uncertainty
    ekf_dr = EkfStateEstimator(initial_pos=(0.0, 0.0, 2.0))
    ekf_dr.update_gps((0.0, 0.0, 2.0))
    s0 = math.sqrt(float(ekf_dr.P[0, 0] + ekf_dr.P[1, 1]))
    for _ in range(40):
        ekf_dr.predict((0.0, 0.0, 0.0), dt)
    s1 = math.sqrt(float(ekf_dr.P[0, 0] + ekf_dr.P[1, 1]))
    assert s1 > s0 + 0.05, f"Pure dead-reckoning must grow XY uncertainty: {s0:.3f} -> {s1:.3f}"
