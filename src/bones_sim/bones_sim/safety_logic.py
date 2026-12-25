"""Centralized flight-mode transition guard, command validator & sensor watchdog.

Pure Python with zero ROS / Gazebo dependencies so every safety rule is
unit-testable independently of the simulator.
"""

from __future__ import annotations

from dataclasses import dataclass

KNOWN_MODES: frozenset[str] = frozenset({
    "DISARMED",
    "ARMED",
    "TAKING_OFF",
    "HOVERING",
    "MANUAL",
    "MISSION",
    "PAUSED",
    "LANDING",
    "RTH",
    "EMERGENCY_STOP",
    "KAMIKAZE",
    "DETONATED",
})

# Explicit safe state transition table (EMERGENCY_STOP is always reachable).
ALLOWED_MODE_TRANSITIONS: dict[str, frozenset[str]] = {
    "DISARMED": frozenset({"ARMED", "TAKING_OFF", "MANUAL", "MISSION", "KAMIKAZE", "EMERGENCY_STOP"}),
    "ARMED": frozenset({"DISARMED", "TAKING_OFF", "MANUAL", "MISSION", "RTH", "LANDING", "KAMIKAZE", "EMERGENCY_STOP"}),
    "TAKING_OFF": frozenset({"HOVERING", "MANUAL", "MISSION", "PAUSED", "LANDING", "RTH", "KAMIKAZE", "EMERGENCY_STOP"}),
    "HOVERING": frozenset({"MANUAL", "MISSION", "PAUSED", "LANDING", "RTH", "DISARMED", "KAMIKAZE", "EMERGENCY_STOP"}),
    "MANUAL": frozenset({"HOVERING", "MISSION", "PAUSED", "LANDING", "RTH", "DISARMED", "KAMIKAZE", "EMERGENCY_STOP"}),
    "MISSION": frozenset({"HOVERING", "MANUAL", "PAUSED", "LANDING", "RTH", "KAMIKAZE", "EMERGENCY_STOP"}),
    "PAUSED": frozenset({"HOVERING", "MANUAL", "MISSION", "LANDING", "RTH", "KAMIKAZE", "EMERGENCY_STOP"}),
    "LANDING": frozenset({"DISARMED", "HOVERING", "RTH", "EMERGENCY_STOP"}),
    "RTH": frozenset({"HOVERING", "LANDING", "PAUSED", "MANUAL", "MISSION", "EMERGENCY_STOP"}),
    "EMERGENCY_STOP": frozenset({"DISARMED"}),
    "KAMIKAZE": frozenset({"HOVERING", "DISARMED", "DETONATED", "EMERGENCY_STOP"}),
    "DETONATED": frozenset({"DISARMED"}),
}

KNOWN_ACTIONS: frozenset[str] = frozenset({
    "ARM", "DISARM", "TAKEOFF", "LAND", "RTH", "PAUSE", "RESUME",
    "EMERGENCY_STOP", "RESET_FAULT", "SET_BATTERY", "SET_GPS_DENIED",
    "SET_EKF_CONTROL", "GOTO", "CLEAR_TRAIL", "SET_MODE",
    "MARK", "TEST_EFFECT", "CLEAR_MARK", "FIRE", "RELOAD",
    "KAMIKAZE", "CANCEL_KAMIKAZE",
})


def can_transition(current_mode: str, target_mode: str) -> bool:
    cur = str(current_mode).upper()
    tgt = str(target_mode).upper()
    if cur == tgt and cur in KNOWN_MODES:
        return True
    if tgt == "EMERGENCY_STOP":
        return True
    allowed = ALLOWED_MODE_TRANSITIONS.get(cur)
    return allowed is not None and tgt in allowed


def validate_command(
    action: str,
    current_mode: str,
    battery_pct: float,
    alt_agl: float,
    cpp_safety_level: str = "OK",
) -> tuple[bool, str]:
    """Validate a high-level command against current flight mode & safety invariants."""
    act = str(action).upper()
    mode = str(current_mode).upper()
    lvl = str(cpp_safety_level).upper()

    if act not in KNOWN_ACTIONS:
        return False, f"Bilinmeyen komut: {act}"
    if act in ("EMERGENCY_STOP", "RESET_FAULT", "SET_BATTERY", "SET_GPS_DENIED",
               "SET_EKF_CONTROL", "CLEAR_TRAIL", "CLEAR_MARK", "CANCEL_KAMIKAZE"):
        if act == "RESET_FAULT" and mode != "EMERGENCY_STOP":
            return False, "RESET_FAULT yalnızca ACİL DURDURMA modunda geçerli"
        return True, "OK"

    if mode == "EMERGENCY_STOP":
        return False, f"ACİL DURDURMA altında '{act}' engellendi — önce RESET_FAULT gönderin"

    if mode == "DETONATED" and act not in ("DISARM",):
        return False, f"DETONATED modunda '{act}' engellendi"

    if act == "ARM":
        if battery_pct < 5.0:
            return False, "Kritik batarya (<%5) — ARM engellendi"
        if not can_transition(mode, "ARMED"):
            return False, f"{mode} modundan ARM geçişine izin yok"
    elif act == "DISARM":
        if alt_agl > 0.45:
            return False, "Havadayken DISARM engellendi — önce İNİŞ yapın"
    elif act == "TAKEOFF":
        if battery_pct < 8.0:
            return False, "Düşük batarya (<%8) — kalkış engellendi"
        if lvl == "CRITICAL":
            return False, "C++ Safety Monitor KRİTİK — kalkış engellendi"
        if not can_transition(mode, "TAKING_OFF"):
            return False, f"{mode} modundan KALKIŞ geçişine izin yok"
    elif act == "GOTO":
        if lvl == "CRITICAL":
            return False, "C++ Safety Monitor KRİTİK — GOTO engellendi"
        if not can_transition(mode, "MISSION"):
            return False, f"{mode} modundan GOTO geçişine izin yok"
    elif act == "PAUSE":
        if mode not in ("MISSION", "RTH", "TAKING_OFF", "MANUAL"):
            return False, f"{mode} modunda duraklatma geçersiz"
    elif act == "RESUME":
        if mode != "PAUSED":
            return False, "RESUME yalnızca DURAKLATILDI modunda geçerli"
    return True, "OK"


@dataclass
class SensorHealth:
    odom_ok: bool = False
    imu_ok: bool = False
    lidar_ok: bool = False
    cpp_monitor_ok: bool = False
    odom_age_s: float = 999.0
    imu_age_s: float = 999.0
    lidar_age_s: float = 999.0
    cpp_age_s: float = 999.0

    @property
    def stale_sensors(self) -> list[str]:
        out: list[str] = []
        if not self.odom_ok:
            out.append("ODOM")
        if not self.imu_ok:
            out.append("IMU")
        if not self.lidar_ok:
            out.append("LIDAR")
        return out

    def to_dict(self) -> dict:
        return {
            "odom_ok": self.odom_ok,
            "imu_ok": self.imu_ok,
            "lidar_ok": self.lidar_ok,
            "cpp_monitor_ok": self.cpp_monitor_ok,
            "odom_age_s": round(min(999.0, self.odom_age_s), 2),
            "imu_age_s": round(min(999.0, self.imu_age_s), 2),
            "lidar_age_s": round(min(999.0, self.lidar_age_s), 2),
            "cpp_age_s": round(min(999.0, self.cpp_age_s), 2),
            "stale": self.stale_sensors,
        }


def evaluate_sensor_health(
    now: float,
    odom_stamp: float,
    imu_stamp: float,
    lidar_stamp: float,
    cpp_stamp: float,
    odom_timeout_s: float = 2.0,
    imu_timeout_s: float = 1.5,
    lidar_timeout_s: float = 2.5,
    cpp_timeout_s: float = 2.5,
) -> SensorHealth:
    def age(ts: float) -> float:
        return 999.0 if ts <= 0.0 else max(0.0, now - ts)

    oa, ia, la, ca = age(odom_stamp), age(imu_stamp), age(lidar_stamp), age(cpp_stamp)
    return SensorHealth(
        odom_ok=oa <= odom_timeout_s,
        imu_ok=ia <= imu_timeout_s,
        lidar_ok=la <= lidar_timeout_s,
        cpp_monitor_ok=ca <= cpp_timeout_s,
        odom_age_s=oa,
        imu_age_s=ia,
        lidar_age_s=la,
        cpp_age_s=ca,
    )
