"""Physics-backed ROS 2 flight controller and telemetry aggregator for Bones."""

from __future__ import annotations

import json
import math
import random
import threading
import time
from collections import deque

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, LaserScan, NavSatFix
from std_msgs.msg import Bool, String

from bones_sim import config
from bones_sim.gz_native import NativeGzClient
from bones_sim.munitions import MunitionState
from bones_sim.safety_logic import evaluate_sensor_health, validate_command
from bones_sim.state_estimator import EkfStateEstimator
from bones_sim.waypoint_arrival import resolve_bones_sdf_path

try:
    from bones_interfaces.msg import FlightCommand as TypedFlightCommand
    from bones_interfaces.msg import SafetyStatus as TypedSafetyStatus
    HAS_BONES_INTERFACES = True
except Exception:
    TypedFlightCommand = None
    TypedSafetyStatus = None
    HAS_BONES_INTERFACES = False


def _quat_to_euler(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float, float]:
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def _wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


class BonesFlightController(Node):
    """High-level flight supervisor commanding Gazebo MulticopterVelocityControl."""

    def __init__(self) -> None:
        super().__init__("bones_flight_controller")

        # Gazebo bridged publishers
        self.cmd_vel_pub = self.create_publisher(Twist, "/bones/gazebo/command/twist", 10)
        self.enable_pub = self.create_publisher(Bool, "/bones/enable", 10)
        # Telemetry & alerts
        self.telem_pub = self.create_publisher(String, "/bones/telemetry", 10)
        self.alert_pub = self.create_publisher(String, "/bones/alerts", 10)

        # Subscriptions from Gazebo bridge
        self.create_subscription(Odometry, "/bones/odometry", self._on_odom, 20)
        self.create_subscription(Imu, "/bones/imu", self._on_imu, 20)
        self.create_subscription(NavSatFix, "/bones/navsat", self._on_navsat, 10)
        self.create_subscription(JointState, "/bones/joint_states", self._on_joints, 10)
        self.create_subscription(LaserScan, "/bones/scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Vector3, "/bones/wind", self._on_wind, 5)

        # Commands from GCS / mission manager
        self.create_subscription(String, "/bones/cmd", self._on_cmd, 20)
        self.create_subscription(Twist, "/bones/manual_vel", self._on_manual_vel, 20)
        self.create_subscription(String, "/bones/mission_state", self._on_mission_state, 10)
        if HAS_BONES_INTERFACES and TypedFlightCommand is not None:
            self.create_subscription(TypedFlightCommand, "/bones/cmd_typed", self._on_cmd_typed, 20)
        if HAS_BONES_INTERFACES and TypedSafetyStatus is not None:
            self.create_subscription(TypedSafetyStatus, "/bones/cpp_safety_status", self._on_cpp_safety_typed, 10)
        else:
            self.create_subscription(String, "/bones/cpp_safety_monitor", self._on_cpp_safety_json, 10)

        # Vehicle state
        self.armed = False
        self.mode = "DISARMED"  # DISARMED, ARMED, TAKING_OFF, HOVERING, MANUAL, MISSION, PAUSED, LANDING, RTH, EMERGENCY_STOP
        self.sim_connected = False
        self.last_odom_time = 0.0

        # Kinematics (world ENU)
        self.pos = [0.0, 0.0, config.GROUND_REST_Z]
        self.vel = [0.0, 0.0, 0.0]
        self.rpy = [0.0, 0.0, 0.40]
        self.ang_vel = [0.0, 0.0, 0.0]
        self.imu_acc = [0.0, 0.0, 9.81]
        self.navsat = {"lat": 39.9334, "lon": 32.8597, "alt": 900.4, "fix": True, "sats": 14}
        self.wind = {"vx": 0.9, "vy": -0.45, "speed": 1.01, "deg": 333.4}
        self.motor_rpms = [0.0, 0.0, 0.0, 0.0]

        # Targets & PID / smoothing state
        self.target_alt = config.DEFAULT_TAKEOFF_ALT
        self.manual_hold_z: float | None = None
        self.goto_target: tuple[float, float, float, float | None] | None = None
        self.manual_twist = (0.0, 0.0, 0.0, 0.0)
        self.manual_stamp = 0.0
        self.imu_gyro = [0.0, 0.0, 0.0]
        self._alt_int = 0.0
        self._xy_int = [0.0, 0.0]  # world-frame integral wind-drift compensator
        self._hover_xy: tuple[float, float] | None = None
        self._wind_ext_stamp = 0.0
        self._boot_mono = time.monotonic()
        self._last_cmd = [0.0, 0.0, 0.0, 0.0]  # vx, vy, vz, wz (body frame)
        self.avoidance_active = False
        self.avoidance_nearest = ("-", 99.0)
        self._last_avoid_alert = 0.0
        self._low_bat_triggered = False
        self.lidar_min_dist = 99.0
        self.lidar_nearest_normal = (0.0, 0.0)  # away-from-hit unit vector (world ENU)
        self.lidar_points: list[list[float]] = []  # world XY hit points for minimap
        self.lidar_stamp = 0.0
        self._last_manual_vz = 0.0

        # Mission snapshot echoed into telemetry
        self.mission_info: dict = {"status": "IDLE", "phase": "STANDBY", "waypoints": []}
        self.munitions = MunitionState()
        # Safe visual marking / observation beacon state (LED + translucent ring only)
        self.mark_seq = 0
        self.mark_target: tuple[float, float, float] | None = None
        self.mark_until = 0.0
        self._disconnected_alerted = False

        # Battery model (22.2V 6S 22Ah LiPo industrial pack)
        self.battery_pct = 100.0
        self.battery_v = 25.2
        self.battery_a = 1.2
        self.flight_seconds = 0.0
        self.trail: deque[list[float]] = deque(maxlen=240)
        self._last_trail_pos = [0.0, 0.0]
        self._last_step = time.monotonic()
        self._enable_heartbeat = 0.0

        # Live 9-state EKF state estimator (IMU + GPS + Barometer + GPS-denied optical flow)
        self.ekf = EkfStateEstimator(initial_pos=(0.0, 0.0, config.GROUND_REST_Z))
        self.gps_denied_sim = False
        self.use_ekf_control = False
        self._rng = random.Random(2026)
        self._state_lock = threading.Lock()
        self.gz_client = NativeGzClient(world_name=config.WORLD_NAME)

        # Sensor freshness & C++ safety monitor enforcement state
        self.last_imu_time = 0.0
        self.last_cpp_safety_time = 0.0
        self.cpp_safety: dict = {
            "level": "UNKNOWN",
            "reason": "WAITING",
            "geofence_ok": True,
            "alt_ok": True,
            "lidar_ok": True,
            "imu_vib_rms": 0.0,
            "lidar_min_m": 99.0,
        }
        self._last_cpp_alert_ts = 0.0
        self._last_stale_alert_ts = 0.0

        # Ensure motors start cleanly disabled on boot
        self._set_enable(False)
        self._publish_zero()

        # Control loop (20 Hz) and telemetry broadcast (12 Hz)
        self.create_timer(0.05, self._control_step)
        self.create_timer(0.083, self._publish_telemetry)
        self._emit_alert("BİLGİ", "Uçuş kontrolcü hazır — PAD-01 üzerinde beklemede")

    def _emit_alert(self, level: str, message: str) -> None:
        msg = String()
        msg.data = json.dumps({"ts": time.time(), "level": level, "message": message})
        self.alert_pub.publish(msg)
        self.get_logger().info(f"[{level}] {message}")

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        v = msg.twist.twist.linear
        w = msg.twist.twist.angular
        self.pos = [p.x, p.y, p.z]
        self.vel = [v.x, v.y, v.z]
        self.rpy = list(_quat_to_euler(q.x, q.y, q.z, q.w))
        self.ang_vel = [w.x, w.y, w.z]
        self.sim_connected = True
        self._disconnected_alerted = False
        self.last_odom_time = time.monotonic()
        if math.hypot(p.x - self._last_trail_pos[0], p.y - self._last_trail_pos[1]) > 0.35:
            self.trail.append([round(p.x, 2), round(p.y, 2), round(max(0.0, p.z - config.PAD_TOP_Z), 2)])
            self._last_trail_pos = [p.x, p.y]

    def _on_imu(self, msg: Imu) -> None:
        a = msg.linear_acceleration
        g = msg.angular_velocity
        self.imu_acc = [a.x, a.y, a.z]
        self.imu_gyro = [g.x, g.y, g.z]
        self.last_imu_time = time.monotonic()

    def _on_cmd_typed(self, msg) -> None:
        payload = {"action": msg.action, "x": float(msg.x), "y": float(msg.y), "z": float(msg.z), "yaw": float(msg.yaw)}
        if msg.payload_json:
            try:
                extra = json.loads(msg.payload_json)
                if isinstance(extra, dict):
                    payload.update(extra)
            except Exception:
                pass
        s = String()
        s.data = json.dumps(payload)
        self._on_cmd(s)

    def _apply_cpp_safety(self, info: dict) -> None:
        self.last_cpp_safety_time = time.monotonic()
        self.cpp_safety = info
        level = str(info.get("level", "OK")).upper()
        reason = str(info.get("reason", "NOMINAL"))
        now = time.monotonic()
        if level == "CRITICAL" and self.armed and self.mode not in ("EMERGENCY_STOP", "LANDING"):
            if (now - self._last_cpp_alert_ts) >= 2.0:
                self._last_cpp_alert_ts = now
                self._emit_alert("KRİTİK", f"C++ Safety Monitor: {reason} — güvenli askıya alma / fren")
            if reason in ("GEOFENCE_BREACH", "ALTITUDE_LIMIT") and self.mode != "RTH":
                self.goto_target = (config.HOME_POS[0], config.HOME_POS[1], config.PAD_TOP_Z + 4.0, 0.40)
                self.mode = "RTH"
            elif reason == "IMU_VIBRATION_CRITICAL":
                self.mode = "LANDING"
                self.goto_target = None
        elif level == "WARN" and self.armed and (now - self._last_cpp_alert_ts) >= 4.0:
            self._last_cpp_alert_ts = now
            self._emit_alert("UYARI", f"C++ Safety Monitor uyarısı: {reason}")

    def _on_cpp_safety_typed(self, msg) -> None:
        self._apply_cpp_safety({
            "source": msg.source,
            "level": msg.level,
            "reason": msg.reason,
            "odom_seen": bool(msg.odom_seen),
            "geofence_ok": bool(msg.geofence_ok),
            "alt_ok": bool(msg.alt_ok),
            "lidar_ok": bool(msg.lidar_ok),
            "horiz_speed_ms": round(float(msg.horiz_speed_ms), 2),
            "vert_speed_ms": round(float(msg.vert_speed_ms), 2),
            "imu_vib_rms": round(float(msg.imu_vib_rms), 3),
            "lidar_min_m": round(float(msg.lidar_min_m), 2),
        })

    def _on_cpp_safety_json(self, msg: String) -> None:
        try:
            self._apply_cpp_safety(json.loads(msg.data))
        except Exception:
            pass

    def _ctrl_pos(self) -> tuple[float, float, float]:
        """Return EKF estimated position when GPS-denied / EKF control mode is active."""
        if self.gps_denied_sim or self.use_ekf_control:
            return self.ekf.snapshot().pos
        return (self.pos[0], self.pos[1], self.pos[2])

    def _ctrl_vel(self) -> tuple[float, float, float]:
        if self.gps_denied_sim or self.use_ekf_control:
            return self.ekf.snapshot().vel
        return (self.vel[0], self.vel[1], self.vel[2])

    def _on_navsat(self, msg: NavSatFix) -> None:
        self.navsat = {
            "lat": round(msg.latitude, 6),
            "lon": round(msg.longitude, 6),
            "alt": round(msg.altitude, 1),
            "fix": msg.status.status >= 0,
            "sats": 14 if msg.status.status >= 0 else 4,
        }

    def _on_joints(self, msg: JointState) -> None:
        for i, name in enumerate(msg.name):
            if "rotor_" in name and i < len(msg.velocity):
                for idx in range(4):
                    if f"rotor_{idx}" in name:
                        # gazebo slows visual rotor spin by rotorVelocitySlowdownSim=10
                        self.motor_rpms[idx] = round(abs(msg.velocity[i]) * 10.0 * 60.0 / (2.0 * math.pi), 0)

    def _on_scan(self, msg: LaserScan) -> None:
        if not msg.ranges:
            return
        n = len(msg.ranges)
        step = max(1, n // 36)
        px, py = self.pos[0], self.pos[1]
        yaw = self.rpy[2]
        min_r = 99.0
        min_n = (0.0, 0.0)
        pts: list[list[float]] = []
        r_min = max(0.85, float(msg.range_min))
        r_max = min(28.0, float(msg.range_max))
        for i, rng in enumerate(msg.ranges):
            if not math.isfinite(rng) or rng < r_min or rng > r_max:
                continue
            ang = yaw + float(msg.angle_min) + i * float(msg.angle_increment)
            if rng < min_r:
                min_r = float(rng)
                # Vector pointing AWAY from the detected obstacle hit
                min_n = (-math.cos(ang), -math.sin(ang))
            if i % step == 0:
                wx = px + rng * math.cos(ang)
                wy = py + rng * math.sin(ang)
                pts.append([round(wx, 1), round(wy, 1)])
        self.lidar_min_dist = round(min_r, 2)
        self.lidar_nearest_normal = min_n
        self.lidar_points = pts[:36]
        self.lidar_stamp = time.monotonic()

    def _on_wind(self, msg: Vector3) -> None:
        spd = math.hypot(msg.x, msg.y)
        deg = (math.degrees(math.atan2(msg.y, msg.x)) + 360.0) % 360.0
        self.wind = {"vx": round(msg.x, 2), "vy": round(msg.y, 2), "speed": round(spd, 2), "deg": round(deg, 1)}
        self._wind_ext_stamp = time.monotonic()

    def _on_mission_state(self, msg: String) -> None:
        try:
            self.mission_info = json.loads(msg.data)
        except Exception:
            pass

    def _on_manual_vel(self, msg: Twist) -> None:
        if self.mode in ("EMERGENCY_STOP", "LANDING"):
            return
        vz = float(msg.linear.z)
        # Allow Space / +Z to auto-arm & initiate smooth climb directly from ground
        if not self.armed or self.mode in ("DISARMED", "ARMED"):
            if vz > 0.2:
                self.armed = True
                self._set_enable(True)
                self.mode = "MANUAL"
                self.manual_hold_z = max(self.pos[2] + 0.5, config.PAD_TOP_Z + 1.5)
                self._emit_alert("BİLGİ", "Manuel yükseliş algılandı — motorlar başlatıldı")
            else:
                if (time.monotonic() - self.manual_stamp) > 2.5 and any(abs(c) > 0.1 for c in (msg.linear.x, msg.linear.y, msg.angular.z)):
                    self._emit_alert("UYARI", "Hareket için önce ARM → KALKIŞ yapın (veya Space / +Z ile kalkın)")
                    self.manual_stamp = time.monotonic()
                return
        self.manual_twist = (
            _clamp(msg.linear.x, -config.MAX_XY_SPEED, config.MAX_XY_SPEED),
            _clamp(msg.linear.y, -config.MAX_XY_SPEED, config.MAX_XY_SPEED),
            _clamp(vz, -config.MAX_Z_SPEED, config.MAX_Z_SPEED),
            _clamp(msg.angular.z, -config.MAX_YAW_RATE, config.MAX_YAW_RATE),
        )
        self.manual_stamp = time.monotonic()
        if any(abs(c) > 0.02 for c in self.manual_twist) and self.mode in ("HOVERING", "ARMED", "PAUSED", "TAKING_OFF"):
            # Allow manual translation/yaw to take over seamlessly during climb;
            # keep climbing toward the commanded takeoff altitude while translating.
            was_taking_off = self.mode == "TAKING_OFF"
            self.mode = "MANUAL"
            self.manual_hold_z = self.target_alt if was_taking_off else self.pos[2]
        elif self.mode == "MANUAL" and abs(vz) >= 0.02:
            self.manual_hold_z = self.pos[2]

    def _forward_fire_point(self, distance: float = 12.0) -> tuple[float, float, float]:
        yaw = self.rpy[2]
        return (
            self.pos[0] + math.cos(yaw) * distance,
            self.pos[1] + math.sin(yaw) * distance,
            self.pos[2],
        )

    def _target_from_payload(
        self,
        data: dict,
        fallback: tuple[float, float, float] | None = None,
    ) -> tuple[float, float, float] | None:
        """Build a world-frame target from GUI/mission JSON (z is AGL)."""
        if data.get("x") is None and data.get("y") is None and data.get("z") is None:
            return fallback
        try:
            x = float(data.get("x", self.pos[0]))
            y = float(data.get("y", self.pos[1]))
            z_agl = float(data.get("z", max(1.5, self.pos[2] - config.PAD_TOP_Z)))
        except (TypeError, ValueError):
            return None
        x = max(-config.GEOFENCE_XY, min(config.GEOFENCE_XY, x))
        y = max(-config.GEOFENCE_XY, min(config.GEOFENCE_XY, y))
        z = config.PAD_TOP_Z + max(1.5, min(config.MAX_ALT, z_agl))
        return (x, y, z)

    def _on_cmd(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        action = str(data.get("action", "")).upper()
        ok_cmd, reason_cmd = validate_command(
            action,
            self.mode,
            self.battery_pct,
            self.pos[2] - config.GROUND_REST_Z,
            str(self.cpp_safety.get("level", "OK")),
        )
        if not ok_cmd:
            self._emit_alert("UYARI", reason_cmd)
            return

        if action == "ARM":
            if self.battery_pct < 5.0:
                self._emit_alert("HATA", "Kritik batarya — ARM yapılamadı")
                return
            self.armed = True
            self.mode = "ARMED"
            self._set_enable(True)
            self._emit_alert("BİLGİ", "Motorlar HAZIR (ARM) — kalkış bekleniyor")
        elif action == "DISARM":
            alt_agl = self.pos[2] - config.GROUND_REST_Z
            if alt_agl > 0.45 and self.mode != "EMERGENCY_STOP":
                self._emit_alert("UYARI", "Havadayken DISARM engellendi — önce İNİŞ yapın")
                return
            self.armed = False
            self.mode = "DISARMED"
            self.goto_target = None
            self.manual_hold_z = None
            self._publish_zero()
            self._set_enable(False)
            self._emit_alert("BİLGİ", "Motorlar kapatıldı (DISARM)")
        elif action == "TAKEOFF":
            alt = _clamp(float(data.get("alt", config.DEFAULT_TAKEOFF_ALT)), 1.5, config.MAX_ALT)
            self.armed = True
            self._set_enable(True)
            self.target_alt = config.PAD_TOP_Z + alt
            self.manual_hold_z = self.target_alt
            self.goto_target = None
            self.mode = "TAKING_OFF"
            self._emit_alert("BİLGİ", f"Kalkış başlatıldı → hedef {alt:.1f} m AGL")
        elif action == "LAND":
            self.goto_target = None
            self.manual_hold_z = None
            self.mode = "LANDING"
            self._emit_alert("BİLGİ", "Kontrollü iniş başlatıldı")
        elif action == "RTH":
            if not self.armed:
                return
            self.goto_target = (config.HOME_POS[0], config.HOME_POS[1], config.PAD_TOP_Z + 4.0, 0.40)
            self.mode = "RTH"
            self._emit_alert("BİLGİ", "Eve dönüş (PAD-01) aktif")
        elif action == "PAUSE":
            if self.mode in ("MISSION", "RTH", "TAKING_OFF", "MANUAL"):
                self.mode = "PAUSED"
                self._publish_zero()
                self._emit_alert("UYARI", "Uçuş duraklatıldı — askıda bekleniyor")
        elif action == "RESUME":
            if self.mode == "PAUSED":
                self.mode = "MISSION" if self.goto_target is not None else "HOVERING"
                self._emit_alert("BİLGİ", "Uçuş devam ediyor")
        elif action == "EMERGENCY_STOP":
            self.armed = False
            self.mode = "EMERGENCY_STOP"
            self.goto_target = None
            self.manual_hold_z = None
            self._publish_zero()
            self._set_enable(False)
            self._emit_alert("KRİTİK", "ACİL DURDURMA — itki kesildi")
        elif action == "RESET_FAULT":
            if self.mode == "EMERGENCY_STOP":
                self.mode = "DISARMED"
                self._emit_alert("BİLGİ", "Acil durdurma durumu sıfırlandı")
        elif action == "SET_BATTERY":
            pct = _clamp(float(data.get("pct", self.battery_pct)), 0.0, 100.0)
            self.battery_pct = pct
            if pct > config.LOW_BATTERY_RTH_PCT + 5.0:
                self._low_bat_triggered = False
            self._emit_alert("BİLGİ", f"Batarya simülasyon değeri ayarlandı: %{pct:.0f}")
        elif action == "SET_GPS_DENIED":
            enabled = bool(data.get("enabled", not self.gps_denied_sim))
            self.gps_denied_sim = enabled
            if enabled:
                self._emit_alert("UYARI", "GPS-Denied modu aktif — kontrol döngüsü EKF (baro + optik akış) kullanıyor")
            else:
                self._emit_alert("BİLGİ", "GPS sinyali geri geldi — EKF tam füzyon modunda")
        elif action == "SET_EKF_CONTROL":
            self.use_ekf_control = bool(data.get("enabled", not self.use_ekf_control))
            state_lbl = "EKF kestirimi" if self.use_ekf_control else "ham odometri"
            self._emit_alert("BİLGİ", f"Kontrol kaynağı değiştirildi → {state_lbl}")
        elif action == "GOTO":
            if not self.armed:
                self.armed = True
                self._set_enable(True)
            tx = _clamp(float(data.get("x", 0.0)), -config.GEOFENCE_XY, config.GEOFENCE_XY)
            ty = _clamp(float(data.get("y", 0.0)), -config.GEOFENCE_XY, config.GEOFENCE_XY)
            tz = config.PAD_TOP_Z + _clamp(float(data.get("z", 4.0)), 1.5, config.MAX_ALT)
            tyaw = data.get("yaw", None)
            self.goto_target = (tx, ty, tz, float(tyaw) if tyaw is not None else None)
            if data.get("mode"):
                self.mode = str(data["mode"]).upper()
            else:
                self.mode = "MISSION"
        elif action == "CLEAR_TRAIL":
            self.trail.clear()
        elif action == "SET_MODE":
            new_mode = str(data.get("mode", "")).upper()
            if new_mode:
                self.mode = new_mode
        elif action in ("MARK", "TEST_EFFECT"):
            # Safe visual marking beacon: LED pulse + translucent observation ring on GCS.
            # No projectile, impact or destruction — purely a navigation/observation cue.
            try:
                tx = _clamp(float(data.get("x", self.pos[0])), -config.GEOFENCE_XY, config.GEOFENCE_XY)
                ty = _clamp(float(data.get("y", self.pos[1])), -config.GEOFENCE_XY, config.GEOFENCE_XY)
                tz = config.PAD_TOP_Z + _clamp(float(data.get("z", 0.0)), 0.0, config.MAX_ALT)
            except (TypeError, ValueError):
                self._emit_alert("UYARI", "İşaret koordinatı geçersiz")
                return
            self.mark_target = (round(tx, 2), round(ty, 2), round(tz, 2))
            self.mark_seq += 1
            self.mark_until = time.monotonic() + 2.4
            label = "Efekt testi" if action == "TEST_EFFECT" else "Görsel işaretleme"
            self._emit_alert("BİLGİ", f"{label} aktif → ({tx:.1f}, {ty:.1f})")
        elif action == "CLEAR_MARK":
            self.mark_target = None
            self.mark_until = 0.0
            self._emit_alert("BİLGİ", "Görsel işaret temizlendi")
        elif action == "FIRE":
            if self.mode == "EMERGENCY_STOP":
                self._emit_alert("UYARI", "ACİL durdurma altında mühimmat atılamaz")
                return
            target = self._target_from_payload(data, self._forward_fire_point())
            if target is None:
                self._emit_alert("UYARI", "Ateş hedefi geçersiz")
                return
            now = time.monotonic()
            if not self.munitions.fire(now, target):
                if self.munitions.ammo <= 0:
                    self._emit_alert("HATA", "Mühimmat bitti — DOLDUR ile yenile")
                elif self.munitions.reload_until > now:
                    self._emit_alert("BİLGİ", "Mühimmat dolum devam ediyor")
                else:
                    self._emit_alert("BİLGİ", "Mühimmat cooldown — birkaç saniye bekleyin")
                return
            self._emit_alert("BİLGİ", f"KURŞUN SIKMA — atıldı · kalan {self.munitions.ammo}")
            tracer_name = f"tracer_{self.munitions.shot_seq}"
            tracer_sdf = '<sdf version="1.11"><model name="tracer"><static>true</static><link name="l"><visual name="v"><geometry><cylinder><radius>0.06</radius><length>0.4</length></cylinder></geometry><material><ambient>1 1 0 1</ambient><diffuse>1 1 0 1</diffuse><emissive>1 1 0 1</emissive></material></visual></link></model></sdf>'
            threading.Thread(target=self._spawn_tracer_async, args=(tracer_name, tracer_sdf, target), daemon=True).start()
        elif action == "RELOAD":
            now = time.monotonic()
            if self.munitions.begin_reload(now):
                self._emit_alert("BİLGİ", "Mühimmat doluyor...")
            else:
                self._emit_alert("BİLGİ", "Mühimmat zaten dolu veya dolum sürüyor")
        elif action == "KAMIKAZE":
            if self.mode in ("EMERGENCY_STOP", "DETONATED"):
                self._emit_alert("UYARI", "Bu modda KAMIKAZE çalıştırılamaz")
                return
            if self.battery_pct < 20.0:
                self._emit_alert("HATA", "KAMIKAZE iptal: kritik batarya (<%20)")
                return
            if data.get("x") is None and data.get("y") is None and data.get("z") is None:
                tx, ty, tz_agl = config.KAMIKAZE_DEFAULT_TARGET
                tz = config.PAD_TOP_Z + tz_agl
            else:
                target = self._target_from_payload(data)
                if target is None:
                    self._emit_alert("UYARI", "KAMIKAZE hedefi geçersiz")
                    return
                tx, ty, tz = target
                tz_agl = tz - config.PAD_TOP_Z
            target_world = (tx, ty, tz)
            now = time.monotonic()
            if not self.armed:
                self.armed = True
                self._set_enable(True)
            self.goto_target = (tx, ty, tz, None)
            if not self.munitions.start_kamikaze(now, target_world):
                self._emit_alert("UYARI", "KAMIKAZE hedefi geçersiz")
                return
            self.mode = "KAMIKAZE"
            self._emit_alert("KRİTİK", f"KAMIKAZE devrede → hedef ({tx:.1f}, {ty:.1f}) · patlayacak")
        elif action == "CANCEL_KAMIKAZE":
            now = time.monotonic()
            if self.munitions.cancel_kamikaze(now):
                self.goto_target = None
                if self.armed:
                    self.mode = "HOVERING"
                    self.manual_hold_z = self.pos[2]
                else:
                    self.mode = "DISARMED"
                    self._set_enable(False)
                self._emit_alert("BİLGİ", "KAMIKAZE iptal edildi — askıda bekliyor")

    def _detonate_kamikaze(self) -> None:
        target = self.munitions.kamikaze_target or (self.pos[0], self.pos[1], self.pos[2])
        self.munitions.detonate(time.monotonic())
        self.armed = False
        self.mode = "DETONATED"
        self.goto_target = None
        self.manual_hold_z = None
        self._publish_zero()
        self._set_enable(False)
        self._emit_alert("KRİTİK", f"KAMIKAZE PATLATTI → ({target[0]:.1f}, {target[1]:.1f})")
        # Spawn explosion effect + respawn drone at home (async)
        threading.Thread(target=self._detonate_async, args=(target,), daemon=True).start()

    def _detonate_async(self, target: tuple) -> None:
        exp_name = f"explosion_fx_{int(time.monotonic() * 10)}"
        exp_sdf = '<sdf version="1.11"><model name="explosion"><static>true</static><link name="l"><visual name="v"><geometry><sphere><radius>1.5</radius></sphere></geometry><material><ambient>1 0.3 0 0.7</ambient><diffuse>1 0.3 0 0.7</diffuse><emissive>1 0.5 0 1</emissive></material></visual></link></model></sdf>'
        self._gz_spawn(exp_name, exp_sdf, target[0], target[1], target[2])
        time.sleep(2.0)
        self._gz_remove(exp_name)
        self._gz_remove("Bones")
        time.sleep(0.5)
        self.gz_client.spawn_file("Bones", resolve_bones_sdf_path(), 0.0, 0.0, 0.36, yaw=0.45)
        with self._state_lock:
            self.pos = [0.0, 0.0, config.GROUND_REST_Z]
            self.vel = [0.0, 0.0, 0.0]
            self.armed = False
            self.mode = "DISARMED"

    def _gz_spawn(self, name: str, sdf: str, x: float, y: float, z: float) -> None:
        """Spawn a Gazebo Sim entity via NativeGzClient (protobuf, no subprocess quote issues)."""
        self.gz_client.spawn_sdf(name, sdf, x, y, z, timeout_s=2.0)

    def _gz_remove(self, name: str) -> None:
        """Remove a Gazebo Sim entity via NativeGzClient."""
        self.gz_client.remove_model(name, timeout_s=2.0)

    def _spawn_tracer_async(self, name: str, sdf: str, target: tuple) -> None:
        self._gz_spawn(name, sdf, target[0], target[1], target[2])
        time.sleep(0.5)
        self._gz_remove(name)

    def _set_enable(self, enabled: bool) -> None:
        m = Bool()
        m.data = enabled
        self.enable_pub.publish(m)

    def _publish_zero(self) -> None:
        self._last_cmd = [0.0, 0.0, 0.0, 0.0]
        self._alt_int = 0.0
        self._xy_int = [0.0, 0.0]
        self._hover_xy = None
        self.avoidance_active = False
        self.cmd_vel_pub.publish(Twist())

    def _world_to_body_xy(self, wx: float, wy: float) -> tuple[float, float]:
        yaw = self.rpy[2]
        c, s = math.cos(yaw), math.sin(yaw)
        return (c * wx + s * wy, -s * wx + c * wy)

    def _body_to_world_xy(self, bx: float, by: float) -> tuple[float, float]:
        yaw = self.rpy[2]
        c, s = math.cos(yaw), math.sin(yaw)
        return (c * bx - s * by, s * bx + c * by)

    def _obstacle_boxes(self) -> list[tuple[str, float, float, float, float, float]]:
        """Axis-aligned Citadel Valley obstacle footprints from shared config."""
        return [
            (str(o["name"]), float(o["x0"]), float(o["y0"]), float(o["x1"]), float(o["y1"]), float(o["max_h"]))
            for o in config.OBSTACLES
        ]

    def _nearest_obstacle_info(self) -> tuple[str, float, float, float]:
        """Return (name, clearance_m, nx, ny) pointing AWAY from closest active structure."""
        px, py, pz = self.pos[0], self.pos[1], self.pos[2]
        best_name, best_d, best_nx, best_ny = "DIŞ SINIR", 99.0, 0.0, 0.0

        for name, x0, y0, x1, y1, max_h in self._obstacle_boxes():
            if pz > max_h + 1.8:
                continue  # Safe overflight clearance above roof
            cx = max(x0, min(px, x1))
            cy = max(y0, min(py, y1))
            dx, dy = px - cx, py - cy
            d = math.hypot(dx, dy)
            if d < 1e-4:
                # Inside box — push out toward nearest edge
                dl, dr, db, dt = px - x0, x1 - px, py - y0, y1 - py
                m = min(dl, dr, db, dt)
                if m == dl:
                    nx, ny = -1.0, 0.0
                elif m == dr:
                    nx, ny = 1.0, 0.0
                elif m == db:
                    nx, ny = 0.0, -1.0
                else:
                    nx, ny = 0.0, 1.0
                d = 0.0
            else:
                nx, ny = dx / d, dy / d
            if d < best_d:
                best_name, best_d, best_nx, best_ny = name, d, nx, ny

        # Outer horizontal geofence boundaries
        if abs(px) > config.GEOFENCE_XY - 6.0:
            gd = max(0.0, config.GEOFENCE_XY - abs(px))
            if gd < best_d:
                best_name, best_d, best_nx, best_ny = "GÜVENLİ SINIR", gd, (-1.0 if px > 0 else 1.0), 0.0
        if py < -config.GEOFENCE_XY + 6.0:
            gd = max(0.0, config.GEOFENCE_XY + py)
            if gd < best_d:
                best_name, best_d, best_nx, best_ny = "GÜVENLİ SINIR", gd, 0.0, 1.0

        # Fuse live 360° Lidar obstacle rays (catches unmapped & dynamic obstacles!)
        # Gate by height so ground/pad return clutter cannot create a false obstacle
        # push during takeoff, climb and low-altitude hover.
        agl = pz - config.GROUND_REST_Z
        if agl > 2.2 and (time.monotonic() - self.lidar_stamp) < 1.5:
            if 0.85 <= self.lidar_min_dist < best_d:
                lnx, lny = self.lidar_nearest_normal
                if math.hypot(lnx, lny) > 0.5:
                    best_name = "LİDAR ENGEL"
                    best_d = self.lidar_min_dist
                    best_nx, best_ny = lnx, lny

        return best_name, best_d, best_nx, best_ny

    def _apply_obstacle_avoidance(
        self, wx: float, wy: float, mode: str, now: float
    ) -> tuple[float, float]:
        """Smooth potential-field + tangent-slide avoidance around Citadel walls & buildings."""
        name, d, nx, ny = self._nearest_obstacle_info()
        self.avoidance_nearest = (name, round(d, 2))
        warn_r = 4.4 if mode in ("MISSION", "RTH") else 3.2
        safe_r = 2.0

        if d >= warn_r:
            self.avoidance_active = False
            return wx, wy

        self.avoidance_active = True
        if (now - self._last_avoid_alert) > 3.5:
            self._emit_alert("UYARI", f"Engel kaçınma aktif — {name} ({d:.1f} m)")
            self._last_avoid_alert = now

        # Repulsive weight scales smoothly from 0 at warn_r to 1.0 at safe_r
        t = _clamp((warn_r - d) / max(0.5, warn_r - safe_r), 0.0, 1.35)
        dot_into = wx * nx + wy * ny  # negative means moving toward obstacle

        if dot_into < 0.0:
            # Cancel component pushing into wall smoothly
            cancel = min(1.0, t)
            wx -= cancel * dot_into * nx
            wy -= cancel * dot_into * ny

        # Active repulsive push away from surface
        push = 1.65 * (t ** 1.3)
        wx += nx * push
        wy += ny * push

        # In autonomous MISSION/RTH, add gentle tangent slide so drone flows around corners
        if mode in ("MISSION", "RTH") and self.goto_target is not None:
            tx_t, ty_t = -ny, nx
            gdx = self.goto_target[0] - self.pos[0]
            gdy = self.goto_target[1] - self.pos[1]
            if (tx_t * gdx + ty_t * gdy) < 0.0:
                tx_t, ty_t = -tx_t, -ty_t
            slide = 1.25 * min(1.0, t)
            wx += tx_t * slide
            wy += ty_t * slide

        return _clamp(wx, -3.5, 3.5), _clamp(wy, -3.5, 3.5)

    def _alt_pid(self, target_z: float, dt: float, vmax: float = 1.6) -> float:
        """Stable PD altitude controller reading EKF estimate when GPS-denied / EKF control is active."""
        pz = self._ctrl_pos()[2]
        vz = self._ctrl_vel()[2]
        err = target_z - pz
        self._alt_int = 0.0
        out = 1.55 * err - 0.55 * vz
        return _clamp(out, -vmax, vmax)

    def _slew_cmd(self, tx: float, ty: float, tz: float, tw: float, dt: float) -> Twist:
        """Smooth acceleration slew-rate limiter for crisp, oscillation-free flight."""
        max_axy = 3.4 * dt
        max_az = 5.0 * dt
        max_aw = 2.2 * dt
        lx, ly, lz, lw = self._last_cmd
        nx = lx + _clamp(tx - lx, -max_axy, max_axy)
        ny = ly + _clamp(ty - ly, -max_axy, max_axy)
        nz = lz + _clamp(tz - lz, -max_az, max_az)
        nw = lw + _clamp(tw - lw, -max_aw, max_aw)
        self._last_cmd = [nx, ny, nz, nw]
        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.linear.z = nx, ny, nz
        cmd.angular.z = nw
        return cmd

    def _control_step(self) -> None:
        now = time.monotonic()
        dt = min(0.2, max(0.001, now - self._last_step))
        self._last_step = now

        # Re-assert the Gazebo motor-enable latch periodically. A one-shot publish on
        # ARM / Space can be lost during Gazebo/DDS startup, leaving the GCS showing
        # ARMED while MulticopterVelocityControl stays disabled (WASD has no effect).
        if (now - self._enable_heartbeat) >= 0.25:
            self._enable_heartbeat = now
            self._set_enable(self.armed and self.mode != "EMERGENCY_STOP")

        # Live EKF update (rotates body-frame IMU accel to world ENU, subtracts gravity)
        if self.sim_connected:
            cr, sr = math.cos(self.rpy[0]), math.sin(self.rpy[0])
            cp, sp = math.cos(self.rpy[1]), math.sin(self.rpy[1])
            cy, sy = math.cos(self.rpy[2]), math.sin(self.rpy[2])
            ax, ay, az = self.imu_acc
            awx = (cy * cp) * ax + (cy * sp * sr - sy * cr) * ay + (cy * sp * cr + sy * sr) * az
            awy = (sy * cp) * ax + (sy * sp * sr + cy * cr) * ay + (sy * sp * cr - cy * sr) * az
            awz = (-sp) * ax + (cp * sr) * ay + (cp * cr) * az - 9.80665
            self.ekf.predict((awx, awy, awz), dt)
            # Feed noisy virtual sensor measurements so GPS-Denied realistically grows uncertainty
            baro_meas = self.pos[2] + self._rng.gauss(0.0, 0.08)
            self.ekf.update_baro(baro_meas)
            if not self.gps_denied_sim:
                self.ekf.update_gps((
                    self.pos[0] + self._rng.gauss(0.0, 0.14),
                    self.pos[1] + self._rng.gauss(0.0, 0.14),
                    self.pos[2] + self._rng.gauss(0.0, 0.18),
                ))
            else:
                self.ekf.update_optical_flow(
                    self.vel[0] + self._rng.gauss(0.0, 0.05),
                    self.vel[1] + self._rng.gauss(0.0, 0.05),
                )

        health = evaluate_sensor_health(
            now, self.last_odom_time, self.last_imu_time, self.lidar_stamp, self.last_cpp_safety_time
        )
        if self.armed and self.sim_connected and health.stale_sensors and (now - self._last_stale_alert_ts) >= 5.0:
            self._last_stale_alert_ts = now
            self._emit_alert("UYARI", f"Eski sensör verisi algılandı: {', '.join(health.stale_sensors)}")

        if self.munitions.complete_reload(now):
            self._emit_alert("BİLGİ", "Mühimmat yeniden dolduruldu")

        if self.sim_connected and (now - self.last_odom_time) > 2.5:
            self.sim_connected = False

        if (
            not self.sim_connected
            and not self._disconnected_alerted
            and self.armed
            and (self.pos[2] - config.GROUND_REST_Z) > 0.25
            and (now - self.last_odom_time) > 5.0
        ):
            self._disconnected_alerted = True
            self.mode = "HOVERING"
            self.manual_hold_z = self.pos[2]
            self.goto_target = None
            self._publish_zero()
            self._emit_alert("UYARI", "Telemetri/bağlantı koptu — askıda bekleniyor")

        # Mirror Gazebo WindEffects profile (base 1.3/-0.7 m/s + smooth 14 s gust cycle)
        if (now - self._wind_ext_stamp) > 2.0:
            t_w = now - self._boot_mono
            gust = 1.0 + 0.45 * math.sin(2.0 * math.pi * t_w / 14.0)
            ang = math.atan2(-0.7, 1.3) + 0.28 * math.sin(2.0 * math.pi * t_w / 18.0)
            base_spd = math.hypot(1.3, -0.7) * gust
            wvx = base_spd * math.cos(ang)
            wvy = base_spd * math.sin(ang)
            self.wind = {
                "vx": round(wvx, 2),
                "vy": round(wvy, 2),
                "speed": round(base_spd, 2),
                "deg": round((math.degrees(ang) + 360.0) % 360.0, 1),
            }

        # Battery consumption physics (hover ~24 A, climb/sprint higher, idle ~1.2 A)
        airborne = (self.pos[2] - config.GROUND_REST_Z) > 0.25
        spd = math.hypot(self.vel[0], self.vel[1])
        if self.armed:
            self.flight_seconds += dt if airborne else 0.0
            climb_load = max(0.0, self.vel[2]) * 6.5
            base_load = 22.0 if airborne else 4.2
            self.battery_a = base_load + spd * 2.2 + climb_load
        else:
            self.battery_a = 1.2
        # 22 Ah = 79200 As (accelerated 2.5x so telemetry visually progresses during demos)
        self.battery_pct = max(0.0, self.battery_pct - (self.battery_a * dt * 2.5) / 79200.0 * 100.0)
        self.battery_v = 21.0 + 4.2 * (self.battery_pct / 100.0) - min(0.9, self.battery_a * 0.015)

        # Low-battery auto-RTH failsafe (triggers once per flight when airborne)
        if airborne and self.armed and self.battery_pct <= config.LOW_BATTERY_RTH_PCT:
            if not self._low_bat_triggered and self.mode not in ("RTH", "LANDING", "EMERGENCY_STOP"):
                self._low_bat_triggered = True
                self.goto_target = (config.HOME_POS[0], config.HOME_POS[1], config.PAD_TOP_Z + 4.0, 0.40)
                self.mode = "RTH"
                self._emit_alert("KRİTİK", f"Düşük batarya (%{self.battery_pct:.0f}) — otomatik EVE DÖN aktif!")
        elif self.battery_pct > config.LOW_BATTERY_RTH_PCT + 5.0:
            self._low_bat_triggered = False

        if not self.armed or self.mode in ("DISARMED", "EMERGENCY_STOP"):
            self.avoidance_active = False
            name, d, _, _ = self._nearest_obstacle_info()
            self.avoidance_nearest = (name, round(d, 2))
            self._set_enable(False)
            self._publish_zero()
            return

        if self.mode == "ARMED":
            self.avoidance_active = False
            self._publish_zero()
            return

        if self.mode == "KAMIKAZE" and self.goto_target is not None:
            if self.munitions.kamikaze_due(
                self.pos, self.goto_target, now, timeout=20.0, radius=1.0, altitude=1.2
            ):
                self._detonate_kamikaze()
                return
            gx, gy, gz, gyaw = self.goto_target
            dx, dy = gx - self.pos[0], gy - self.pos[1]
            wx = _clamp(dx * 0.95 - 0.18 * self.vel[0], -3.2, 3.2)
            wy = _clamp(dy * 0.95 - 0.18 * self.vel[1], -3.2, 3.2)
            tx, ty = self._world_to_body_xy(wx, wy)
            tz = self._alt_pid(gz, dt, vmax=1.6)
            if math.hypot(dx, dy) > 1.0:
                desired_yaw = math.atan2(dy, dx)
                tw = _clamp(_wrap_angle(desired_yaw - self.rpy[2]) * 1.15 - 0.18 * self.ang_vel[2], -0.85, 0.85)
            elif gyaw is not None:
                tw = _clamp(_wrap_angle(gyaw - self.rpy[2]) * 1.05 - 0.18 * self.ang_vel[2], -0.65, 0.65)
            else:
                tw = 0.0
            cmd = self._slew_cmd(tx, ty, tz, tw, dt)
            self.cmd_vel_pub.publish(cmd)
            return

        if self.mode == "PAUSED":
            self.avoidance_active = False
            self._publish_zero()
            return

        tx = ty = tz = tw = 0.0

        if self.mode == "TAKING_OFF":
            tz = self._alt_pid(self.target_alt, dt, vmax=1.8)
            if abs(self.target_alt - self.pos[2]) < 0.16 and abs(self.vel[2]) < 0.35:
                self.mode = "HOVERING"
                self.manual_hold_z = self.target_alt
                self._emit_alert("BİLGİ", f"Askıda dengelendi ({self.pos[2] - config.PAD_TOP_Z:.1f} m AGL)")

        elif self.mode == "MANUAL":
            if (now - self.manual_stamp) < 0.55:
                self._hover_xy = None
                vx, vy, vz, wz = self.manual_twist
                if self.pos[2] > config.PAD_TOP_Z + config.MAX_ALT and vz > 0:
                    vz = 0.0
                # Convert manual body velocity → world, run obstacle avoidance, convert back
                wx, wy = self._body_to_world_xy(vx, vy)
                wx, wy = self._apply_obstacle_avoidance(wx, wy, "MANUAL", now)
                tx, ty = self._world_to_body_xy(wx, wy)
                # Smoothly lock altitude the moment vertical input stops, compensating
                # for residual climb/descent inertia during braking.
                if abs(vz) < 0.02:
                    if abs(self._last_manual_vz) >= 0.02 or self.manual_hold_z is None:
                        predicted = self.pos[2] + self.vel[2] * 0.38
                        self.manual_hold_z = _clamp(
                            predicted, config.PAD_TOP_Z + 1.0, config.PAD_TOP_Z + config.MAX_ALT
                        )
                    tz = _clamp(self._alt_pid(self.manual_hold_z, dt, vmax=2.0), -2.0, 1.6)
                else:
                    self.manual_hold_z = self.pos[2]
                    tz = vz
                self._last_manual_vz = vz
                tw = wz
            else:
                self.mode = "HOVERING"
                self.manual_hold_z = self.pos[2]
                self._last_manual_vz = 0.0

        elif self.mode == "LANDING":
            agl = self.pos[2] - config.GROUND_REST_Z
            if agl <= 0.10:
                self.armed = False
                self.mode = "DISARMED"
                self._publish_zero()
                self._set_enable(False)
                self._emit_alert("BİLGİ", "İniş tamamlandı — motorlar kapatıldı")
                return
            tz = -0.92 if agl > 1.2 else -0.40

        elif self.mode in ("MISSION", "RTH") and self.goto_target is not None:
            self._hover_xy = None
            gx, gy, gz, gyaw = self.goto_target
            dx, dy = gx - self.pos[0], gy - self.pos[1]
            dist_xy = math.hypot(dx, dy)
            # Integral XY wind-drift compensation
            if dist_xy < 6.0:
                self._xy_int[0] = _clamp(self._xy_int[0] + dx * dt * 0.35, -0.9, 0.9)
                self._xy_int[1] = _clamp(self._xy_int[1] + dy * dt * 0.35, -0.9, 0.9)
            wx = _clamp(dx * 0.80 + self._xy_int[0] - 0.18 * self.vel[0], -3.1, 3.1)
            wy = _clamp(dy * 0.80 + self._xy_int[1] - 0.18 * self.vel[1], -3.1, 3.1)
            wx, wy = self._apply_obstacle_avoidance(wx, wy, self.mode, now)
            tx, ty = self._world_to_body_xy(wx, wy)
            tz = self._alt_pid(gz, dt, vmax=1.45)
            if dist_xy > 1.0:
                desired_yaw = math.atan2(dy, dx)
                tw = _clamp(_wrap_angle(desired_yaw - self.rpy[2]) * 1.15 - 0.18 * self.ang_vel[2], -0.78, 0.78)
            elif gyaw is not None:
                tw = _clamp(_wrap_angle(gyaw - self.rpy[2]) * 1.05 - 0.18 * self.ang_vel[2], -0.62, 0.62)
            if self.mode == "RTH" and dist_xy < 0.55 and abs(gz - self.pos[2]) < 0.45:
                self.goto_target = None
                self.mode = "LANDING"
                self._emit_alert("BİLGİ", "PAD-01 üzerine ulaşıldı — iniş başlatılıyor")

        else:
            # HOVERING — PID-locked altitude + integral XY wind-drift hold
            if self._hover_xy is None:
                self._hover_xy = (self.pos[0], self.pos[1])
                self._xy_int = [0.0, 0.0]
            hdx = self._hover_xy[0] - self.pos[0]
            hdy = self._hover_xy[1] - self.pos[1]
            self._xy_int[0] = _clamp(self._xy_int[0] + hdx * dt * 0.45, -1.0, 1.0)
            self._xy_int[1] = _clamp(self._xy_int[1] + hdy * dt * 0.45, -1.0, 1.0)
            wx = _clamp(hdx * 0.95 + self._xy_int[0] - 0.25 * self.vel[0], -1.8, 1.8)
            wy = _clamp(hdy * 0.95 + self._xy_int[1] - 0.25 * self.vel[1], -1.8, 1.8)
            wx, wy = self._apply_obstacle_avoidance(wx, wy, "MANUAL", now)
            tx, ty = self._world_to_body_xy(wx, wy)
            if self.manual_hold_z is not None:
                tz = self._alt_pid(self.manual_hold_z, dt, vmax=0.9)

        cmd = self._slew_cmd(tx, ty, tz, tw, dt)
        self.cmd_vel_pub.publish(cmd)

    def _nearest_obstacle_dist(self) -> float:
        return self._nearest_obstacle_info()[1]

    def _publish_telemetry(self) -> None:
        agl = max(0.0, self.pos[2] - config.GROUND_REST_Z)
        horiz_spd = math.hypot(self.vel[0], self.vel[1])
        # Synthesize believable RPM estimate only when armed and joint_states hasn't published yet
        rpms = list(self.motor_rpms)
        if not self.armed:
            rpms = [0.0, 0.0, 0.0, 0.0]
        elif max(rpms) < 50.0:
            base = 6900.0 if agl > 0.25 else 2400.0
            rpms = [round(base + (horiz_spd * 210.0) + (i % 2) * 85.0, 0) for i in range(4)]

        # Standard ISA barometric pressure estimate at Ankara elevation (~900 m + AGL)
        abs_alt = 900.0 + agl
        baro_hpa = round(1013.25 * ((1.0 - 2.25577e-5 * abs_alt) ** 5.25588), 1)
        obs_dist = self._nearest_obstacle_dist()

        payload = {
            "ts": time.time(),
            "vehicle": config.VEHICLE_NAME,
            "callsign": config.VEHICLE_CALLSIGN,
            "serial": config.SERIAL_NUMBER,
            "sim_connected": self.sim_connected,
            "armed": self.armed,
            "mode": self.mode,
            "position": {
                "x": round(self.pos[0], 2),
                "y": round(self.pos[1], 2),
                "z": round(self.pos[2], 2),
                "alt_agl": round(agl, 2),
            },
            "velocity": {
                "vx": round(self.vel[0], 2),
                "vy": round(self.vel[1], 2),
                "vz": round(self.vel[2], 2),
                "ground_speed": round(horiz_spd, 2),
            },
            "attitude": {
                "roll_deg": round(math.degrees(self.rpy[0]), 1),
                "pitch_deg": round(math.degrees(self.rpy[1]), 1),
                "yaw_deg": round((math.degrees(self.rpy[2]) + 360.0) % 360.0, 1),
            },
            "imu": {
                "ax": round(self.imu_acc[0], 2),
                "ay": round(self.imu_acc[1], 2),
                "az": round(self.imu_acc[2], 2),
                "gx": round(self.imu_gyro[0], 3),
                "gy": round(self.imu_gyro[1], 3),
                "gz": round(self.imu_gyro[2], 3),
            },
            "sensors": {
                "baro_hpa": baro_hpa,
                "alt_msl": round(abs_alt, 1),
                "obstacle_dist": obs_dist,
                "obstacle_name": self.avoidance_nearest[0],
                "avoidance_active": self.avoidance_active,
                "mag_hdg": round((math.degrees(self.rpy[2]) + 360.0) % 360.0, 1),
                "lidar_active": (time.monotonic() - self.lidar_stamp) < 2.0,
                "lidar_min_dist": self.lidar_min_dist if (time.monotonic() - self.lidar_stamp) < 2.0 else obs_dist,
                "lidar_points": self.lidar_points if (time.monotonic() - self.lidar_stamp) < 2.0 else [],
            },
            "battery": {
                "pct": round(self.battery_pct, 1),
                "voltage": round(self.battery_v, 2),
                "current": round(self.battery_a, 1),
            },
            "gps": (
                {"lat": 0.0, "lon": 0.0, "alt": round(abs_alt, 1), "fix": False, "sats": 0}
                if self.gps_denied_sim
                else self.navsat
            ),
            "ekf": {
                **self.ekf.snapshot().__dict__,
                "gps_denied_sim": self.gps_denied_sim,
                "control_source": "EKF" if (self.gps_denied_sim or self.use_ekf_control) else "ODOM",
            },
            "cpp_safety": self.cpp_safety,
            "health": evaluate_sensor_health(
                time.monotonic(),
                self.last_odom_time,
                self.last_imu_time,
                self.lidar_stamp,
                self.last_cpp_safety_time,
            ).to_dict(),
            "wind": self.wind,
            "motors_rpm": rpms,
            "flight_seconds": round(self.flight_seconds, 1),
            "trail": list(self.trail),
            "mark": {
                "seq": self.mark_seq,
                "active": time.monotonic() < self.mark_until,
                "target": list(self.mark_target) if self.mark_target else None,
            },
            "munitions": self.munitions.status_dict(time.monotonic()),
            "mission": self.mission_info,
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.telem_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BonesFlightController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
