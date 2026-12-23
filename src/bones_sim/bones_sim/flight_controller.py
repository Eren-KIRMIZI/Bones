"""Physics-backed ROS 2 flight controller and telemetry aggregator for Bones."""

from __future__ import annotations

import json
import math
import time
from collections import deque

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState, NavSatFix
from std_msgs.msg import Bool, String

from bones_sim import config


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
        self.create_subscription(Vector3, "/bones/wind", self._on_wind, 5)

        # Commands from GCS / mission manager
        self.create_subscription(String, "/bones/cmd", self._on_cmd, 20)
        self.create_subscription(Twist, "/bones/manual_vel", self._on_manual_vel, 20)
        self.create_subscription(String, "/bones/mission_state", self._on_mission_state, 10)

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

        # Targets
        self.target_alt = config.DEFAULT_TAKEOFF_ALT
        self.manual_hold_z: float | None = None
        self.goto_target: tuple[float, float, float, float | None] | None = None
        self.manual_twist = (0.0, 0.0, 0.0, 0.0)
        self.manual_stamp = 0.0
        self.imu_gyro = [0.0, 0.0, 0.0]

        # Mission snapshot echoed into telemetry
        self.mission_info: dict = {"status": "IDLE", "phase": "STANDBY", "waypoints": []}

        # Battery model (22.2V 6S 22Ah LiPo industrial pack)
        self.battery_pct = 100.0
        self.battery_v = 25.2
        self.battery_a = 1.2
        self.flight_seconds = 0.0
        self.trail: deque[list[float]] = deque(maxlen=240)
        self._last_trail_pos = [0.0, 0.0]
        self._last_step = time.monotonic()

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
        self.last_odom_time = time.monotonic()
        if math.hypot(p.x - self._last_trail_pos[0], p.y - self._last_trail_pos[1]) > 0.35:
            self.trail.append([round(p.x, 2), round(p.y, 2), round(max(0.0, p.z - config.PAD_TOP_Z), 2)])
            self._last_trail_pos = [p.x, p.y]

    def _on_imu(self, msg: Imu) -> None:
        a = msg.linear_acceleration
        g = msg.angular_velocity
        self.imu_acc = [a.x, a.y, a.z]
        self.imu_gyro = [g.x, g.y, g.z]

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

    def _on_wind(self, msg: Vector3) -> None:
        spd = math.hypot(msg.x, msg.y)
        deg = (math.degrees(math.atan2(msg.y, msg.x)) + 360.0) % 360.0
        self.wind = {"vx": round(msg.x, 2), "vy": round(msg.y, 2), "speed": round(spd, 2), "deg": round(deg, 1)}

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
        if any(abs(c) > 0.02 for c in self.manual_twist) and self.mode in ("HOVERING", "ARMED", "PAUSED"):
            self.mode = "MANUAL"
            self.manual_hold_z = self.pos[2]
        elif self.mode == "MANUAL" and abs(vz) >= 0.02:
            self.manual_hold_z = self.pos[2]

    def _on_cmd(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        action = str(data.get("action", "")).upper()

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
            self.goto_target = (config.HOME_POS[0], config.HOME_POS[1], max(self.pos[2], config.PAD_TOP_Z + 4.0), 0.40)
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
                self._emit_alert("BİLGİ", "Acil durum sıfırlandı")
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

    def _set_enable(self, enabled: bool) -> None:
        m = Bool()
        m.data = enabled
        self.enable_pub.publish(m)

    def _publish_zero(self) -> None:
        self.cmd_vel_pub.publish(Twist())

    def _world_to_body_xy(self, wx: float, wy: float) -> tuple[float, float]:
        yaw = self.rpy[2]
        c, s = math.cos(yaw), math.sin(yaw)
        return (c * wx + s * wy, -s * wx + c * wy)

    def _control_step(self) -> None:
        now = time.monotonic()
        dt = min(0.2, max(0.001, now - self._last_step))
        self._last_step = now

        if self.sim_connected and (now - self.last_odom_time) > 2.5:
            self.sim_connected = False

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

        if not self.armed or self.mode in ("DISARMED", "EMERGENCY_STOP"):
            self._publish_zero()
            return

        # Keep motors enabled while armed
        cmd = Twist()

        if self.mode == "ARMED":
            self._publish_zero()
            return

        if self.mode == "PAUSED":
            self._publish_zero()
            return

        if self.mode == "TAKING_OFF":
            err_z = self.target_alt - self.pos[2]
            cmd.linear.z = _clamp(err_z * 1.15, -0.5, 1.8)
            if abs(err_z) < 0.18:
                self.mode = "HOVERING"
                self.manual_hold_z = self.pos[2]
                self._emit_alert("BİLGİ", f"Askıda dengelendi ({self.pos[2] - config.PAD_TOP_Z:.1f} m AGL)")

        elif self.mode == "MANUAL":
            if (now - self.manual_stamp) < 0.55:
                vx, vy, vz, wz = self.manual_twist
                # Geofence guard
                if abs(self.pos[0]) > config.GEOFENCE_XY and (self.pos[0] * vx > 0):
                    vx = 0.0
                if abs(self.pos[1]) > config.GEOFENCE_XY and (self.pos[1] * vy > 0):
                    vy = 0.0
                if self.pos[2] > config.PAD_TOP_Z + config.MAX_ALT and vz > 0:
                    vz = 0.0
                # Gentle altitude-hold assist when flying horizontally with W/A/S/D
                if abs(vz) < 0.02 and self.manual_hold_z is not None:
                    vz = _clamp((self.manual_hold_z - self.pos[2]) * 1.35, -0.8, 0.9)
                else:
                    self.manual_hold_z = self.pos[2]
                cmd.linear.x, cmd.linear.y, cmd.linear.z = vx, vy, vz
                cmd.angular.z = wz
            else:
                self.mode = "HOVERING"
                self.manual_hold_z = self.pos[2]

        elif self.mode == "LANDING":
            agl = self.pos[2] - config.GROUND_REST_Z
            if agl <= 0.10:
                self.armed = False
                self.mode = "DISARMED"
                self._publish_zero()
                self._set_enable(False)
                self._emit_alert("BİLGİ", "İniş tamamlandı — motorlar kapatıldı")
                return
            descent = -0.9 if agl > 1.2 else -0.42
            cmd.linear.z = descent

        elif self.mode in ("MISSION", "RTH") and self.goto_target is not None:
            tx, ty, tz, tyaw = self.goto_target
            dx, dy, dz = tx - self.pos[0], ty - self.pos[1], tz - self.pos[2]
            dist_xy = math.hypot(dx, dy)
            wx = _clamp(dx * 0.72, -3.2, 3.2)
            wy = _clamp(dy * 0.72, -3.2, 3.2)
            bx, by = self._world_to_body_xy(wx, wy)
            cmd.linear.x = bx
            cmd.linear.y = by
            cmd.linear.z = _clamp(dz * 0.95, -1.2, 1.4)
            if dist_xy > 1.0:
                desired_yaw = math.atan2(dy, dx)
                cmd.angular.z = _clamp(_wrap_angle(desired_yaw - self.rpy[2]) * 1.1, -0.75, 0.75)
            elif tyaw is not None:
                cmd.angular.z = _clamp(_wrap_angle(tyaw - self.rpy[2]) * 1.0, -0.6, 0.6)
            if self.mode == "RTH" and dist_xy < 0.55 and abs(dz) < 0.45:
                self.goto_target = None
                self.mode = "LANDING"
                self._emit_alert("BİLGİ", "PAD-01 üzerine ulaşıldı — iniş başlatılıyor")

        else:
            # HOVERING (keep altitude locked smoothly)
            cmd = Twist()
            if self.manual_hold_z is not None:
                cmd.linear.z = _clamp((self.manual_hold_z - self.pos[2]) * 1.1, -0.6, 0.6)

        self.cmd_vel_pub.publish(cmd)

    def _nearest_obstacle_dist(self) -> float:
        """Compute closest horizontal clearance to known Citadel structures / walls."""
        px, py = self.pos[0], self.pos[1]
        best = 99.0
        for bl in config.BASE_MAP_FEATURES.get("buildings", []):
            x0, y0 = float(bl["x"]), float(bl["y"])
            x1, y1 = x0 + float(bl["w"]), y0 + float(bl["h"])
            cx = max(x0, min(px, x1))
            cy = max(y0, min(py, y1))
            d = math.hypot(px - cx, py - cy)
            if d < best:
                best = d
        # North wall y ~ 29, outer geofence edge
        best = min(best, max(0.0, 29.0 - py), max(0.0, config.GEOFENCE_XY - abs(px)))
        return round(best, 2)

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
                "mag_hdg": round((math.degrees(self.rpy[2]) + 360.0) % 360.0, 1),
            },
            "battery": {
                "pct": round(self.battery_pct, 1),
                "voltage": round(self.battery_v, 2),
                "current": round(self.battery_a, 1),
            },
            "gps": self.navsat,
            "wind": self.wind,
            "motors_rpm": rpms,
            "flight_seconds": round(self.flight_seconds, 1),
            "trail": list(self.trail),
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
