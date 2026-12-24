"""Autonomous mission manager for Bones: waypoint survey, observation, visual marking, and safe RTH."""

from __future__ import annotations

import json
import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from bones_sim import config
from bones_sim.path_planner import plan_path


HISTORY_PATH = Path.home() / ".local" / "share" / "bones" / "mission_history.json"


class BonesMissionManager(Node):
    """Drives autonomous observation & visual-marking missions through flight_controller."""

    def __init__(self) -> None:
        super().__init__("bones_mission_manager")
        self.cmd_pub = self.create_publisher(String, "/bones/cmd", 10)
        self.state_pub = self.create_publisher(String, "/bones/mission_state", 10)
        self.alert_pub = self.create_publisher(String, "/bones/alerts", 10)

        self.create_subscription(String, "/bones/telemetry", self._on_telemetry, 20)
        self.create_subscription(String, "/bones/mission_cmd", self._on_mission_cmd, 10)

        self.pos = [0.0, 0.0, config.GROUND_REST_Z]
        self.flight_mode = "DISARMED"

        # Active mission state
        self.status = "IDLE"  # IDLE, CLIMBING, TRANSIT, OBSERVING, MARKING, RETURNING, PAUSED, ABORTED, COMPLETED
        self.mission_id = ""
        self.mission_name = ""
        self.waypoints: list[dict] = []
        self.wp_index = 0
        self.phase_started = 0.0
        self.started_at = 0.0
        self.dwell_sec = 4.0
        self.auto_mark = True
        self.auto_rth = True
        self.loops_target = 1  # 0 = infinite loop until aborted / low battery
        self.loop_index = 1
        self.user_waypoints: list[dict] = []
        self.marked_points: list[dict] = []
        self.history: list[dict] = self._load_history()

        self.create_timer(0.25, self._tick)
        self.create_timer(0.4, self._publish_state)
        self.get_logger().info("Bones görev yöneticisi hazır")

    def _load_history(self) -> list[dict]:
        try:
            if HISTORY_PATH.exists():
                data = json.loads(HISTORY_PATH.read_text(encoding="utf-8"))
                if isinstance(data, list):
                    return data[-30:]
        except Exception:
            pass
        return []

    def _save_history(self) -> None:
        try:
            HISTORY_PATH.parent.mkdir(parents=True, exist_ok=True)
            HISTORY_PATH.write_text(json.dumps(self.history[-30:], indent=2), encoding="utf-8")
        except Exception:
            pass

    def _emit_alert(self, level: str, message: str) -> None:
        m = String()
        m.data = json.dumps({"ts": time.time(), "level": level, "message": message})
        self.alert_pub.publish(m)
        self.get_logger().info(f"[{level}] {message}")

    def _send_fc(self, payload: dict) -> None:
        m = String()
        m.data = json.dumps(payload)
        self.cmd_pub.publish(m)

    def _on_telemetry(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            p = d.get("position", {})
            self.pos = [float(p.get("x", 0.0)), float(p.get("y", 0.0)), float(p.get("z", config.GROUND_REST_Z))]
            self.flight_mode = str(d.get("mode", "DISARMED"))
        except Exception:
            pass

    def _on_mission_cmd(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        action = str(data.get("action", "")).upper()

        if action == "START":
            wps = data.get("waypoints", [])
            if not wps:
                self._emit_alert("UYARI", "Görev başlatılamadı — rota noktası seçilmedi")
                return
            self.user_waypoints = [
                {
                    "id": str(w.get("id", f"WP-{i+1:02d}")),
                    "x": max(-config.GEOFENCE_XY, min(config.GEOFENCE_XY, float(w["x"]))),
                    "y": max(-config.GEOFENCE_XY, min(config.GEOFENCE_XY, float(w["y"]))),
                    "z": max(2.0, min(config.MAX_ALT, float(w.get("z", 4.2)))),
                    "mark": bool(w.get("mark", True)),
                }
                for i, w in enumerate(wps)
            ]
            # Expand route using global A* path planner around Citadel obstacles
            planned: list[dict] = []
            cur_xy = (self.pos[0], self.pos[1])
            detour_n = 0
            for uw in self.user_waypoints:
                seg = plan_path(cur_xy, (uw["x"], uw["y"]), uw["z"])
                for px, py in seg[:-1]:
                    detour_n += 1
                    planned.append({
                        "id": f"A*-{detour_n:02d}",
                        "x": px, "y": py, "z": uw["z"],
                        "mark": False, "is_detour": True,
                    })
                planned.append(dict(uw))
                cur_xy = (uw["x"], uw["y"])
            self.waypoints = planned
            self.mission_id = f"GRV-{int(time.time()) % 100000:05d}"
            self.mission_name = str(data.get("name", f"Devriye {self.mission_id}"))
            self.dwell_sec = max(1.5, min(15.0, float(data.get("dwell_sec", 4.0))))
            self.auto_mark = bool(data.get("auto_mark", True))
            self.auto_rth = bool(data.get("auto_rth", True))
            self.loops_target = max(0, min(20, int(data.get("loops", 1))))
            self.loop_index = 1
            self.wp_index = 0
            self.marked_points = []
            self.started_at = time.time()
            self.phase_started = time.monotonic()
            self.status = "CLIMBING"
            self._send_fc({"action": "ARM"})
            self._send_fc({"action": "TAKEOFF", "alt": max(3.5, self.waypoints[0]["z"])})
            loop_txt = "sonsuz tur" if self.loops_target == 0 else f"{self.loops_target} tur"
            self._emit_alert("BİLGİ", f"{self.mission_id} başladı ({len(self.user_waypoints)} hedef, {detour_n} A* dönüş, {loop_txt})")

        elif action == "PAUSE":
            if self.status in ("CLIMBING", "TRANSIT", "OBSERVING", "MARKING", "RETURNING"):
                self._prev_status = self.status
                self.status = "PAUSED"
                self._send_fc({"action": "PAUSE"})
                self._emit_alert("UYARI", f"{self.mission_id} görevi duraklatıldı")

        elif action == "RESUME":
            if self.status == "PAUSED":
                self.status = getattr(self, "_prev_status", "TRANSIT")
                self.phase_started = time.monotonic()
                self._send_fc({"action": "RESUME"})
                if self.status == "TRANSIT" and self.wp_index < len(self.waypoints):
                    wp = self.waypoints[self.wp_index]
                    self._send_fc({"action": "GOTO", "x": wp["x"], "y": wp["y"], "z": wp["z"], "mode": "MISSION"})
                self._emit_alert("BİLGİ", f"{self.mission_id} görevi devam ediyor")

        elif action == "ABORT":
            if self.status not in ("IDLE", "COMPLETED", "ABORTED"):
                self._finish("ABORTED")
                self._send_fc({"action": "LAND"})
                self._emit_alert("UYARI", "Görev iptal edildi — güvenli iniş başlatıldı")

        elif action == "CLEAR":
            if self.status in ("IDLE", "COMPLETED", "ABORTED"):
                self.waypoints = []
                self.marked_points = []
                self.status = "IDLE"

    def _finish(self, final_status: str) -> None:
        self.status = final_status
        record = {
            "id": self.mission_id,
            "name": self.mission_name,
            "status": final_status,
            "waypoints": len(self.waypoints),
            "marked": len(self.marked_points),
            "duration_s": round(max(0.0, time.time() - self.started_at), 1),
            "finished_at": time.time(),
        }
        if self.mission_id:
            self.history.append(record)
            self.history = self.history[-30:]
            self._save_history()

    def _tick(self) -> None:
        now = time.monotonic()
        if self.status in ("IDLE", "PAUSED", "COMPLETED", "ABORTED"):
            return

        if self.flight_mode == "EMERGENCY_STOP":
            self._finish("ABORTED")
            return

        if self.status == "CLIMBING":
            agl = self.pos[2] - config.GROUND_REST_Z
            if agl >= min(3.0, self.waypoints[0]["z"] - 0.6) or self.flight_mode == "HOVERING":
                wp = self.waypoints[self.wp_index]
                self.status = "TRANSIT"
                self.phase_started = now
                self._send_fc({"action": "GOTO", "x": wp["x"], "y": wp["y"], "z": wp["z"], "mode": "MISSION"})
                self._emit_alert("BİLGİ", f"{wp['id']} noktasına gidiliyor ({wp['x']:.1f}, {wp['y']:.1f})")

        elif self.status == "TRANSIT":
            wp = self.waypoints[self.wp_index]
            dist = math.hypot(wp["x"] - self.pos[0], wp["y"] - self.pos[1])
            dz = abs((config.PAD_TOP_Z + wp["z"]) - self.pos[2])
            if wp.get("is_detour"):
                # Fly smoothly through A* corner detour without hovering
                if dist < 1.35:
                    self._advance_waypoint(now)
            elif dist < 0.85 and dz < 0.75:
                self.status = "OBSERVING"
                self.phase_started = now
                self._emit_alert("BİLGİ", f"{wp['id']} noktasına ulaşıldı — gözlem yapılıyor")

        elif self.status == "OBSERVING":
            if (now - self.phase_started) >= self.dwell_sec:
                wp = self.waypoints[self.wp_index]
                if self.auto_mark and wp.get("mark", True):
                    self.status = "MARKING"
                    self.phase_started = now
                    self.marked_points.append({"id": wp["id"], "x": wp["x"], "y": wp["y"], "ts": time.time()})
                    self._send_fc({"action": "MARK", "x": wp["x"], "y": wp["y"], "z": wp["z"]})
                    self._emit_alert("BİLGİ", f"{wp['id']} noktası kaydedildi/görsel işaretlendi")
                else:
                    self._advance_waypoint(now)

        elif self.status == "MARKING":
            if (now - self.phase_started) >= 1.2:
                self._advance_waypoint(now)

        elif self.status == "RETURNING":
            dist_home = math.hypot(config.HOME_POS[0] - self.pos[0], config.HOME_POS[1] - self.pos[1])
            agl = self.pos[2] - config.GROUND_REST_Z
            if self.flight_mode == "DISARMED" or (dist_home < 0.9 and agl < 0.25):
                self._finish("COMPLETED")
                self._emit_alert("BİLGİ", f"{self.mission_id} görevi tamamlandı — PAD-01'e güvenli iniş")

    def _advance_waypoint(self, now: float) -> None:
        self.wp_index += 1
        if self.wp_index < len(self.waypoints):
            wp = self.waypoints[self.wp_index]
            self.status = "TRANSIT"
            self.phase_started = now
            self._send_fc({"action": "GOTO", "x": wp["x"], "y": wp["y"], "z": wp["z"], "mode": "MISSION"})
            self._emit_alert("BİLGİ", f"Sonraki nokta: {wp['id']} ({wp['x']:.1f}, {wp['y']:.1f})")
        elif self.loops_target == 0 or self.loop_index < self.loops_target:
            self.loop_index += 1
            self.wp_index = 0
            wp = self.waypoints[0]
            self.status = "TRANSIT"
            self.phase_started = now
            self._send_fc({"action": "GOTO", "x": wp["x"], "y": wp["y"], "z": wp["z"], "mode": "MISSION"})
            lbl = "∞" if self.loops_target == 0 else str(self.loops_target)
            self._emit_alert("BİLGİ", f"Tur {self.loop_index}/{lbl} başlatıldı")
        elif self.auto_rth:
            self.status = "RETURNING"
            self.phase_started = now
            self._send_fc({"action": "RTH"})
            self._emit_alert("BİLGİ", "Tüm turlar tamamlandı — PAD-01'e dönülüyor")
        else:
            self._finish("COMPLETED")
            self._send_fc({"action": "PAUSE"})
            self._emit_alert("BİLGİ", f"{self.mission_id} görevi tamamlandı — askıda bekleniyor")

    def _publish_state(self) -> None:
        payload = {
            "status": self.status,
            "mission_id": self.mission_id,
            "name": self.mission_name,
            "wp_index": self.wp_index,
            "waypoints": self.waypoints,
            "loop_index": self.loop_index,
            "loops_target": self.loops_target,
            "marked_points": self.marked_points,
            "history": self.history[-12:][::-1],
        }
        m = String()
        m.data = json.dumps(payload)
        self.state_pub.publish(m)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BonesMissionManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
