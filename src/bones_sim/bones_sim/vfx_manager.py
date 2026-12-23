"""Standalone cinematic VFX controller for visual-only Gazebo simulation events.

Every effect is completely independent of weapons, ammunition, explosives, or
combat mechanics — purely visual lighting, particles, smoke, and synced GCS
camera/audio playback.
"""

from __future__ import annotations

import json
import subprocess
import threading
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from bones_sim import config


MODELS_DIR = Path(__file__).resolve().parents[4] / "assets" / "models"

EFFECT_SPECS: dict[str, dict] = {
    "light_trail": {
        "model": "VfxLightTrail",
        "duration": 2.6,
        "shake": 0.25,
        "flash": 0.38,
        "sound": "trail",
        "default_pose": (4.0, -2.0, 4.2),
        "description": "Luminous moving light streak with spark trail",
    },
    "impact_flare": {
        "model": "VfxImpactFlare",
        "duration": 3.4,
        "shake": 0.55,
        "flash": 0.72,
        "sound": "flare",
        "default_pose": (8.0, -4.0, 0.1),
        "description": "Bright radial flash flare, sparks, and scorch ring",
    },
    "cinematic_burst": {
        "model": "VfxCinematicBurst",
        "duration": 9.0,
        "shake": 0.90,
        "flash": 0.92,
        "sound": "burst",
        "default_pose": (10.0, 7.0, 0.05),
        "description": "Layered flame flare, rising volumetric smoke plume, embers",
    },
    "marker_pulse": {
        "model": "VfxMarkerPulse",
        "duration": 5.5,
        "shake": 0.0,
        "flash": 0.18,
        "sound": "marker",
        "default_pose": (0.0, 0.0, 0.08),
        "description": "Tactical cyan survey marker beacon and rising motes",
    },
    "mist_plume": {
        "model": "VfxMistPlume",
        "duration": 10.0,
        "shake": 0.08,
        "flash": 0.0,
        "sound": "mist",
        "default_pose": (8.0, -3.0, 0.2),
        "description": "Atmospheric rolling mist and layered volumetric smoke bank",
    },
}


class BonesVfxManager(Node):
    """Spawns, tracks, cleans up, and broadcasts standalone visual-only VFX events."""

    def __init__(self) -> None:
        super().__init__("bones_vfx_manager")
        self.declare_parameter("models_dir", str(MODELS_DIR))
        self.models_dir = Path(self.get_parameter("models_dir").value)
        self.world = config.WORLD_NAME

        self.event_pub = self.create_publisher(String, "/bones/vfx_event", 10)
        self.alert_pub = self.create_publisher(String, "/bones/alerts", 10)
        self.create_subscription(String, "/bones/vfx_cmd", self._on_cmd, 20)

        self._lock = threading.Lock()
        self._active: dict[str, dict] = {}
        self._seq = 0

        self.create_timer(0.5, self._reap_expired)
        self.create_timer(1.0, self._publish_status)
        self.get_logger().info(f"Bones VFX manager online (models={self.models_dir})")

    def _emit_alert(self, level: str, message: str) -> None:
        m = String()
        m.data = json.dumps({"ts": time.time(), "level": level, "message": message})
        self.alert_pub.publish(m)

    def _gz_spawn(self, entity_name: str, model_dir_name: str, x: float, y: float, z: float, yaw: float) -> bool:
        sdf_path = self.models_dir / model_dir_name / "model.sdf"
        if not sdf_path.exists():
            self.get_logger().warning(f"VFX model not found: {sdf_path}")
            return False
        req = (
            f'sdf_filename: "{sdf_path}" '
            f'name: "{entity_name}" '
            f'pose: {{ position: {{ x: {x:.3f} y: {y:.3f} z: {z:.3f} }} '
            f'orientation: {{ z: {__import__("math").sin(yaw/2):.4f} w: {__import__("math").cos(yaw/2):.4f} }} }}'
        )
        try:
            res = subprocess.run(
                [
                    "gz", "service", "-s", f"/world/{self.world}/create",
                    "--reqtype", "gz.msgs.EntityFactory",
                    "--reptype", "gz.msgs.Boolean",
                    "--timeout", "1200",
                    "--req", req,
                ],
                capture_output=True,
                text=True,
                timeout=2.5,
            )
            return res.returncode == 0
        except Exception:
            return False

    def _gz_remove(self, entity_name: str) -> None:
        req = f'name: "{entity_name}" type: MODEL'
        try:
            subprocess.run(
                [
                    "gz", "service", "-s", f"/world/{self.world}/remove",
                    "--reqtype", "gz.msgs.Entity",
                    "--reptype", "gz.msgs.Boolean",
                    "--timeout", "800",
                    "--req", req,
                ],
                capture_output=True,
                text=True,
                timeout=1.8,
            )
        except Exception:
            pass

    def _on_cmd(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        if str(data.get("action", "")).upper() == "RESET" or str(data.get("effect", "")).lower() == "reset":
            self._reset_all()
            return

        effect = str(data.get("effect", "")).lower()
        spec = EFFECT_SPECS.get(effect)
        if not spec:
            return

        dx, dy, dz = spec["default_pose"]
        x = float(data.get("x", dx))
        y = float(data.get("y", dy))
        z = float(data.get("z", dz))
        yaw = float(data.get("yaw", 0.35))
        duration = float(data.get("duration", spec["duration"]))
        label = str(data.get("label", effect.upper()))

        with self._lock:
            self._seq += 1
            entity_name = f"vfx_{effect}_{self._seq}"
            now = time.time()
            entry = {
                "id": entity_name,
                "effect": effect,
                "label": label,
                "x": round(x, 2),
                "y": round(y, 2),
                "z": round(z, 2),
                "started_at": now,
                "expires_at": now + duration,
                "duration": duration,
                "shake": spec["shake"],
                "flash": spec["flash"],
                "sound": spec["sound"],
            }
            self._active[entity_name] = entry

        # Spawn asynchronously so the ROS 2 executor stays responsive
        threading.Thread(
            target=self._gz_spawn,
            args=(entity_name, spec["model"], x, y, z, yaw),
            daemon=True,
        ).start()

        ev = String()
        ev.data = json.dumps({"type": "trigger", "event": entry, "active": self._active_list()})
        self.event_pub.publish(ev)
        self._emit_alert("INFO", f"VFX played: {label} @ ({x:.1f}, {y:.1f})")

    def _active_list(self) -> list[dict]:
        with self._lock:
            return list(self._active.values())

    def _reap_expired(self) -> None:
        now = time.time()
        expired: list[str] = []
        with self._lock:
            for name, entry in list(self._active.items()):
                if now >= entry["expires_at"]:
                    expired.append(name)
                    del self._active[name]
        for name in expired:
            threading.Thread(target=self._gz_remove, args=(name,), daemon=True).start()
        if expired:
            self._publish_status()

    def _reset_all(self) -> None:
        with self._lock:
            names = list(self._active.keys())
            self._active.clear()
        for name in names:
            threading.Thread(target=self._gz_remove, args=(name,), daemon=True).start()
        ev = String()
        ev.data = json.dumps({"type": "reset", "active": []})
        self.event_pub.publish(ev)
        self._emit_alert("INFO", "All visual effects cleared")

    def _publish_status(self) -> None:
        ev = String()
        ev.data = json.dumps({"type": "status", "active": self._active_list()})
        self.event_pub.publish(ev)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BonesVfxManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
