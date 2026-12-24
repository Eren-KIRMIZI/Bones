"""Autonomous Waypoint Arrival & Despawn State Machine (Target_Marker -> Hide -> VFX -> Reset).

Decoupled from flight_controller internals:
- Manages a visual `Target_Marker` beacon in Gazebo Sim 10.
- Activates "Hedefe Git" by publishing standard GOTO commands via a provided callback.
- Monitors 3D Euclidean distance between the vehicle and `Target_Marker`.
- When distance < threshold (default 0.5 m), fires `on_destination_reached()` once:
  * Publishes stop/disarm commands so physics motion halts cleanly.
  * Despawns/hides the `Bones` 3D model in Gazebo.
  * Triggers the independent `VfxPlayer` at that exact coordinate.
- `reset()` clears active VFX, respawns `Bones` at PAD-01 using the exact model SDF path,
  and resets the controller state back to IDLE.
"""

from __future__ import annotations

import math
from pathlib import Path
import shutil
import subprocess
import threading
import time
from typing import Callable, Protocol

from bones_sim import config
from bones_sim.vfx_player import VfxPlayer

TARGET_MARKER_NAME = "Target_Marker"
DEFAULT_TARGET_POS = (8.5, 4.5, 2.2)
DEFAULT_ARRIVAL_THRESHOLD_M = 0.5

STATE_IDLE = "IDLE"
STATE_EN_ROUTE = "EN_ROUTE"
STATE_ARRIVED_DESPAWNED = "ARRIVED_DESPAWNED"

STATE_TR = {
    STATE_IDLE: "BOŞTA",
    STATE_EN_ROUTE: "HEDEFE GİDİYOR",
    STATE_ARRIVED_DESPAWNED: "VARIŞ YAPILDI · GİZLENDİ",
}


def build_target_marker_sdf(name: str = TARGET_MARKER_NAME) -> str:
    return (
        f'<sdf version="1.11"><model name="{name}"><static>true</static>'
        '<link name="marker_link">'
        '<visual name="core"><cast_shadows>false</cast_shadows>'
        '<geometry><sphere><radius>0.34</radius></sphere></geometry>'
        '<material><ambient>0.12 0.85 0.96 1</ambient><diffuse>0.14 0.90 1.0 1</diffuse>'
        '<emissive>0.12 0.72 0.86 1</emissive><transparency>0.18</transparency></material></visual>'
        '<visual name="halo"><cast_shadows>false</cast_shadows>'
        '<geometry><sphere><radius>0.62</radius></sphere></geometry>'
        '<material><ambient>0.16 0.80 0.95 1</ambient><diffuse>0.18 0.82 0.98 1</diffuse>'
        '<emissive>0.10 0.45 0.62 1</emissive><transparency>0.72</transparency></material></visual>'
        '<visual name="ring"><cast_shadows>false</cast_shadows>'
        '<geometry><cylinder><radius>0.78</radius><length>0.06</length></cylinder></geometry>'
        '<material><ambient>0.98 0.76 0.22 1</ambient><diffuse>0.98 0.78 0.24 1</diffuse>'
        '<emissive>0.85 0.62 0.14 1</emissive><transparency>0.28</transparency></material></visual>'
        '</link></model></sdf>'
    )


def resolve_bones_sdf_path() -> Path | None:
    candidates = [
        Path(config.__file__).resolve().parents[3] / "assets" / "models" / "Bones" / "bones.sdf",
        Path.cwd() / "assets" / "models" / "Bones" / "bones.sdf",
    ]
    for c in candidates:
        if c.exists():
            return c
    return None


class SceneEntityAdapter(Protocol):
    def spawn_marker(self, name: str, sdf: str, x: float, y: float, z: float) -> bool: ...
    def remove_entity(self, name: str) -> bool: ...
    def respawn_drone(self, x: float, y: float, z: float, yaw: float) -> bool: ...


class GazeboEntityAdapter:
    def __init__(self, world_name: str = config.WORLD_NAME) -> None:
        self.world_name = world_name
        self._has_gz = shutil.which("gz") is not None

    def _run(self, service: str, reqtype: str, req: str, timeout_s: float = 3.0) -> bool:
        if not self._has_gz:
            return False
        try:
            res = subprocess.run(
                [
                    "gz", "service", "-s", service,
                    "--reqtype", reqtype,
                    "--reptype", "gz.msgs.Boolean",
                    "--timeout", str(int(timeout_s * 1000)),
                    "--req", req,
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=timeout_s + 1.0,
            )
            return res.returncode == 0
        except Exception:
            return False

    def spawn_marker(self, name: str, sdf: str, x: float, y: float, z: float) -> bool:
        self.remove_entity(name)
        escaped = sdf.replace("\\", "\\\\").replace('"', '\\"')
        req = (
            f'sdf: "{escaped}", name: "{name}", '
            f'pose: {{position: {{x: {x:.3f}, y: {y:.3f}, z: {z:.3f}}}}}'
        )
        return self._run(f"/world/{self.world_name}/create", "gz.msgs.EntityFactory", req)

    def remove_entity(self, name: str) -> bool:
        req = f'name: "{name}", type: MODEL'
        return self._run(f"/world/{self.world_name}/remove", "gz.msgs.Entity", req)

    def respawn_drone(self, x: float, y: float, z: float, yaw: float = 0.45) -> bool:
        self.remove_entity(config.VEHICLE_NAME)
        time.sleep(0.25)
        sdf_path = resolve_bones_sdf_path()
        if sdf_path is None:
            return False
        qz = math.sin(yaw * 0.5)
        qw = math.cos(yaw * 0.5)
        req = (
            f'sdf_filename: "{sdf_path}", name: "{config.VEHICLE_NAME}", '
            f'pose: {{position: {{x: {x:.3f}, y: {y:.3f}, z: {z:.3f}}}, '
            f'orientation: {{x: 0.0, y: 0.0, z: {qz:.5f}, w: {qw:.5f}}}}}'
        )
        return self._run(f"/world/{self.world_name}/create", "gz.msgs.EntityFactory", req, timeout_s=4.0)


class WaypointArrivalController:
    """State machine managing `Target_Marker`, Euclidean arrival check, despawn, VFX and reset."""

    def __init__(
        self,
        vfx_player: VfxPlayer,
        send_cmd: Callable[[dict], None],
        adapter: SceneEntityAdapter | None = None,
        on_state_change: Callable[[str, float], None] | None = None,
        threshold_m: float = DEFAULT_ARRIVAL_THRESHOLD_M,
    ) -> None:
        self.vfx = vfx_player
        self.send_cmd = send_cmd
        self.adapter: SceneEntityAdapter = adapter if adapter is not None else GazeboEntityAdapter()
        self.on_state_change = on_state_change

        self.target: tuple[float, float, float] = DEFAULT_TARGET_POS
        self.threshold_m: float = max(0.2, float(threshold_m))
        self.state: str = STATE_IDLE
        self.marker_visible: bool = False
        self.last_distance_m: float = 0.0
        self.drone_hidden: bool = False
        self._lock = threading.Lock()
        self._arrived_once = False

    def set_target(self, x: float, y: float, z: float, show_marker: bool = True, async_gz: bool = True) -> None:
        tx = max(-config.GEOFENCE_XY, min(config.GEOFENCE_XY, float(x)))
        ty = max(-config.GEOFENCE_XY, min(config.GEOFENCE_XY, float(y)))
        tz = max(config.PAD_TOP_Z + 1.5, min(config.PAD_TOP_Z + config.MAX_ALT, float(z)))
        self.target = (round(tx, 2), round(ty, 2), round(tz, 2))
        if show_marker:
            self.marker_visible = True
            sdf = build_target_marker_sdf(TARGET_MARKER_NAME)
            if async_gz:
                threading.Thread(
                    target=self.adapter.spawn_marker,
                    args=(TARGET_MARKER_NAME, sdf, tx, ty, tz),
                    daemon=True,
                ).start()
            else:
                self.adapter.spawn_marker(TARGET_MARKER_NAME, sdf, tx, ty, tz)

    def start_goto_target(self, async_gz: bool = True) -> None:
        """Show Target_Marker and direct the existing flight controller to fly to it."""
        tx, ty, tz = self.target
        self.set_target(tx, ty, tz, show_marker=True, async_gz=async_gz)
        with self._lock:
            self.state = STATE_EN_ROUTE
            self._arrived_once = False
            self.drone_hidden = False
        agl_z = max(1.5, tz - config.PAD_TOP_Z)
        self.send_cmd({"action": "GOTO", "x": tx, "y": ty, "z": agl_z, "mode": "MISSION"})
        self._notify()

    def update_position(self, pos: tuple[float, float, float], async_gz: bool = True) -> float:
        """Compute Euclidean distance and trigger `on_destination_reached()` once when below threshold."""
        tx, ty, tz = self.target
        dist = math.sqrt((pos[0] - tx) ** 2 + (pos[1] - ty) ** 2 + (pos[2] - tz) ** 2)
        self.last_distance_m = dist
        should_trigger = False
        with self._lock:
            if self.state == STATE_EN_ROUTE and not self._arrived_once and dist < self.threshold_m:
                self._arrived_once = True
                self.state = STATE_ARRIVED_DESPAWNED
                should_trigger = True
        if should_trigger:
            self.on_destination_reached(async_gz=async_gz)
        return dist

    def on_destination_reached(self, async_gz: bool = True) -> None:
        """Pause/stop physics commands, hide/despawn drone model, and fire VFX at Target_Marker."""
        tx, ty, tz = self.target
        self.drone_hidden = True
        # Halt existing flight controller cleanly via public /bones/cmd interface
        self.send_cmd({"action": "EMERGENCY_STOP"})
        self.send_cmd({"action": "DISARM"})
        if async_gz:
            threading.Thread(
                target=self.adapter.remove_entity,
                args=(config.VEHICLE_NAME,),
                daemon=True,
            ).start()
        else:
            self.adapter.remove_entity(config.VEHICLE_NAME)
        self.vfx.trigger(tx, ty, tz, reason="destination_reached", blocking=not async_gz)
        self._notify()

    def reset(self, async_gz: bool = True) -> None:
        """Cancel active VFX, respawn Bones at PAD-01, and return state machine to IDLE."""
        self.vfx.cancel(wait=not async_gz)
        with self._lock:
            self.state = STATE_IDLE
            self._arrived_once = False
            self.drone_hidden = False
        home_x, home_y = config.HOME_POS
        home_z = config.PAD_TOP_Z + 0.273  # 0.368 m exact match to bones_base.sdf
        if async_gz:
            threading.Thread(target=self._reset_gz_worker, args=(home_x, home_y, home_z), daemon=True).start()
        else:
            self._reset_gz_worker(home_x, home_y, home_z)
        self._notify()

    def _reset_gz_worker(self, hx: float, hy: float, hz: float) -> None:
        self.adapter.respawn_drone(hx, hy, hz, yaw=0.45)
        self.send_cmd({"action": "RESET_FAULT"})
        self.send_cmd({"action": "DISARM"})

    def shutdown(self) -> None:
        if self.marker_visible:
            self.adapter.remove_entity(TARGET_MARKER_NAME)
            self.marker_visible = False

    def _notify(self) -> None:
        if self.on_state_change is not None:
            try:
                self.on_state_change(self.state, self.last_distance_m)
            except Exception:
                pass
