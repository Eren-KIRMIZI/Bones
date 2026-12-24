"""Native Gazebo Transport (gz-transport15 / gz-msgs12) client with subprocess fallback.

Eliminates `subprocess.run(["gz", "service", ...])` overhead during VFX timelines,
`Target_Marker` updates, despawn/respawn, and live weather/lighting preset switching.
Automatically adds ROS 2 vendor Python directories when running outside a sourced shell.
"""

from __future__ import annotations

import glob
import math
import shutil
import subprocess
import sys
import threading
from typing import Sequence

from bones_sim import config

# Ensure ROS 2 vendor gz.transport / gz.msgs Python bindings are importable even if PYTHONPATH omits them
for _pat in (
    "/opt/ros/*/opt/gz_transport_vendor/lib/python",
    "/opt/ros/*/opt/gz_msgs_vendor/lib/python",
):
    for _d in sorted(glob.glob(_pat)):
        if _d not in sys.path:
            sys.path.append(_d)

try:
    import gz.transport as _gz_transport
    from gz.msgs.boolean_pb2 import Boolean as _GzBoolean
    from gz.msgs.entity_pb2 import Entity as _GzEntity
    from gz.msgs.entity_factory_pb2 import EntityFactory as _GzEntityFactory
    from gz.msgs.light_pb2 import Light as _GzLight

    HAS_NATIVE_GZ = True
except Exception:
    _gz_transport = None
    _GzBoolean = _GzEntity = _GzEntityFactory = _GzLight = None
    HAS_NATIVE_GZ = False


# Lighting presets matching lights declared in assets/worlds/bones_base.sdf
ENV_LIGHT_PRESETS: dict[str, dict[str, dict]] = {
    "day": {
        "golden_sun": {"type": "DIRECTIONAL", "diffuse": (0.88, 0.80, 0.68, 1.0), "specular": (0.30, 0.26, 0.20, 1.0), "intensity": 1.0},
        "valley_sky_fill": {"type": "POINT", "diffuse": (0.46, 0.54, 0.66, 1.0), "specular": (0.12, 0.14, 0.18, 1.0), "range": 110.0},
        "hero_key": {"type": "POINT", "diffuse": (0.78, 0.72, 0.62, 1.0), "specular": (0.44, 0.38, 0.30, 1.0), "range": 12.0},
    },
    "dusk": {
        "golden_sun": {"type": "DIRECTIONAL", "diffuse": (0.82, 0.44, 0.24, 1.0), "specular": (0.35, 0.20, 0.12, 1.0), "intensity": 0.62},
        "valley_sky_fill": {"type": "POINT", "diffuse": (0.28, 0.30, 0.46, 1.0), "specular": (0.08, 0.10, 0.16, 1.0), "range": 95.0},
        "hero_key": {"type": "POINT", "diffuse": (0.95, 0.68, 0.40, 1.0), "specular": (0.50, 0.35, 0.22, 1.0), "range": 18.0},
    },
    "night": {
        "golden_sun": {"type": "DIRECTIONAL", "diffuse": (0.10, 0.14, 0.24, 1.0), "specular": (0.05, 0.08, 0.14, 1.0), "intensity": 0.22},
        "valley_sky_fill": {"type": "POINT", "diffuse": (0.10, 0.15, 0.28, 1.0), "specular": (0.04, 0.06, 0.12, 1.0), "range": 85.0},
        "hero_key": {"type": "POINT", "diffuse": (0.92, 0.86, 0.72, 1.0), "specular": (0.60, 0.55, 0.42, 1.0), "range": 26.0},
    },
}


class NativeGzClient:
    """Thread-safe persistent Gazebo Transport service client with subprocess fallback."""

    def __init__(self, world_name: str = config.WORLD_NAME) -> None:
        self.world_name = world_name
        self._lock = threading.Lock()
        self._node = None
        self._has_cli = shutil.which("gz") is not None
        if HAS_NATIVE_GZ and _gz_transport is not None:
            try:
                self._node = _gz_transport.Node()
            except Exception:
                self._node = None

    @property
    def using_native(self) -> bool:
        return self._node is not None

    def _cli_fallback(self, service: str, reqtype: str, req: str, timeout_s: float) -> bool:
        if not self._has_cli:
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

    def spawn_sdf(self, name: str, sdf: str, x: float, y: float, z: float,
                  yaw: float = 0.0, timeout_s: float = 2.5) -> bool:
        service = f"/world/{self.world_name}/create"
        if self._node is not None and _GzEntityFactory is not None and _GzBoolean is not None:
            req = _GzEntityFactory()
            req.name = name
            req.sdf = sdf
            req.pose.position.x = float(x)
            req.pose.position.y = float(y)
            req.pose.position.z = float(z)
            req.pose.orientation.z = math.sin(yaw * 0.5)
            req.pose.orientation.w = math.cos(yaw * 0.5)
            try:
                with self._lock:
                    ok, rep = self._node.request(service, req, _GzEntityFactory, _GzBoolean, int(timeout_s * 1000))
                return bool(ok and rep.data)
            except Exception:
                pass
        escaped = sdf.replace("\\", "\\\\").replace('"', '\\"')
        cli_req = (
            f'sdf: "{escaped}", name: "{name}", '
            f'pose: {{position: {{x: {x:.3f}, y: {y:.3f}, z: {z:.3f}}}}}'
        )
        return self._cli_fallback(service, "gz.msgs.EntityFactory", cli_req, timeout_s)

    def spawn_file(self, name: str, sdf_filename: str, x: float, y: float, z: float,
                   yaw: float = 0.0, timeout_s: float = 4.0) -> bool:
        service = f"/world/{self.world_name}/create"
        qz, qw = math.sin(yaw * 0.5), math.cos(yaw * 0.5)
        if self._node is not None and _GzEntityFactory is not None and _GzBoolean is not None:
            req = _GzEntityFactory()
            req.name = name
            req.sdf_filename = sdf_filename
            req.pose.position.x = float(x)
            req.pose.position.y = float(y)
            req.pose.position.z = float(z)
            req.pose.orientation.z = qz
            req.pose.orientation.w = qw
            try:
                with self._lock:
                    ok, rep = self._node.request(service, req, _GzEntityFactory, _GzBoolean, int(timeout_s * 1000))
                return bool(ok and rep.data)
            except Exception:
                pass
        cli_req = (
            f'sdf_filename: "{sdf_filename}", name: "{name}", '
            f'pose: {{position: {{x: {x:.3f}, y: {y:.3f}, z: {z:.3f}}}, '
            f'orientation: {{x: 0.0, y: 0.0, z: {qz:.5f}, w: {qw:.5f}}}}}'
        )
        return self._cli_fallback(service, "gz.msgs.EntityFactory", cli_req, timeout_s)

    def remove_model(self, name: str, timeout_s: float = 2.5) -> bool:
        service = f"/world/{self.world_name}/remove"
        if self._node is not None and _GzEntity is not None and _GzBoolean is not None:
            req = _GzEntity()
            req.name = name
            req.type = _GzEntity.MODEL
            try:
                with self._lock:
                    ok, rep = self._node.request(service, req, _GzEntity, _GzBoolean, int(timeout_s * 1000))
                return bool(ok and rep.data)
            except Exception:
                pass
        return self._cli_fallback(service, "gz.msgs.Entity", f'name: "{name}", type: MODEL', timeout_s)

    def set_light(
        self,
        name: str,
        diffuse: Sequence[float],
        specular: Sequence[float],
        rng: float = 12.0,
        light_type: str = "POINT",
        constant: float = 0.40,
        linear: float = 0.08,
        quadratic: float = 0.018,
        intensity: float = 1.0,
        timeout_s: float = 2.5,
    ) -> bool:
        service = f"/world/{self.world_name}/light_config"
        dr, dg, db, da = [float(c) for c in diffuse]
        sr, sg, sb, sa = [float(c) for c in specular]
        if self._node is not None and _GzLight is not None and _GzBoolean is not None:
            req = _GzLight()
            req.name = name
            req.type = _GzLight.DIRECTIONAL if light_type.upper() == "DIRECTIONAL" else _GzLight.POINT
            req.diffuse.r, req.diffuse.g, req.diffuse.b, req.diffuse.a = dr, dg, db, da
            req.specular.r, req.specular.g, req.specular.b, req.specular.a = sr, sg, sb, sa
            req.intensity = float(intensity)
            if light_type.upper() != "DIRECTIONAL":
                req.range = float(rng)
                req.attenuation_constant = float(constant)
                req.attenuation_linear = float(linear)
                req.attenuation_quadratic = float(quadratic)
            try:
                with self._lock:
                    ok, rep = self._node.request(service, req, _GzLight, _GzBoolean, int(timeout_s * 1000))
                return bool(ok and rep.data)
            except Exception:
                pass
        cli_req = (
            f'name: "{name}", type: {light_type.upper()}, '
            f'diffuse: {{r: {dr:.3f}, g: {dg:.3f}, b: {db:.3f}, a: {da:.3f}}}, '
            f'specular: {{r: {sr:.3f}, g: {sg:.3f}, b: {sb:.3f}, a: {sa:.3f}}}, '
            f'intensity: {intensity:.2f}'
        )
        if light_type.upper() != "DIRECTIONAL":
            cli_req += (
                f', range: {rng:.2f}, attenuation_constant: {constant}, '
                f'attenuation_linear: {linear}, attenuation_quadratic: {quadratic}'
            )
        return self._cli_fallback(service, "gz.msgs.Light", cli_req, timeout_s)

    def apply_env_preset(self, preset: str) -> bool:
        """Apply 'day', 'dusk', or 'night' lighting preset across the world."""
        cfg = ENV_LIGHT_PRESETS.get(preset.lower())
        if cfg is None:
            return False
        ok_all = True
        for lname, lprops in cfg.items():
            ok = self.set_light(
                lname,
                lprops["diffuse"],
                lprops["specular"],
                rng=float(lprops.get("range", 12.0)),
                light_type=str(lprops["type"]),
                intensity=float(lprops.get("intensity", 1.0)),
            )
            ok_all = ok_all and ok
        return ok_all
