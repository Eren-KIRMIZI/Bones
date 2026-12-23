# BONES — Autonomous Industrial UAV Simulation

A multi-layer robotics simulation project built on **ROS 2 Lyrical**, **Gazebo Sim 10 (Jetty)**, a native **PySide6 Desktop Control Panel**, and an optional **Web Ground Control Station (GCS)**.

> **Safety & Scope Notice:** Bones is an unarmed, non-combat autonomous observation and zone-marking UAV simulation. The optional **Cinematic VFX** module consists strictly of standalone visual-only simulation events (light trail, flash flare, layered smoke/flame plume, survey marker beacon) with no weapon, ammunition, explosive, or attack mechanics.

---

## Architecture

| Layer | Directory | Responsibility |
| --- | --- | --- |
| **Gazebo Sim 10** | `assets/`, `tools/` | Procedural **Bones** UAV mesh & PBR textures, brutalist overcast military base world (`bones_base.sdf`), collisions, multicopter motor physics, wind effects, IMU/NavSat/cameras, standalone VFX models |
| **ROS 2 Lyrical** | `src/bones_sim/` | `ros_gz_bridge` config, physics-backed `flight_controller`, autonomous `mission_manager`, standalone `vfx_manager`, native `desktop_gui`, optional `gcs_server` |
| **Desktop GUI** | `src/bones_sim/bones_sim/desktop_gui.py` | Standalone matte-charcoal PySide6 control panel with interactive minimap route drawing, holdable `W/A/S/D` buttons + keyboard teleop, Auto Mode, Visual FX, and Logs |
| **Web GCS (Optional)** | `gcs/` | Optional dark anthracite web dashboard (`./scripts/start.sh --gcs`) at `http://localhost:8080` |

---

## Visual Identity

- **Drone (`Bones / BN-01`)**: Matte anthracite composite shell, 2×2 twill carbon-fiber arms, four shrouded motor pods with cooling fins, matte-black 3-blade propellers, front dark-glass optical eye, underside 2-axis gimbal camera, ventilation louvres, exposed hex fasteners, subtle white/red LEDs, and top-deck `BONES` stencil.
- **Environment (`BaseEnvironment`)**: Wet brutalist concrete apron, expansion joints, puddles, maintenance hangar with open bay, two corrugated warehouses, control tower, perimeter blast barriers & fence, light poles, two landing pads (`PAD-01`, `PAD-02`), four observation mark zones (`MARK-01`–`MARK-04`), shipping containers, sparse cold-climate scrub, overcast sky, and volumetric fog.

---

## Features

### Physics & Flight Simulation (`tools/gen_bones.py`, `flight_controller.py`)
- 14.86 kg X-quadcopter driven by 4× `MulticopterMotorModel` plugins + `MulticopterVelocityControl`
- Balanced opposing rotor directions (`FL/RR CCW`, `FR/RL CW`)
- Collision geometry for hull, battery bay, rubber feet, terrain, pads, hangar, warehouses, tower, and perimeter
- Real-time wind gusts (`WindEffects` plugin)
- Live battery pack model (voltage, current draw proportional to thrust/climb, remaining percentage)
- Onboard sensors: 50 Hz IMU, 10 Hz NavSat GPS, 640×360 front optical camera, 640×360 underside gimbal camera

### Autonomous Missions (`mission_manager.py`)
- Queue preset safe points (`MARK-01`–`MARK-04`, `PAD-02`) or click directly on the GCS tactical map
- Autonomous takeoff → transit → hover/observe → visual zone marking (`VfxMarkerPulse`) → return to home (`PAD-01`) → auto-land
- Pause, resume, controlled abort → safe landing, emergency stop
- Mission history persisted to `~/.local/share/bones/mission_history.json`

### Standalone Cinematic VFX (`tools/gen_vfx.py`, `vfx_manager.py`)
Independent visual-only Gazebo entities paired with GCS camera shake, lens flash, and synthesized Web Audio SFX:
- **Light Trail** (`VfxLightTrail`) — luminous streak core, outer glow halo, spark particles, point light
- **Impact Flare** (`VfxImpactFlare`) — starburst rays, expanding ring, scorch decal, embers, radial light
- **Cinematic Burst** (`VfxCinematicBurst`) — multi-layered translucent flame/smoke plume, ember burst, rising smoke emitter, ambient light
- **Marker Pulse** (`VfxMarkerPulse`) — cyan concentric rings, beacon column, rising motes

### Ground Control Station (`gcs/`)
- Top bar: angular `BONES` mark, live sim connection status, callsign/serial, flight mode, UTC clock
- Live Gazebo camera switcher: `OVERVIEW`, `FRONT OPTIC`, `GIMBAL`, `CLOSE-UP`, `HANGAR`, `PAD-02`
- Interactive 2D tactical base map with live UAV heading cone, flight trail, active route, and click-to-waypoint
- Full telemetry (altitude AGL, speed, heading, climb rate, X/Y, attitude, GPS, wind, battery, 4× motor RPM bars)
- Manual flight pad + keyboard controls (`WASD` / Arrows, `Q`/`E` yaw, `Space`/`Shift` climb/descend)
- Mission queue, history log, standalone VFX controls + audio toggle, and timestamped alerts drawer

---

## Quick Start

```bash
# 1. Default: Gazebo GUI (OGRE 1 + xcb) + ROS 2 stack + native PySide6 Desktop GUI
./scripts/start.sh

# 2. Optional: also launch the Web GCS on http://localhost:8080
./scripts/start.sh --gcs

# 3. Headless Gazebo + Desktop GUI (or add --no-gui for server-only)
./scripts/start.sh --headless
```

### Desktop Control Panel Controls
- **Minimap:** Left-click to draw yellow diamond route waypoints; right-click to undo.
- **Manual Flight:** Holdable **W / A / S / D**, **Q / E** (yaw), **+Z / -Z** buttons **or** keyboard (`WASD`/Arrows, `Q`/`E`, `Space`/`Shift`).
- **Routes & Auto:** Save/load custom routes (`~/.local/share/bones/routes.json`), select **Follow drawn route**, **Patrol MARK-01..04**, or **Inspect OBS-01**, then click **Start Auto Mode**.
- **Visual FX:** Standalone visual-only Gazebo events (`LIGHT TRAIL`, `IMPACT FLARE`, `MIST PLUME`, `CINEMATIC BURST`, `MARKER PULSE`).

---

## Regenerating Procedural Assets

```bash
# Regenerate PBR textures
python3 tools/gen_textures.py

# Regenerate Bones UAV meshes + physics SDF
python3 tools/gen_bones.py

# Regenerate BaseEnvironment meshes + world SDF
python3 tools/gen_base.py

# Regenerate standalone VFX models
python3 tools/gen_vfx.py

# Fast SDF-only rebuild (keeps existing COLLADA meshes)
BONES_SDF_ONLY=1 python3 tools/gen_bones.py
BONES_SDF_ONLY=1 python3 tools/gen_base.py

# Validate SDF
SDF_PATH=$PWD/assets/models gz sdf --check assets/worlds/bones_base.sdf
```

### RViz2 (Optional)
```bash
source /opt/ros/lyrical/setup.bash
rviz2 -d config/bones.rviz
```

---

## Repository Structure

```text
Bones/
├── assets/
│   ├── models/
│   │   ├── Bones/              # UAV meshes, physics SDF, sensors, motors
│   │   ├── BaseEnvironment/    # Brutalist base meshes + collisions
│   │   ├── VfxLightTrail/      # Standalone VFX model
│   │   ├── VfxImpactFlare/     # Standalone VFX model
│   │   ├── VfxCinematicBurst/  # Standalone VFX model
│   │   └── VfxMarkerPulse/     # Standalone VFX model
│   ├── textures/               # Procedural PBR maps & decals
│   └── worlds/bones_base.sdf   # Main Gazebo Sim 10 world
├── config/bones.rviz           # RViz2 profile
├── gcs/                        # Dark industrial Web Ground Control Station
├── scripts/start.sh            # One-command launcher
├── src/bones_sim/              # ROS 2 Lyrical package (bridge, control, mission, VFX, GCS)
└── tools/                      # Procedural geometry, texture, and VFX generators
```

---

## Development Stages

- [x] Stage 1: Procedural Bones UAV, brutalist base environment, PBR textures
- [x] Stage 2: Physics, collisions, motors, wind, onboard sensors, standalone VFX models
- [x] Stage 3: ROS 2 Lyrical bridge, flight controller, mission manager, VFX controller
- [x] Stage 4: Dark industrial Web Ground Control Station + Web Audio SFX
- [x] Stage 5: Headless integration tests & documentation
