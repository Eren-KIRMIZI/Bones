# BONES — Autonomous Industrial UAV Simulation

A multi-layer robotics simulation project built on **ROS 2 Lyrical**, **Gazebo Sim 10 (Jetty)**, and a native **HD Turkish PySide6 Desktop Control Panel**.

> **Scope Notice:** Bones is an unarmed, non-combat autonomous observation and route-survey UAV simulation focused on physics-backed flight control, obstacle avoidance, live telemetry/sensors, and FPV/gimbal observation.

---

## Live Demo

![Bones Live Flight & Visual Servoing Demo](docs/bones_demo.gif)

## Screenshots

| Ana Kontrol & A* Rota Planlayıcı | Canlı FPV · OpenCV OBS-01 & 360° Lidar | Canlı Grafikler & Görev Geçmişi |
| --- | --- | --- |
| ![Ana Kontrol](docs/gui_main.png) | ![FPV ve Sensörler](docs/gui_fpv_sensors.png) | ![Grafikler ve Geçmiş](docs/gui_charts_history.png) |

---

## Architecture

```mermaid
flowchart LR
  GZ["Gazebo Sim 10 (OGRE 1)\nBones UAV · Lidar · IMU · GPS · Cameras"] <-->|"ros_gz_bridge"| FC["flight_controller\nPID · Obstacle Avoidance · Failsafe"]
  FC <--> MM["mission_manager\nA* Path Planner · Multi-Lap Loop"]
  FC <--> GUI["PySide6 Desktop GUI (TR)\nAerial Map · OpenCV OBS-01 · Charts · Export"]
  MM <--> GUI
```

| Layer | Directory | Responsibility |
| --- | --- | --- |
| **Gazebo Sim 10** | `assets/`, `tools/` | Procedural **Bones** UAV mesh & PBR textures, unified **Bones Sanctuary — Citadel Valley** world (`bones_base.sdf`), collisions, multicopter motor physics, 360° `gpu_lidar`, IMU, NavSat, lazy FPV/Gimbal cameras |
| **ROS 2 Lyrical** | `src/bones_sim/` | `ros_gz_bridge` config, PID + obstacle-avoidance + low-battery failsafe `flight_controller`, A* `path_planner`, multi-lap `mission_manager`, native `desktop_gui` |
| **Desktop GUI** | `src/bones_sim/bones_sim/desktop_gui.py` | Standalone HD Turkish PySide6 control panel with real Gazebo drone portrait, real overhead aerial minimap with A* detours & live Lidar hits, holdable `W/A/S/D` buttons + keyboard teleop, Auto Mode + loop, OpenCV `OBS-01` detector, snapshot & CSV/JSON export, live charts, mission history, and logs |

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
# Default: Gazebo GUI (OGRE 1 + xcb) + ROS 2 stack + HD Turkish Desktop GUI
./scripts/start.sh

# Headless Gazebo + Desktop GUI (or add --no-gui for server-only)
./scripts/start.sh --headless
```

### Masaüstü Kontrol Paneli
- **Hava Haritası:** Gerçek Gazebo üstten görünümü üzerinde sol tık ile sarı elmas rota noktaları ekleyin, **sürükleyip taşıyın** (A* rota anında güncellenir) veya sağ tık ile silin.
- **Manuel Uçuş:** Basılı tutulabilen **W / A / S / D**, **Q / E**, **+Z / -Z** butonları **veya** klavye (`WASD`/Ok tuşları, `Q`/`E`, `Space`/`Shift`). Dinamik rüzgar telafisi (`WindEffects` + integral XY tutma) ve **%20 düşük bataryada otomatik EVE DÖN** aktiftir.
- **Rotalar ve Oto:** Özel rotaları kaydedin/yükleyin (`~/.local/share/bones/routes.json`), çoklu tur (`0 = ∞`) seçin ve **Otomatik Modu Başlat**'a basın.
- **Kamera ve Sensörler:** Canlı FPV (burun) / Gimbal kamera görüntüsü, **OpenCV `OBS-01` algılama**, tek tuşla **`OBS-01 Takip Et` (Visual Servoing)**, fotoğraf kaydı, 360° **Lidar** (`gpu_lidar`), IMU, GPS, barometre, pusula ve en yakın engel mesafesi / kaçınma durumu.
- **Grafikler ve Geçmiş:** Canlı irtifa, yer hızı, batarya ve ortalama motor RPM grafikleri, **CSV / JSON** dışa aktarma (`~/.local/share/bones/exports/`) ve kalıcı görev geçmişi tablosu (`~/.local/share/bones/mission_history.json`).
- **Otomatik Test:** `python3 scripts/test_integration.py --live` ile A* rota planlama, 360° Lidar, FPV kamera ve canlı uçuş/irtifa tutma doğrulaması.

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
