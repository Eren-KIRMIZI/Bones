#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export BONES_ROOT="$ROOT"
export GZ_SIM_RESOURCE_PATH="$ROOT/assets/models"
export SDF_PATH="$ROOT/assets/models"

HEADLESS="false"
WITH_GUI="true"
RENDER_ENGINE="ogre"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --headless) HEADLESS="true"; shift ;;
    --no-gui) WITH_GUI="false"; shift ;;
    --ogre2) RENDER_ENGINE="ogre2"; shift ;;
    --sw-gl) export LIBGL_ALWAYS_SOFTWARE=1; shift ;;
    --hw-gl) export LIBGL_ALWAYS_SOFTWARE=0; shift ;;
    *) echo "Usage: $0 [--headless] [--no-gui] [--ogre2] [--sw-gl|--hw-gl]"; exit 1 ;;
  esac
done

WORLD_FILE="$ROOT/assets/worlds/bones_base.sdf"

# ROS 2 setup scripts reference optional env vars (e.g. AMENT_TRACE_SETUP_FILES)
set +u
source /opt/ros/lyrical/setup.bash
if [[ ! -f "$ROOT/install/setup.bash" ]]; then
  echo "[BONES] Building ROS 2 workspace..."
  (cd "$ROOT" && colcon build --symlink-install)
fi
source "$ROOT/install/setup.bash"
set -u

echo "[BONES] Launching Bones Sanctuary — Citadel Valley ($RENDER_ENGINE, xcb, headless=$HEADLESS, gui=$WITH_GUI)"
exec ros2 launch bones_sim bones_sim.launch.py \
  world:="$WORLD_FILE" headless:="$HEADLESS" with_gui:="$WITH_GUI" render_engine:="$RENDER_ENGINE"
