#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export BONES_ROOT="$ROOT"
export GZ_SIM_RESOURCE_PATH="$ROOT/assets/models"
export SDF_PATH="$ROOT/assets/models"

HEADLESS="false"
WITH_GCS="true"
RENDER_ENGINE="ogre"
WORLD_NAME="citadel"
PORT="8080"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --headless) HEADLESS="true"; shift ;;
    --no-gcs) WITH_GCS="false"; shift ;;
    --world) WORLD_NAME="$2"; shift 2 ;;
    --valley) WORLD_NAME="valley"; shift ;;
    --citadel) WORLD_NAME="citadel"; shift ;;
    --ogre2) RENDER_ENGINE="ogre2"; shift ;;
    --sw-gl) export LIBGL_ALWAYS_SOFTWARE=1; shift ;;
    --hw-gl) export LIBGL_ALWAYS_SOFTWARE=0; shift ;;
    --port) PORT="$2"; shift 2 ;;
    *) echo "Usage: $0 [--valley|--citadel|--world NAME] [--headless] [--no-gcs] [--ogre2] [--sw-gl|--hw-gl] [--port PORT]"; exit 1 ;;
  esac
done

case "$WORLD_NAME" in
  valley) WORLD_FILE="$ROOT/assets/worlds/bones_valley.sdf" ;;
  citadel|base) WORLD_FILE="$ROOT/assets/worlds/bones_base.sdf" ;;
  *) WORLD_FILE="$WORLD_NAME" ;;
esac

# ROS 2 setup scripts reference optional env vars (e.g. AMENT_TRACE_SETUP_FILES)
set +u
source /opt/ros/lyrical/setup.bash
if [[ ! -f "$ROOT/install/setup.bash" ]]; then
  echo "[BONES] Building ROS 2 workspace..."
  (cd "$ROOT" && colcon build --symlink-install)
fi
source "$ROOT/install/setup.bash"
set -u

echo "[BONES] Launching world=$WORLD_NAME ($RENDER_ENGINE, xcb) + ROS 2 (headless=$HEADLESS, gcs=$WITH_GCS, port=$PORT)"
exec ros2 launch bones_sim bones_sim.launch.py \
  world:="$WORLD_FILE" headless:="$HEADLESS" with_gcs:="$WITH_GCS" render_engine:="$RENDER_ENGINE" port:="$PORT"
