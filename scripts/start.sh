#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export BONES_ROOT="$ROOT"
export GZ_SIM_RESOURCE_PATH="$ROOT/assets/models"
export SDF_PATH="$ROOT/assets/models"

HEADLESS="false"
WITH_GCS="true"
PORT="8080"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --headless) HEADLESS="true"; shift ;;
    --no-gcs) WITH_GCS="false"; shift ;;
    --port) PORT="$2"; shift 2 ;;
    *) echo "Usage: $0 [--headless] [--no-gcs] [--port PORT]"; exit 1 ;;
  esac
done

# ROS 2 setup scripts reference optional env vars (e.g. AMENT_TRACE_SETUP_FILES)
set +u
source /opt/ros/lyrical/setup.bash
if [[ ! -f "$ROOT/install/setup.bash" ]]; then
  echo "[BONES] Building ROS 2 workspace..."
  (cd "$ROOT" && colcon build --symlink-install)
fi
source "$ROOT/install/setup.bash"
set -u

echo "[BONES] Launching Gazebo + ROS 2 (headless=$HEADLESS, gcs=$WITH_GCS, port=$PORT)"
exec ros2 launch bones_sim bones_sim.launch.py headless:="$HEADLESS" with_gcs:="$WITH_GCS" port:="$PORT"
