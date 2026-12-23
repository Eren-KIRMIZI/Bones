#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export BONES_ROOT="$ROOT"
export GZ_SIM_RESOURCE_PATH="$ROOT/assets/models"
export SDF_PATH="$ROOT/assets/models"

HEADLESS="false"
PORT="8080"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --headless) HEADLESS="true"; shift ;;
    --port) PORT="$2"; shift 2 ;;
    *) echo "Usage: $0 [--headless] [--port PORT]"; exit 1 ;;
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

echo "[BONES] Launching simulation (headless=$HEADLESS) and GCS on http://localhost:$PORT"
exec ros2 launch bones_sim bones_sim.launch.py headless:="$HEADLESS" port:="$PORT"
