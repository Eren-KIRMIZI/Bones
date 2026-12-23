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
    --hw-gl) export LIBGL_ALWAYS_SOFTWARE=0; shift ;;
    --sw-gl) export LIBGL_ALWAYS_SOFTWARE=1; shift ;;
    --port) PORT="$2"; shift 2 ;;
    *) echo "Usage: $0 [--headless] [--no-gcs] [--sw-gl|--hw-gl] [--port PORT]"; exit 1 ;;
  esac
done

# Auto-enable software rendering on VMware SVGA (fixes Ogre2 flicker / disappearing scene)
if [[ -z "${LIBGL_ALWAYS_SOFTWARE:-}" ]] && grep -qis "0x15ad" /sys/class/drm/card*/device/vendor 2>/dev/null; then
  export LIBGL_ALWAYS_SOFTWARE=1
  echo "[BONES] VMware GPU detected — enabling LIBGL_ALWAYS_SOFTWARE=1 (Mesa llvmpipe) for flicker-free Gazebo"
fi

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
