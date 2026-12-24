#!/usr/bin/env bash
set -euo pipefail

# Record Bones ROS 2 telemetry and sensor topics in industry-standard MCAP format (Foxglove/PlotJuggler compatible).
OUT_DIR="${HOME}/.local/share/bones/bags"
mkdir -p "$OUT_DIR"
TAG="${1:-bones_$(date +%Y%m%d_%H%M%S)}"
DEST="${OUT_DIR}/${TAG}"

set +u
source /opt/ros/lyrical/setup.bash
if [[ -f "$(dirname "$0")/../install/setup.bash" ]]; then
  source "$(dirname "$0")/../install/setup.bash"
fi
set -u

echo "[BONES] Recording MCAP bag to: $DEST (Ctrl+C to stop)"
exec ros2 bag record -s mcap -o "$DEST" \
  /bones/odometry \
  /bones/imu \
  /bones/navsat \
  /bones/scan \
  /bones/telemetry \
  /bones/alerts \
  /bones/cpp_safety_monitor \
  /tf \
  /tf_static
