#!/usr/bin/env bash
# Record key topics for a pick-and-place run.
# Usage:
#   ./scripts/record_bag.sh [output_dir]
# Example:
#   ./scripts/record_bag.sh log/bags/demo_run
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib.sh
source "${SCRIPT_DIR}/lib.sh"
ros_env

OUT_DIR="${1:-${WS_DIR}/log/bags/pick_place_$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$(dirname "${OUT_DIR}")"

echo "Recording ROS 2 bag to: ${OUT_DIR}"
echo "Press Ctrl+C to stop recording."

exec ros2 bag record \
  -o "${OUT_DIR}" \
  /pick_place/diagnostics \
  /joint_states \
  /tf \
  /tf_static \
  /pick_place/_action/feedback \
  /pick_place/_action/status
