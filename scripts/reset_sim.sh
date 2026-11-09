#!/usr/bin/env bash
# Reset the cylinder to the pick location A without restarting Gazebo.
#
# Usage:
#   ./scripts/reset_sim.sh [x] [y] [z]
#
# Defaults: 0.5 0.4 0.855 (world frame, see worlds/empty.sdf).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib.sh
source "${SCRIPT_DIR}/lib.sh"
ros_env

X="${1:-0.5}"
Y="${2:-0.4}"
Z="${3:-0.855}"

ign service -s /world/robot_world/set_pose \
  --reqtype ignition.msgs.Pose \
  --reptype ignition.msgs.Boolean \
  --timeout 5000 \
  --req "name: \"cylinder_object\", position: {x: ${X}, y: ${Y}, z: ${Z}}, orientation: {x: 0, y: 0, z: 0, w: 1}" \
  >/dev/null

echo "Cylinder reset to (${X}, ${Y}, ${Z})."
ign model --pose -m cylinder_object
