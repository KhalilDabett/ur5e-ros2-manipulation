#!/usr/bin/env bash
# Start the Gazebo + MoveIt stack in the background and wait until it is ready.
#
# Usage:
#   ./scripts/start_sim.sh [--headless] [--no-rviz]
#
# Options:
#   --headless  Run Gazebo server only (no GUI) and disable RViz.
#   --no-rviz   Keep the Gazebo GUI but do not start RViz.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib.sh
source "${SCRIPT_DIR}/lib.sh"
ros_env

headless=false
use_rviz=true

while [[ $# -gt 0 ]]; do
  case "$1" in
    --headless)
      headless=true
      use_rviz=false
      shift
      ;;
    --no-rviz)
      use_rviz=false
      shift
      ;;
    -h|--help)
      sed -n '2,14p' "$0"
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 2
      ;;
  esac
done

stop_stack

mkdir -p "${WS_DIR}/log"
LOG_FILE="${WS_DIR}/log/gazebo_move.log"
PID_FILE="${WS_DIR}/log/gazebo_move.pid"
: > "${LOG_FILE}"

echo "Starting simulation (headless=${headless}, use_rviz=${use_rviz})..."
nohup ros2 launch robot_move gazebo_move.launch.py \
  headless:="${headless}" use_rviz:="${use_rviz}" \
  >"${LOG_FILE}" 2>&1 &
echo $! > "${PID_FILE}"

echo "Waiting for controllers (log: ${LOG_FILE})..."
if ! wait_for_controllers 180; then
  echo "ERROR: controllers did not become active." >&2
  tail -n 60 "${LOG_FILE}" >&2 || true
  exit 1
fi
echo "All controllers active."

if ! wait_for_move_group 120; then
  echo "WARNING: MoveIt interfaces were not detected; the demo may wait for them." >&2
fi

echo "Simulation ready."
