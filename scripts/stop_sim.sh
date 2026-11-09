#!/usr/bin/env bash
# Stop the Gazebo + MoveIt + RViz stack and remove the PID file.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib.sh
source "${SCRIPT_DIR}/lib.sh"

stop_stack
rm -f "${WS_DIR}/log/gazebo_move.pid"
echo "Simulation stack stopped."
