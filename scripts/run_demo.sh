#!/usr/bin/env bash
# Run the pick-and-place node against an already-running simulation.
#
# Any extra arguments are forwarded to run_move.launch.py, for example:
#   ./scripts/run_demo.sh params_file:=/path/to/pick_place.yaml
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib.sh
source "${SCRIPT_DIR}/lib.sh"
ros_env

if ! wait_for_controllers 10; then
  echo "ERROR: the simulation is not ready. Run ./scripts/start_sim.sh first." >&2
  exit 1
fi

exec ros2 launch robot_move run_move.launch.py "$@"
