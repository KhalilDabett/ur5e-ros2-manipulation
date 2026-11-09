#!/usr/bin/env bash
# Headless end-to-end integration test:
#   1. start Gazebo server + MoveIt (no GUI, no RViz),
#   2. reset the cylinder to A,
#   3. run the pick-and-place node,
#   4. assert that the cylinder ended at B.
#
# Usage:
#   ./scripts/integration_test.sh
#
# Environment overrides:
#   TARGET_X, TARGET_Y, TARGET_Z, TOLERANCE, RUN_TIMEOUT
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib.sh
source "${SCRIPT_DIR}/lib.sh"
ros_env

TARGET_X="${TARGET_X:--0.5}"
TARGET_Y="${TARGET_Y:--0.4}"
TARGET_Z="${TARGET_Z:-0.85}"
TOLERANCE="${TOLERANCE:-0.05}"
RUN_TIMEOUT="${RUN_TIMEOUT:-420}"

LOG_FILE="${WS_DIR}/log/integration_run.log"
mkdir -p "${WS_DIR}/log"

cleanup() {
  echo "Stopping simulation..."
  stop_stack
}
trap cleanup EXIT

echo "=== Starting headless simulation ==="
"${SCRIPT_DIR}/start_sim.sh" --headless --no-rviz

echo "=== Resetting cylinder to A ==="
"${SCRIPT_DIR}/reset_sim.sh"

echo "=== Running pick-and-place (timeout ${RUN_TIMEOUT}s) ==="
set +e
timeout "${RUN_TIMEOUT}" ros2 launch robot_move run_move.launch.py \
  >"${LOG_FILE}" 2>&1
run_status=$?
set -e

if [[ ${run_status} -ne 0 ]]; then
  echo "FAIL: run_move.launch.py exited with status ${run_status}." >&2
  tail -n 80 "${LOG_FILE}" >&2 || true
  exit 1
fi

if ! grep -q "Completed" "${LOG_FILE}"; then
  echo "FAIL: the log does not contain the completion marker." >&2
  tail -n 80 "${LOG_FILE}" >&2 || true
  exit 1
fi

echo "=== Verifying cylinder position ==="
python3 "${SCRIPT_DIR}/check_cylinder_pose.py" \
  "${TARGET_X}" "${TARGET_Y}" --z "${TARGET_Z}" --tolerance "${TOLERANCE}"

echo "=== Integration test passed ==="
