#!/usr/bin/env bash
# End-to-end test for the task-level action interface:
#   1. start Gazebo + MoveIt headless,
#   2. start the PickPlace action server,
#   3. send one goal through /pick_place,
#   4. assert that the cylinder reached B.
#
# Usage:
#   ./scripts/action_test.sh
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

SERVER_LOG="${WS_DIR}/log/action_server.log"
GOAL_LOG="${WS_DIR}/log/action_goal.log"

cleanup() {
  echo "Stopping action server and simulation..."
  stop_stack
}
trap cleanup EXIT

echo "=== Starting headless simulation ==="
"${SCRIPT_DIR}/start_sim.sh" --headless --no-rviz

echo "=== Resetting cylinder to A ==="
"${SCRIPT_DIR}/reset_sim.sh"

echo "=== Starting PickPlace action server ==="
nohup ros2 launch robot_move run_action_server.launch.py \
  >"${SERVER_LOG}" 2>&1 &

deadline=$((SECONDS + 120))
while (( SECONDS < deadline )); do
  if ros2 action list 2>/dev/null | grep -q '^/pick_place$'; then
    break
  fi
  sleep 1
done

if ! ros2 action list 2>/dev/null | grep -q '^/pick_place$'; then
  echo "FAIL: /pick_place action was not advertised." >&2
  tail -n 80 "${SERVER_LOG}" >&2 || true
  exit 1
fi
echo "Action server ready."

GOAL='{"object_id":"cylinder1","pick_pose":{"header":{"frame_id":"base_link"},"pose":{"position":{"x":0.5,"y":0.4,"z":0.13},"orientation":{"x":0.0,"y":1.0,"z":0.0,"w":0.0}}},"place_pose":{"header":{"frame_id":"base_link"},"pose":{"position":{"x":-0.5,"y":-0.4,"z":0.13},"orientation":{"x":-1.0,"y":0.0,"z":0.0,"w":0.0}}},"approach_offset":0.22,"pre_grasp_offset":0.07,"attach_object":true}'

echo "=== Sending action goal (timeout ${RUN_TIMEOUT}s) ==="
set +e
timeout "${RUN_TIMEOUT}" ros2 action send_goal \
  /pick_place robot_move_interfaces/action/PickPlace "${GOAL}" --feedback \
  >"${GOAL_LOG}" 2>&1
goal_status=$?
set -e

if [[ ${goal_status} -ne 0 ]]; then
  echo "FAIL: ros2 action send_goal exited with status ${goal_status}." >&2
  tail -n 120 "${GOAL_LOG}" >&2 || true
  exit 1
fi

if ! grep -q "Goal finished with status: SUCCEEDED" "${GOAL_LOG}"; then
  echo "FAIL: the action did not finish successfully." >&2
  tail -n 120 "${GOAL_LOG}" >&2 || true
  exit 1
fi

echo "=== Verifying cylinder position ==="
python3 "${SCRIPT_DIR}/check_cylinder_pose.py" \
  "${TARGET_X}" "${TARGET_Y}" --z "${TARGET_Z}" --tolerance "${TOLERANCE}"

echo "=== Action integration test passed ==="
