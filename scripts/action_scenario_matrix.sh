#!/usr/bin/env bash
# Scenario matrix for /pick_place action (headless).
# Scenarios:
#   1) invalid goal rejected
#   2) valid goal succeeds and cylinder reaches B
#   3) repeated valid goal succeeds after reset
#
# Usage:
#   ./scripts/action_scenario_matrix.sh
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

SERVER_LOG="${WS_DIR}/log/scenario_server.log"
GOAL_LOG="${WS_DIR}/log/scenario_goal.log"

cleanup() {
  echo "Stopping action server and simulation..."
  stop_stack
}
trap cleanup EXIT

valid_goal() {
  cat <<'JSON'
{"object_id":"cylinder1","pick_pose":{"header":{"frame_id":"base_link"},"pose":{"position":{"x":0.5,"y":0.4,"z":0.13},"orientation":{"x":0.0,"y":1.0,"z":0.0,"w":0.0}}},"place_pose":{"header":{"frame_id":"base_link"},"pose":{"position":{"x":-0.5,"y":-0.4,"z":0.13},"orientation":{"x":-1.0,"y":0.0,"z":0.0,"w":0.0}}},"approach_offset":0.22,"pre_grasp_offset":0.07,"attach_object":true}
JSON
}

invalid_goal() {
  cat <<'JSON'
{"object_id":"cylinder1","pick_pose":{"header":{"frame_id":"base_link"},"pose":{"position":{"x":0.5,"y":0.4,"z":0.13},"orientation":{"x":0.0,"y":1.0,"z":0.0,"w":0.0}}},"place_pose":{"header":{"frame_id":"base_link"},"pose":{"position":{"x":-0.5,"y":-0.4,"z":0.13},"orientation":{"x":-1.0,"y":0.0,"z":0.0,"w":0.0}}},"approach_offset":0.05,"pre_grasp_offset":0.07,"attach_object":true}
JSON
}

send_goal() {
  local goal="$1"
  local logfile="$2"
  set +e
  timeout "${RUN_TIMEOUT}" ros2 action send_goal \
    /pick_place robot_move_interfaces/action/PickPlace "$goal" --feedback \
    >"$logfile" 2>&1
  local status=$?
  set -e
  return $status
}

echo "=== Starting headless simulation ==="
"${SCRIPT_DIR}/start_sim.sh" --headless --no-rviz

echo "=== Starting PickPlace action server ==="
nohup ros2 launch robot_move run_action_server.launch.py >"${SERVER_LOG}" 2>&1 &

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

echo "=== Scenario 1: invalid goal is rejected ==="
if send_goal "$(invalid_goal)" "${GOAL_LOG}.invalid"; then
  if grep -q "Goal finished with status: SUCCEEDED" "${GOAL_LOG}.invalid"; then
    echo "FAIL: invalid goal unexpectedly succeeded." >&2
    exit 1
  fi
fi
if grep -q "Goal finished with status: SUCCEEDED" "${GOAL_LOG}.invalid"; then
  echo "FAIL: invalid goal unexpectedly succeeded." >&2
  exit 1
fi
echo "PASS: invalid goal did not succeed."

echo "=== Scenario 2: valid goal succeeds ==="
"${SCRIPT_DIR}/reset_sim.sh"
send_goal "$(valid_goal)" "${GOAL_LOG}.valid1"
grep -q "Goal finished with status: SUCCEEDED" "${GOAL_LOG}.valid1"
python3 "${SCRIPT_DIR}/check_cylinder_pose.py" \
  "${TARGET_X}" "${TARGET_Y}" --z "${TARGET_Z}" --tolerance "${TOLERANCE}"
echo "PASS: valid goal succeeded."

echo "=== Scenario 3: repeated valid goal succeeds ==="
"${SCRIPT_DIR}/reset_sim.sh"
send_goal "$(valid_goal)" "${GOAL_LOG}.valid2"
grep -q "Goal finished with status: SUCCEEDED" "${GOAL_LOG}.valid2"
python3 "${SCRIPT_DIR}/check_cylinder_pose.py" \
  "${TARGET_X}" "${TARGET_Y}" --z "${TARGET_Z}" --tolerance "${TOLERANCE}"
echo "PASS: repeated goal succeeded."

echo "=== Scenario matrix passed ==="
