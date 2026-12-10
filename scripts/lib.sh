#!/usr/bin/env bash
# Shared helpers for the scripts in this directory. Source this file, do not
# execute it directly.

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export WS_DIR

ros_env() {
  # ROS 2 setup scripts reference unset variables, so temporarily disable
  # nounset while sourcing them.
  local had_nounset=0
  if [[ $- == *u* ]]; then
    had_nounset=1
    set +u
  fi

  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  if [[ -f "${WS_DIR}/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${WS_DIR}/install/setup.bash"
  fi

  if [[ ${had_nounset} -eq 1 ]]; then
    set -u
  fi
}

# Stop every process belonging to the simulation stack. Patterns are anchored so
# that pkill does not match the caller's own shell command line.
stop_stack() {
  local patterns=(
    '^/usr/bin/python3 /opt/ros/humble/bin/ros2 launch'
    '^ign gazebo'
    '^/opt/ros/humble/lib/moveit_ros_move_group/move_group'
    '^/opt/ros/humble/lib/rviz2/rviz2'
    '^/opt/ros/humble/lib/robot_state_publisher/robot_state_publisher'
    '^/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge'
    '^/opt/ros/humble/lib/ros_gz_sim/create'
    '^/opt/ros/humble/lib/controller_manager/spawner'
    'install/robot_move/lib/robot_move/robot_move_execute'
    'install/robot_move/lib/robot_move/pick_place_server'
  )

  local pattern
  for pattern in "${patterns[@]}"; do
    pkill -INT -f "${pattern}" 2>/dev/null || true
  done
  sleep 2
  for pattern in "${patterns[@]}"; do
    pkill -KILL -f "${pattern}" 2>/dev/null || true
  done
  sleep 1
}

wait_for_controllers() {
  local timeout="${1:-180}"
  local deadline=$((SECONDS + timeout))
  local output active

  while (( SECONDS < deadline )); do
    output="$(ros2 control list_controllers 2>/dev/null || true)"
    active="$(grep -c 'active' <<<"${output}" || true)"
    if (( active >= 3 )) &&
       grep -q 'arm_controller' <<<"${output}" &&
       grep -q 'gripper_controller' <<<"${output}"; then
      return 0
    fi
    sleep 2
  done
  return 1
}

wait_for_move_group() {
  local timeout="${1:-120}"
  local deadline=$((SECONDS + timeout))

  while (( SECONDS < deadline )); do
    # The node name appears before MoveIt has loaded its plugins and started
    # its action server. Require all three so a client cannot race ahead.
    if ros2 node list 2>/dev/null | grep -q '^/move_group$' &&
       ros2 action list 2>/dev/null | grep -q '^/move_action$' &&
       ros2 service list 2>/dev/null | grep -q '^/get_planning_scene$'; then
      return 0
    fi
    sleep 2
  done
  return 1
}
