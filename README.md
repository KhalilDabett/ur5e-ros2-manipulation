# UR5e ROS 2 Manipulation

Pick-and-place simulation for a UR5e robot using **ROS 2 Humble**, **MoveIt 2**, and **Gazebo Fortress**.

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-blue)](https://docs.ros.org/en/humble/)
[![MoveIt 2](https://img.shields.io/badge/MoveIt-2-orange)](https://moveit.picknik.ai/)
[![Gazebo Fortress](https://img.shields.io/badge/Gazebo-Fortress-green)](https://gazebosim.org/)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C)](https://isocpp.org/)
[![License](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)

> Add a demo GIF at `docs/media/demo.gif` for the repository preview.

## Overview

This repository contains a ROS 2 manipulation workspace for a UR5e arm with a custom two-finger gripper. The system plans and executes pick-and-place tasks in Gazebo Fortress using MoveIt 2.

The manipulation logic is exposed through a ROS 2 action (`/pick_place`) that accepts pick and place poses, reports feedback during execution, and returns a structured result.

## Features

- UR5e + custom gripper Gazebo Fortress simulation
- MoveIt 2 motion planning and execution
- Pilz `PTP` for free-space motion and `LIN` for straight Cartesian motion
- OMPL fallback and Cartesian fallback
- Task-level ROS 2 action interface (`/pick_place`)
- Goal validation, execution feedback, and result reporting
- Modular C++ implementation (`Config`, `SceneManager`, `MotionExecutor`, `PickPlaceTask`, `PickPlaceServer`)
- Unit tests and headless integration tests

## Architecture

```text
Client (CLI / Python / C++)
    |
    |  /pick_place  (robot_move_interfaces/action/PickPlace)
    v
/control_node  (pick_place_server)
    |
    |-- PickPlaceServer   : goal handling, validation, feedback/result
    |-- PickPlaceTask     : pick-and-place sequence
    |-- MotionExecutor    : Pilz PTP/LIN + OMPL/Cartesian fallback
    |-- SceneManager     : planning scene and object attach/detach
    '-- Config            : YAML parameters
    |
    |  /move_action
    v
/move_group (MoveIt 2)
    |
    v
arm_controller / gripper_controller
    |
    v
Gazebo Fortress
```

## Action Interface

**Action:** `/pick_place`  
**Type:** `robot_move_interfaces/action/PickPlace`

### Goal

| Field | Type | Description |
|---|---|---|
| `object_id` | `string` | Planning-scene object ID |
| `pick_pose` | `geometry_msgs/PoseStamped` | Tool grasp pose |
| `place_pose` | `geometry_msgs/PoseStamped` | Tool release pose |
| `approach_offset` | `float64` | Height above grasp/release for approach |
| `pre_grasp_offset` | `float64` | Height above grasp/release for pre-grasp |
| `attach_object` | `bool` | Attach collision object during transport |

### Result

| Field | Type | Description |
|---|---|---|
| `success` | `bool` | Task completed successfully |
| `error_code` | `string` | Machine-readable error code |
| `message` | `string` | Status/error message |

### Feedback

| Field | Type | Description |
|---|---|---|
| `state` | `string` | Current task state |
| `progress` | `float64` | Progress from 0.0 to 1.0 |
| `current_pose` | `geometry_msgs/PoseStamped` | Current end-effector pose |

## Quick Start

### Build

```bash
source /opt/ros/humble/setup.bash
cd ~/ur_robot_ws
colcon build
source install/setup.bash
```

### Terminal 1 — Simulation

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch robot_move gazebo_move.launch.py
```

### Terminal 2 — Action server

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch robot_move run_action_server.launch.py
```

### Terminal 3 — Send goal

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
./scripts/reset_sim.sh

ros2 action send_goal /pick_place robot_move_interfaces/action/PickPlace '{
  object_id: cylinder1,
  pick_pose: {
    header: {frame_id: base_link},
    pose: {
      position: {x: 0.5, y: 0.4, z: 0.13},
      orientation: {x: 0.0, y: 1.0, z: 0.0, w: 0.0}
    }
  },
  place_pose: {
    header: {frame_id: base_link},
    pose: {
      position: {x: -0.5, y: -0.4, z: 0.13},
      orientation: {x: -1.0, y: 0.0, z: 0.0, w: 0.0}
    }
  },
  approach_offset: 0.22,
  pre_grasp_offset: 0.07,
  attach_object: true
}' --feedback
```

## Testing

```bash
colcon test --packages-select robot_move
colcon test-result --verbose

./scripts/integration_test.sh
./scripts/action_test.sh
```

## Repository Structure

```text
.
├── docs/media/                     # Demo media
├── scripts/                        # Simulation and test scripts
├── src/
│   ├── robot_move/                 # Task logic, action server, launch files, config
│   ├── robot_move_interfaces/      # PickPlace.action
│   ├── moveit_robot_setup/         # MoveIt configuration
│   ├── robot_gripper/              # UR5e + gripper URDF/xacro
│   └── ur_description/             # Universal Robots description (submodule)
├── README.md
└── WORKSPACE_SUMMARY.md
```

## Author

**Khalil El Dabett**  
Mechatronics / Robotics Engineer

## License

Apache 2.0. See [`LICENSE`](LICENSE).

The `ur_description` submodule retains its upstream license.
