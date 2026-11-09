# ur_robot_ws — UR5e pick-and-place simulation

ROS 2 Humble · MoveIt 2 · Gazebo Fortress (Ignition) · `ros_gz`

A UR5e on a table with a custom two-finger gripper performs a full
pick-and-place cycle: grasp a cylinder at **A** `(0.5, 0.4)`, lift it, rotate
the base 180°, place it at **B** `(-0.5, -0.4)`, and return home.

The complete design, verified behaviour, and troubleshooting notes live in
[`WORKSPACE_SUMMARY.md`](WORKSPACE_SUMMARY.md). This README is the quick start.

---

## Quick start

```bash
# 1. Build (once)
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash

# 2. Start Gazebo + MoveIt + RViz (terminal 1)
ros2 launch robot_move gazebo_move.launch.py

# 3. Run the pick-and-place (terminal 2, after controllers are active)
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch robot_move run_move.launch.py
```

Wait until all three controllers are active before step 3:

```bash
ros2 control list_controllers
```

Expected: `joint_state_broadcaster`, `arm_controller`, `gripper_controller`
all `active`. A successful run ends with `Completed` in the log and the
cylinder near `(-0.50, -0.41, 0.85)`.

---

## Convenience scripts

| Script | Purpose |
|---|---|
| `scripts/start_sim.sh [--headless] [--no-rviz]` | Stop stale processes, start the stack in the background, wait for controllers |
| `scripts/run_demo.sh [launch args]` | Run the application against a running simulation |
| `scripts/stop_sim.sh` | Stop every stack process |
| `scripts/reset_sim.sh [x y z]` | Reset the cylinder to A without restarting Gazebo |
| `scripts/integration_test.sh` | Headless end-to-end test that asserts the cylinder reaches B |

Example:

```bash
./scripts/start_sim.sh --no-rviz
./scripts/run_demo.sh
./scripts/stop_sim.sh
```

---

## Configuration

All tunable values are ROS 2 parameters in
[`src/robot_move/config/pick_place.yaml`](src/robot_move/config/pick_place.yaml):

- pick/place positions and approach heights,
- cylinder and table geometry,
- upright IK seed, gripper open/close positions,
- planning time, velocity/acceleration scaling, tolerances, Cartesian step.

Run with an alternative file:

```bash
ros2 launch robot_move run_move.launch.py params_file:=/path/to/my_config.yaml
```

The defaults in the C++ source reproduce the original hard-coded program, so
the YAML is optional and fully backwards compatible.

---

## Package layout

```text
src/
├── ur_description/       # vendored Universal Robots descriptions (UR5e)
├── robot_gripper/        # UR5e + gripper URDF/xacro and Gazebo ros2_control
├── moveit_robot_setup/   # MoveIt semantics, kinematics, controllers, RViz
└── robot_move/           # application node, launches, world, parameters
scripts/                  # lifecycle and integration-test helpers
```

## Verification

```bash
# URDF sanity check
check_urdf install/robot_gripper/share/robot_gripper/urdf/robot_gripper_final.urdf

# Headless end-to-end test (no display required)
./scripts/integration_test.sh
```

## Notes

- `src/ur_description` is a git submodule. Clone the repository with
  `git clone --recurse-submodules <repo-url>` (or run
  `git submodule update --init` after cloning).
- The custom packages are licensed under Apache-2.0; the vendored
  `ur_description` submodule keeps its own BSD-3-Clause license.
- `src/robot_gripper/urdf/robot_gripper_final.urdf` is generated. Regenerate it
  after changing the xacro sources (see `WORKSPACE_SUMMARY.md` §4.4).
- The baked controller YAML path inside that file is absolute. If the
  workspace moves, regenerate the URDF and rebuild.
- Do not source two workspaces in the same terminal.
