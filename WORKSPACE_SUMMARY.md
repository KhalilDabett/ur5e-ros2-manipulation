# ur_robot_ws — Workspace Summary and Development Guide

**Robot:** UR5e + custom two-finger gripper  
**Stack:** ROS 2 Humble · MoveIt 2 · Gazebo Fortress (Ignition) · ros_gz  
**Workspace:** `/home/khalil/ur_robot_ws`  
**Status:** Working — full pick-and-place verified in this workspace on 2026-11-09  
**Updated:** 2026-11-09 — parameterized node, lifecycle scripts, headless integration test (see §16); 2026-12-02 — modular task layer and PickPlace action server (see §17)  
**Purpose:** hand-off / continuation guide for another chat or developer

---

## 1. Executive summary

This workspace simulates a UR5e mounted on a table with a custom two-finger
gripper. MoveIt 2 plans the motion, Gazebo Fortress executes it, and the
`robot_move` C++ node performs a complete pick-and-place cycle:

1. Move to the `home` configuration.
2. Open the gripper.
3. Move to an upright shoulder pose.
4. Move above the cylinder at **A** `(0.5, 0.4)`.
5. Descend in a straight Cartesian line and grasp the cylinder.
6. Lift, rotate the base 180°, and descend at **B** `(-0.5, -0.4)`.
7. Release the cylinder, retract, and return home.

A full run completed successfully in `ur_robot_ws` on 2026-11-09. The cylinder
ended at approximately:

```text
(-0.5013, -0.4061, 0.8500)   # B side
```

The most important reliability fix in this workspace is **deterministic IK
branch selection for the “above A” pose**. Earlier versions used a pose target,
which allowed OMPL to choose a random IK branch. An elbow-down branch made the
180° base rotation collide with the table, causing intermittent failures and
apparent “table hits”. The current code computes IK from the upright seed and
uses the resulting joint values as the target.

This workspace was copied from the fixed `~/robot_ws` source and rebuilt fresh.
`~/robot_ws` remains an independent known-good reference.

---

## 2. Environment

| Component | Version / note |
|---|---|
| OS | Ubuntu 22.04 (Jammy) |
| ROS 2 | Humble |
| Gazebo | Fortress **6.18.0** (`ign gazebo`) |
| MoveIt | **2.5.10** |
| `ros_gz_sim` / `ros_gz_bridge` | **0.244.26** |
| `gz_ros2_control` | **0.7.21** |
| `ur_description` | **2.14.0**, commit `d5ccf73` |
| Workspace path | `/home/khalil/ur_robot_ws` |
| Workspace size | ~182 MB |
| Display | `DISPLAY=:0`, Wayland session (`XDG_SESSION_TYPE=wayland`) |
| Workspace root git | **git repository** (`main`, local commits, not pushed) |
| `src/ur_description` git | nested git checkout (commit `d5ccf73`) |

Useful environment facts:

- The Gazebo binary is still named `ign gazebo` (Fortress / Ignition naming).
- The ROS-Gazebo bridge and `gz_ros2_control` are the Humble-compatible versions.
- The workspace root is a git repository with local commits; nothing has been
  pushed. See §17.7 for the remaining commit work.

---

## 3. Workspace layout

```text
/home/khalil/ur_robot_ws/
├── build/                         # colcon build output (do not edit/commit)
├── install/                       # colcon install output (do not edit/commit)
├── log/                           # colcon/runtime logs (do not edit/commit)
├── scripts/                       # start/stop/reset/demo/integration-test helpers
├── src/
│   ├── ur_description/            # vendored Universal Robots description (2.14.0, submodule)
│   ├── robot_gripper/             # UR5e + custom gripper URDF/xacro + Gazebo control
│   ├── moveit_robot_setup/        # MoveIt Setup Assistant configuration
│   └── robot_move/                # pick-and-place C++ node, launch files, world, params
├── README.md                      # quick start
└── WORKSPACE_SUMMARY.md           # this document
```

### Package responsibilities

| Package | Path | Role | Key dependencies |
|---|---|---|---|
| `ur_description` | `src/ur_description` | Universal Robots URDF/xacro library; only the **UR5e** configuration is used | `xacro`, `robot_state_publisher`, `rviz2` |
| `robot_gripper` | `src/robot_gripper` | Assembles UR5e + custom gripper; defines Gazebo `ros2_control` systems; contains the generated `robot_gripper_final.urdf` | `ur_description`, `xacro` |
| `moveit_robot_setup` | `src/moveit_robot_setup` | MoveIt semantics, kinematics, joint limits, controller mapping, RViz config, generated launches | `moveit_ros_move_group`, `moveit_configs_utils`, `robot_gripper`, `rviz2` |
| `robot_move_interfaces` | `src/robot_move_interfaces` | `PickPlace` action contract shared by clients and the server | `rosidl_default_generators`, `geometry_msgs` |
| `robot_move` | `src/robot_move` | C++ task layer, action server, one-shot demo, primary launch files, Gazebo world | `rclcpp`, `rclcpp_action`, `robot_move_interfaces`, `moveit_ros_planning_interface`, `moveit_msgs`, `geometry_msgs`, `shape_msgs`, `tf2`, `tf2_ros`, `robot_gripper`, `moveit_robot_setup` |

### Key files

| File | Purpose |
|---|---|
| `src/robot_move/src/robot_move_source.cpp` | Main pick-and-place application |
| `src/robot_move/launch/gazebo_move.launch.py` | Starts Gazebo + MoveIt + RViz + controllers (primary entry point) |
| `src/robot_move/launch/run_move.launch.py` | Starts only the application node |
| `src/robot_move/worlds/empty.sdf` | Gazebo world: table, cylinder, light, ground |
| `src/robot_gripper/urdf/robot_gripper.urdf.xacro` | Robot assembly source |
| `src/robot_gripper/urdf/gripper_macro.xacro` | Custom gripper geometry and joints |
| `src/robot_gripper/urdf/gazebo_env.xacro` | Gazebo `ros2_control` interfaces and plugin |
| `src/robot_gripper/urdf/robot_gripper_final.urdf` | Generated URDF used by MoveIt/Gazebo |
| `src/moveit_robot_setup/config/robot_gripper.srdf` | Planning groups, named states, collision disables |
| `src/moveit_robot_setup/config/ros2_controllers.yaml` | Controller manager / JTC configuration |
| `src/moveit_robot_setup/config/moveit_controllers.yaml` | MoveIt → controller action mapping |
| `src/moveit_robot_setup/config/kinematics.yaml` | KDL IK plugin configuration |
| `src/moveit_robot_setup/config/joint_limits.yaml` | Joint velocity/acceleration limits and scaling |
| `src/moveit_robot_setup/config/moveit.rviz` | RViz layout |

---

## 4. Robot model

### 4.1 Frame tree

The URDF root is `world`. The robot is fixed to the table at `base_link`:

```text
world
└── base_link                    fixed at (0, 0, 0.8), identity rotation
    └── base_link_inertia        fixed, RPY (0, 0, π)
        └── shoulder_link
            └── upper_arm_link
                └── forearm_link
                    └── wrist_1_link
                        └── wrist_2_link
                            └── wrist_3_link
                                └── tool0
                                    └── gripper_adapter_link (fixed)
                                        └── gripper_base_link (fixed)
                                            ├── left_finger  (prismatic)
                                            └── right_finger (prismatic)
```

Important frames:

- `base_link` — robot base on top of the table; world `z = 0.8`.
- `tool0` — MoveIt arm-group tip; gripper is attached here.
- `gripper_base_link` — gripper body.
- `left_finger`, `right_finger` — prismatic fingers.

### 4.2 Arm joints and limits

| Joint | Type | Lower | Upper | Effort | Velocity |
|---|---|---:|---:|---:|---:|
| `shoulder_pan_joint` | revolute | −2π | +2π | 150 N·m | π rad/s |
| `shoulder_lift_joint` | revolute | −2π | +2π | 150 N·m | π rad/s |
| `elbow_joint` | revolute | −π | +π | 150 N·m | π rad/s |
| `wrist_1_joint` | revolute | −2π | +2π | 28 N·m | π rad/s |
| `wrist_2_joint` | revolute | −2π | +2π | 28 N·m | π rad/s |
| `wrist_3_joint` | revolute | −2π | +2π | 28 N·m | π rad/s |

The UR5e geometry comes from `ur_description/config/ur5e/*` and
`ur_description/urdf/ur_macro.xacro`.

### 4.3 Gripper

| Item | Value |
|---|---|
| Gripper body | cylinder radius 0.03 m, length 0.02 m |
| Finger geometry | box 0.01 × 0.01 × 0.04 m |
| Finger joints | prismatic, axis ±Y in the tool frame |
| Finger lower/upper limit | −0.0001 … 0.02555 m |
| Finger effort / velocity | 50 N / 0.1 m/s |
| Program `gripper_open` | `{0.005, 0.005}` |
| Program `gripper_close` | `{0.015, 0.015}` |
| Cylinder diameter | 0.032 m |

The program closes to `0.015` per finger, giving a **0.030 m** gap against a
**0.032 m** cylinder. The fingers therefore squeeze the cylinder slightly; the
grasp is physics/contact-based, not a fixed joint. The `attachCylinder()` call
only adds a planning-scene collision object for collision-aware motion.

> **Note:** the SRDF named states `gripper_open` (0.0) and `gripper_closed`
> (0.0213/0.0217) are not used by the application. The application uses
> `{0.005}` and `{0.015}`. Align these values if you start using named states.

### 4.4 Generated URDF

`src/robot_gripper/urdf/robot_gripper_final.urdf` is a **generated artifact**,
not the canonical source. It is included by
`moveit_robot_setup/config/robot_gripper.urdf.xacro` and installed into both
packages.

The generated file contains:

- the full UR5e + gripper tree,
- the Gazebo `ros2_control` blocks,
- the `gz_ros2_control-system` plugin,
- an **absolute path** to `ros2_controllers.yaml` (currently
  `/home/khalil/ur_robot_ws/install/moveit_robot_setup/share/moveit_robot_setup/config/ros2_controllers.yaml`).

Regeneration command (verified in this workspace):

```bash
source /opt/ros/humble/setup.bash
source /home/khalil/ur_robot_ws/install/setup.bash
xacro /home/khalil/ur_robot_ws/src/robot_gripper/urdf/robot_gripper.urdf.xacro \
  > /home/khalil/ur_robot_ws/src/robot_gripper/urdf/robot_gripper_final.urdf
```

After regenerating, check the baked controller path and rebuild:

```bash
grep -n "ros2_controllers.yaml" \
  /home/khalil/ur_robot_ws/src/robot_gripper/urdf/robot_gripper_final.urdf
colcon build --packages-select robot_gripper
```

> **Critical:** if the workspace is copied to another path, the baked controller
> path must be updated/regenerated. Otherwise Gazebo loads the controller YAML
> from the old workspace.

---

## 5. Gazebo world

File: `src/robot_move/worlds/empty.sdf`

| Model | Pose / geometry | Notes |
|---|---|---|
| `ground_plane` | 100 × 100 plane at z = 0 | static |
| `table` | 2.0 × 2.0 × 0.8 box, pose `(0, 0, 0.4)` | top at **z = 0.8** |
| `cylinder_object` | cylinder radius 0.016, length 0.1, mass 0.1, pose `(0.5, 0.4, 0.855)` | settles to z ≈ 0.85; top ≈ 0.905 |
| `robot_gripper` | spawned from `/robot_description` | base at world z = 0.8 |

World name: **`robot_world`**.

MoveIt uses a slightly smaller table collision object:

```text
id: table
frame: world
box: 2.0 × 2.0 × 0.798
pose: (0, 0, 0.399)      # top = 0.798, 2 mm below Gazebo table
```

This avoids false collisions at the table surface.

### 5.1 Cylinder names

There are two different names:

| Context | Name |
|---|---|
| Gazebo SDF model | `cylinder_object` |
| MoveIt collision/attached object | `cylinder1` |

### 5.2 Reset the cylinder without restarting Gazebo

```bash
ign service -s /world/robot_world/set_pose \
  --reqtype ignition.msgs.Pose \
  --reptype ignition.msgs.Boolean \
  --timeout 5000 \
  --req 'name: "cylinder_object", position: {x: 0.5, y: 0.4, z: 0.855}, orientation: {x: 0, y: 0, z: 0, w: 1}'
```

Verify:

```bash
ign model --pose -m cylinder_object
```

---

## 6. MoveIt configuration

Package: `src/moveit_robot_setup`  
Generated by MoveIt Setup Assistant; version `0.3.0`.

### 6.1 SRDF (`config/robot_gripper.srdf`)

| Element | Value |
|---|---|
| Planning group `arm` | chain `base_link` → `tool0` |
| Planning group `gripper` | `left_finger_joint`, `right_finger_joint` |
| Named state `home` (arm) | `shoulder_lift = -1.6315`, other joints 0 |
| Named state `gripper_open` | fingers 0 |
| Named state `gripper_closed` | left 0.0213, right 0.0217 |
| End effector `gripper1` | parent `tool0`, group `gripper` |
| Virtual joint `virtual_joint` | fixed `world` → `base_link` |

Collision-disable entries include the usual adjacent-link pairs and several
**forearm ↔ gripper** pairs. These were added because MoveIt reported false
self-collisions between the forearm and the short gripper/fingers in some wrist
configurations. The physical robot cannot reach those link pairs in the
tutorial motions.

### 6.2 Kinematics (`config/kinematics.yaml`)

```yaml
arm:
  kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin
  kinematics_solver_search_resolution: 0.005
  kinematics_solver_timeout: 0.005
```

- KDL IK.
- The 5 ms solver timeout is short; the application passes a 1.0 s outer timeout
  to `RobotState::setFromIK`.
- If IK reliability becomes an issue, increase
  `kinematics_solver_timeout` (e.g. 0.05 s) and test.

### 6.3 Joint limits (`config/joint_limits.yaml`)

- Default velocity/acceleration scaling: `0.1`.
- The application overrides arm scaling to `0.2`.
- Max velocities: arm joints π rad/s; fingers 0.1 m/s.
- Max acceleration: 5.1 rad/s² (fingers: 5.1).

### 6.4 Controller mapping (`config/moveit_controllers.yaml`)

```yaml
moveit_controller_manager: moveit_simple_controller_manager/MoveItSimpleControllerManager

moveit_simple_controller_manager:
  controller_names:
    - arm_controller
    - gripper_controller

  arm_controller:
    type: FollowJointTrajectory
    joints: [shoulder_pan_joint, shoulder_lift_joint, elbow_joint,
             wrist_1_joint, wrist_2_joint, wrist_3_joint]
    action_ns: follow_joint_trajectory
    default: true

  gripper_controller:
    type: FollowJointTrajectory
    joints: [left_finger_joint, right_finger_joint]
    action_ns: follow_joint_trajectory
    default: true
```

### 6.5 `ros2_control` (`config/ros2_controllers.yaml`)

- `controller_manager` update rate: **100 Hz**.
- `arm_controller`: `JointTrajectoryController`, position command,
  position + velocity state.
- `gripper_controller`: `JointTrajectoryController`, position command,
  position + velocity state.
- `joint_state_broadcaster`: publishes joint states.

### 6.6 RViz

`config/moveit.rviz` is the layout used by the primary launch. It is a normal
MoveIt RViz config (RobotModel, PlanningScene, Trajectory, MotionPlanning).
Changing the RViz display does not change the robot; however, the MotionPlanning
**Scene** tab can add collision objects or set the start state in the live
`move_group` planning scene.

### 6.7 Mock-control xacro

`config/robot_gripper.ros2_control.xacro` uses
`mock_components/GenericSystem`. It is an autogenerated MoveIt Setup Assistant
artifact and is **not** used by the Gazebo launch. The Gazebo control path is
defined in `src/robot_gripper/urdf/gazebo_env.xacro` with
`ign_ros2_control/IgnitionSystem`.

### 6.8 Generated launches

`moveit_robot_setup/launch/demo.launch.py`, `move_group.launch.py`,
`rsp.launch.py`, etc. are autogenerated. They are not the verified entry point.
Use `robot_move/launch/gazebo_move.launch.py` for the full Gazebo stack.

---

## 7. Gazebo control architecture

### 7.1 `gazebo_env.xacro`

Defines two `ros2_control` systems:

| System | Joints | Hardware plugin |
|---|---|---|
| `URrobot` | 6 arm joints | `ign_ros2_control/IgnitionSystem` |
| `GripperGazeboSystem` | left/right finger | `ign_ros2_control/IgnitionSystem` |

Both use position command interfaces and position + velocity state interfaces.

The Gazebo plugin:

```xml
<gazebo>
  <plugin filename="gz_ros2_control-system"
          name="gz_ros2_control::GazeboSimROS2ControlPlugin">
    <parameters>$(find moveit_robot_setup)/config/ros2_controllers.yaml</parameters>
  </plugin>
</gazebo>
```

`$(find moveit_robot_setup)` is resolved at URDF generation time and baked as an
absolute path into `robot_gripper_final.urdf`.

### 7.2 Runtime controller flow

```text
Gazebo process
  └── gz_ros2_control plugin
        └── controller_manager
              ├── joint_state_broadcaster  → /joint_states
              ├── arm_controller           → /arm_controller/follow_joint_trajectory
              └── gripper_controller       → /gripper_controller/follow_joint_trajectory

move_group
  └── moveit_simple_controller_manager
        ├── FollowJointTrajectory → arm_controller
        └── FollowJointTrajectory → gripper_controller

robot_move_execute
  └── MoveGroupInterface (arm, gripper)
```

`robot_state_publisher` publishes TF and `/robot_description`.
`ros_gz_sim create` subscribes to `/robot_description` and spawns the robot.
`/clock` is bridged from Gazebo to ROS; all ROS nodes use `use_sim_time=true`.

### 7.3 Controller verification

```bash
source /opt/ros/humble/setup.bash
source /home/khalil/ur_robot_ws/install/setup.bash
ros2 control list_controllers
```

Expected:

```text
arm_controller         joint_trajectory_controller/JointTrajectoryController  active
gripper_controller     joint_trajectory_controller/JointTrajectoryController  active
joint_state_broadcaster joint_state_broadcaster/JointStateBroadcaster         active
```

---

## 8. Launch files and runtime graph

### 8.1 `gazebo_move.launch.py` — primary entry point

Starts:

1. `GZ_SIM_RESOURCE_PATH` including installed `ur_description` and
   `robot_gripper` share directories.
2. Gazebo Fortress with `-r` and `worlds/empty.sdf`.
3. `/clock` bridge (`ros_gz_bridge/parameter_bridge`).
4. `robot_state_publisher` with the MoveIt robot description and `use_sim_time`.
5. `ros_gz_sim create` spawning `robot_gripper` from `/robot_description`.
6. Three controller spawners (`joint_state_broadcaster`, `arm_controller`,
   `gripper_controller`) with a 60 s controller-manager timeout.
7. `move_group` with the MoveIt config and `use_sim_time`.
8. `rviz2` with `moveit.rviz` and `use_sim_time`.

Important properties:

- The spawners wait for `/controller_manager`; if Gazebo fails to start, they
  exit with code 1 after the timeout.
- `ros_gz_sim create` requests the world name; if the server is stale, it can
  hang or retry.
- The launch must be started **once per Gazebo session**. Do not start a second
  `gazebo_move.launch.py` while the first is still alive.

### 8.2 `run_move.launch.py` — application only

Starts only `robot_move_execute` with:

- robot description,
- semantic description (SRDF),
- kinematics,
- `use_sim_time=true`.

It assumes `move_group` and the controllers are already running.

### 8.3 Startup sequence

```text
Terminal 1:
  ros2 launch robot_move gazebo_move.launch.py

Wait until:
  ros2 control list_controllers   # all three active

Terminal 2:
  ros2 launch robot_move run_move.launch.py
```

The robot starts at the Gazebo initial joint positions (zeros), then the
application moves it to `home`. It does not start at `home` automatically.

---

## 9. Pick-and-place application

### 9.1 Node and helpers

- Executable: `robot_move_execute`
- Node name: `control_node`
- Uses `MoveGroupInterface` for `arm` and `gripper`.
- Uses `PlanningSceneInterface` for the table and cylinder.
- A `SingleThreadedExecutor` spins in a background thread.
- `planExecute()` plans and executes a named motion; it returns true if
  `plan()` succeeded.

### 9.2 Planning parameters

| Parameter | Value |
|---|---|
| Pose reference frame | `base_link` |
| Planning time | 15 s |
| Max velocity scaling | 0.2 |
| Max acceleration scaling | 0.2 |
| Goal position tolerance | 0.01 m |
| Goal orientation tolerance | 0.05 rad |
| Gripper joint tolerance | 0.002 |
| Cartesian step size | 0.005 m |
| Cartesian success threshold | fraction ≥ 0.95 |

The planner selected by MoveIt is OMPL RRTConnect (as seen in the logs).

### 9.3 Scene constants

| Constant | Value | Meaning |
|---|---:|---|
| `xCyl`, `yCyl`, `zCyl` | 0.5, 0.4, 0.855 | cylinder at A |
| `rCyl`, `hCyl` | 0.016, 0.1 | cylinder radius/height |
| `xTab`, `yTab`, `zTab` | 0.0, 0.0, 0.399 | MoveIt table center |
| `wTab`, `lTab`, `hTab` | 2.0, 2.0, 0.798 | MoveIt table dimensions |
| `upright_pose` | `{0, -1.047, 1.57, 0, 0, 0}` | intermediate elbow-up pose |
| `gripper_open` | `{0.005, 0.005}` | open fingers |
| `gripper_close` | `{0.015, 0.015}` | grasp fingers |

### 9.4 Poses

All positions are in `base_link`; world `z = base_link_z + 0.8`.

| Pose | Position (base_link) | RPY | Notes |
|---|---|---|---|
| `pAabove` | `(0.5, 0.4, 0.35)` | `(0, π, 0)` | above A, tool pointing down |
| `pApre` | `(0.5, 0.4, 0.20)` | `(0, π, 0)` | pre-grasp |
| `pAgrasp` | `(0.5, 0.4, 0.13)` | `(0, π, 0)` | grasp at A |
| `pBabove` | `(-0.5, -0.4, 0.35)` | `(0, π, π)` | above B |
| `pBpre` | `(-0.5, -0.4, 0.20)` | `(0, π, π)` | pre-place |
| `pBgrasp` | `(-0.5, -0.4, 0.13)` | `(0, π, π)` | place at B |

### 9.5 Sequence

| # | Step | Implementation | Notes |
|---:|---|---|---|
| 0 | Home | `arm.setNamedTarget("home")` | SRDF home |
| 1 | Open gripper | joint target `{0.005, 0.005}` | before moving |
| 2 | Upright | joint target `{0, -1.047, 1.57, 0, 0, 0}` | elbow-up |
| 3 | Above A | IK from upright seed → joint target | **critical branch fix** |
| 4 | Approach A | Cartesian `pApre → pAgrasp` | 5 mm steps |
| 5 | Close gripper | joint target `{0.015, 0.015}` | grasp |
| 6 | Attach cylinder | `attachCylinder()` | planning scene only |
| 7 | Lift | Cartesian `pAgrasp → pApre → pAabove` | same IK branch |
| 8 | Rotate to B | joint target `currentJoints[0] ± π` | choose valid direction |
| 9 | Approach B | Cartesian `pBpre → pBgrasp` | 5 mm steps |
| 10 | Open gripper | joint target `{0.005, 0.005}` | release |
| 11 | Detach cylinder | `detachCylinder()` | remove object |
| 12 | Retract B | Cartesian `pBgrasp → pBpre → pBabove` | clear the object |
| 13 | Home | `arm.setNamedTarget("home")` | finish |
| 14 | Log | `Completed` | success |

### 9.6 Critical fix: deterministic IK branch

**Problem:** `arm.setJointValueTarget(pAabove)` is a **pose** target. OMPL
samples goal states and can choose any IK solution. In a failed run it chose:

```text
shoulder_lift ≈ -5.078
elbow         ≈ -0.905
```

This elbow-down branch placed `upper_arm_link` inside the table after the 180°
base rotation. The `move_group` log showed:

```text
Found a contact between 'table' (type 'Object') and 'upper_arm_link' (type 'Robot link')
Invalid goal state
Unable to sample any valid states for goal tree
```

**Fix:** compute IK from a known seed and use the resulting joint values:

```cpp
moveit::core::RobotState ik_state(*arm.getCurrentState());
const auto* arm_group = ik_state.getRobotModel()->getJointModelGroup("arm");
ik_state.setJointGroupPositions(arm_group, upright_pose);

// pAabove is in base_link; setFromIK expects the model frame.
Eigen::Isometry3d pose_in_model =
    ik_state.getGlobalLinkTransform("base_link") * pose_in_base_link;

ik_state.setFromIK(arm_group, ik_target, 1.0);
std::vector<double> above_a_joints;
ik_state.copyJointGroupPositions(arm_group, above_a_joints);
arm.setJointValueTarget(above_a_joints);
```

The good branch from the upright seed is approximately:

```text
shoulder_pan  +0.465
shoulder_lift -0.664
elbow         +0.601
wrist_1       +1.635
wrist_2       +1.571
wrist_3       +2.036
```

The rotation to B then remains clear of the table.

### 9.7 Base rotation fix

```cpp
currentJoints[0] += (currentJoints[0] > 0.0) ? -M_PI : M_PI;
```

The arm joint limit is ±2π. Unconditionally adding `+π` could exceed `+2π`;
MoveIt then clamps the target and the arm ends above A instead of B, so the B
descent fails. Choosing the sign keeps the target inside the limit.

### 9.8 Attach / detach

`attachCylinder()` adds an `AttachedCollisionObject`:

- id: `cylinder1`
- link: `tool0`
- frame: `world`
- pose: `(0.5, 0.4, 0.855)`
- `touch_links`: `left_finger`, `right_finger`, `gripper_base_link`,
  `gripper_adapter_link`, `tool0`

`detachCylinder()` removes the attached object and the collision object.

This is **planning-only**. The physical Gazebo cylinder is held by finger
contact/friction.

### 9.9 Startup cleanup

Before adding the table, the program removes any leftover attached `cylinder1`
and the `cylinder1` collision object. This prevents an aborted previous run from
poisoning the next run's planning.

It does **not** remove arbitrary collision objects added manually in RViz's
Scene tab. Remove those or restart `move_group`.

### 9.10 Failure behavior

Each step uses:

```cpp
if (!planExecute(...)) goto codeEnd;
```

`codeEnd` calls `rclcpp::shutdown()` and joins the spinner. It does **not**
detach the cylinder on failure. The startup cleanup handles the next run. The
physical world (Gazebo) and the cylinder remain where they were.

### 9.11 Key code locations

| Location | Content |
|---|---|
| `robot_move_source.cpp` lines 28–46 | scene constants |
| lines 48–64 | `createPose()` |
| lines 68–89 | `planExecute()` |
| lines 97–152 | `attachCylinder()` |
| lines 158–174 | `detachCylinder()` |
| lines 184–208 | node, MoveGroup, planning parameters |
| line 213 | `upright_pose` |
| lines 223–234 | pick/place poses |
| lines 237–238 | gripper open/close |
| lines 255–289 | startup cleanup + table collision object |
| lines 318–365 | above-A IK fix |
| line 425 | base rotation |
| lines 291–297 | sequence overview comment |

Line numbers can shift after edits; use the function and step names.

---

## 10. Build instructions

### 10.1 Prerequisites

- ROS 2 Humble installed and sourced.
- Gazebo Fortress, `ros_gz_sim`, `ros_gz_bridge`, `gz_ros2_control`.
- MoveIt 2.
- `colcon`, `xacro`, `urdfdom-tools`.

### 10.2 Full build

```bash
source /opt/ros/humble/setup.bash
cd /home/khalil/ur_robot_ws
colcon build
source install/setup.bash
```

Verified build result:

```text
ur_description       [finished]
robot_gripper        [finished]
moveit_robot_setup   [finished]
robot_move           [finished]
```

### 10.3 Rebuild a single package

```bash
colcon build --packages-select robot_move
```

### 10.4 Validate the URDF

```bash
check_urdf /home/khalil/ur_robot_ws/install/robot_gripper/share/robot_gripper/urdf/robot_gripper_final.urdf
```

### 10.5 Regenerate the URDF

See §4.4. After regenerating, rebuild `robot_gripper` and
`moveit_robot_setup`.

### 10.6 Verify package resolution

```bash
source /opt/ros/humble/setup.bash
source /home/khalil/ur_robot_ws/install/setup.bash
for p in ur_description robot_gripper moveit_robot_setup robot_move; do
  ros2 pkg prefix "$p"
done
```

All four must point to `/home/khalil/ur_robot_ws/install/...`.

---

## 11. Run and stop

### 11.1 Start the full stack

```bash
source /opt/ros/humble/setup.bash
source /home/khalil/ur_robot_ws/install/setup.bash
ros2 launch robot_move gazebo_move.launch.py
```

### 11.2 Wait for controllers

In a second terminal:

```bash
source /opt/ros/humble/setup.bash
source /home/khalil/ur_robot_ws/install/setup.bash
ros2 control list_controllers
```

Wait until all three are `active`.

### 11.3 Run the pick-and-place

```bash
source /opt/ros/humble/setup.bash
source /home/khalil/ur_robot_ws/install/setup.bash
ros2 launch robot_move run_move.launch.py
```

Expected log sequence:

```text
Execut the step: Home position.
Execut the step: Open the gripper.
Execut the step: Move to upright shoulder pose
Execut the step: Move above A
Straight line to grasp in A position
Execut the step: Close gripper to pick A
Cylinder added as the collision object!
Straight line back up to pAabove
Execut the step: Rotate to above B
Straight line to grasp in B position
Execut the step: Open gripper at B
Cylinder removed as the collision object!
Execut the step: Back to home
Completed
```

### 11.4 Verify the result

```bash
ign model --pose -m cylinder_object
```

Expected after a successful run: approximately `(-0.50, -0.41, 0.85)`.

### 11.5 Stop the stack cleanly

```bash
pkill -f '^/usr/bin/python3 /opt/ros/humble/bin/ros2 launch'
sleep 1
pkill -f '^ign gazebo'
pkill -f '^/opt/ros/humble/lib/moveit_ros_move_group/move_group'
pkill -f '^/opt/ros/humble/lib/rviz2/rviz2'
pkill -f '^/opt/ros/humble/lib/robot_state_publisher/robot_state_publisher'
pkill -f '^/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge'
pkill -f '^/opt/ros/humble/lib/controller_manager/spawner'
sleep 3
pgrep -a -f '^ign gazebo'   # must print nothing
ign model --list            # must time out / fail
```

> Use anchored patterns (`^ign gazebo`) so `pkill` does not match your own
> shell command line.

### 11.6 Restart checklist

1. Kill the old stack (above).
2. Confirm no `ign gazebo`, `move_group`, `rviz2`, `robot_state_publisher`,
   `parameter_bridge`, or `ros2 launch` remains.
3. Launch `gazebo_move.launch.py` **once**.
4. Wait for all three controllers to be `active`.
5. Run `run_move.launch.py`.
6. The world is fresh, so the cylinder is at A.

### 11.7 Reset only the cylinder

Use the `ign service` command in §5.2, then rerun `run_move.launch.py`.

### 11.8 Workspace isolation

Do not source `robot_ws` and `ur_robot_ws` in the same terminal. Use one
workspace per terminal:

```bash
source /opt/ros/humble/setup.bash
source /home/khalil/ur_robot_ws/install/setup.bash
```

---

## 12. Verified behavior

### 12.1 Full run in `ur_robot_ws` (2026-11-09)

The fresh `ur_robot_ws` build was launched and the full sequence completed:

```text
Execut the step: Home position.
Execut the step: Open the gripper.
Execut the step: Move to upright shoulder pose
Execut the step: Move above A
Straight line to grasp in A position
Execut the step: Close gripper to pick A
Cylinder added as the collision object!
Straight line back up to pAabove
Execut the step: Rotate to above B
Straight line to grasp in B position
Execut the step: Open gripper at B
Cylinder removed as the collision object!
Execut the step: Back to home
Completed
```

Cylinder after the run:

```text
Model: [12]
  - Name: cylinder_object
  - Pose [ XYZ (m) ] [ RPY (rad) ]:
    [-0.501265 -0.406084 0.850000]
    [0.000001 -0.000000 -3.105220]
```

### 12.2 Prior verification in `robot_ws`

Two consecutive full runs completed with the same code, with the cylinder at B
after each run. The IK branch fix is deterministic across runs.

### 12.3 Build/path verification

- All four packages resolve from `/home/khalil/ur_robot_ws/install`.
- Installed `robot_gripper_final.urdf` points to
  `/home/khalil/ur_robot_ws/install/.../ros2_controllers.yaml`.
- `check_urdf` passes.
- `robot_move_source.cpp` in `ur_robot_ws` is identical to the fixed
  `robot_ws` source.
- No functional `/home/khalil/robot_ws` paths remain in `ur_robot_ws`; only
  harmless `OLDPWD` metadata in `build/*.sh.env`.

### 12.4 Current runtime

The verification stack was stopped cleanly after the run. At the time of writing
there should be no `ign gazebo`, `move_group`, or RViz processes.

---

## 13. Troubleshooting

| Symptom | Likely cause | Action |
|---|---|---|
| “Move above A” fails; log shows `Invalid goal state` and `table` ↔ `upper_arm_link` collision | OMPL chose an elbow-down IK branch | Current code uses seeded IK; if it recurs, check `upright_pose`, KDL timeout, and the IK target frame |
| Base rotates but ends above A; B descent reports `0.000000%` | Base target exceeded ±2π and was clamped | Ensure the sign-aware ±π rotation is present |
| Robot does not go home on relaunch | Orphan `ign gazebo server` and/or old `move_group` still running; duplicate stack | Kill all stack processes, verify none remain, launch once |
| Controller spawner exits with code 1; `/controller_manager` unavailable | Gazebo server failed to start or stale server holds the world | Kill all `ign gazebo`, wait, relaunch once |
| `ros_gz_sim create` keeps “Requesting list of world names” | Gazebo server not ready / stale transport | Kill all Gazebo processes; relaunch; check server-only mode |
| Gazebo GUI not responding | Stale GUI/server or rendering state | Kill all `ign gazebo`; relaunch. Check `~/.ignition/rendering/ogre2.log` |
| TF “Detected jump back in time” flood | Duplicate stacks / clock reset | Use one stack; restart cleanly |
| Planning fails with `cylinder1` collision | Leftover attached object from an aborted run | Startup cleanup removes it; or remove it in RViz Scene tab |
| Picks at empty A; cylinder already at B | World not reset | Restart Gazebo or reset cylinder via `ign service` |
| `robot_gripper_final.urdf` points to `robot_ws` | xacro baked the wrong workspace path | Regenerate after sourcing `ur_robot_ws`, or update the path, then rebuild |
| MoveIt cannot find `tool0`/gripper | URDF/SRDF mismatch | `check_urdf`; rebuild `robot_gripper` and `moveit_robot_setup` |
| Gazebo loads old controller config | Baked path points to another workspace or stale install | Check the `<parameters>` path; rebuild |
| False forearm/gripper self-collisions | Short gripper geometry | SRDF `disable_collisions` entries are present; adjust if geometry changes |

### 13.1 Useful diagnostics

```bash
# Is Gazebo alive?
pgrep -a -f '^ign gazebo'
ign model --list

# Server-only test (no GUI)
timeout 20 ign gazebo -s -r -v 4 \
  /home/khalil/ur_robot_ws/install/robot_move/share/robot_move/worlds/empty.sdf

# Controllers
ros2 control list_controllers
ros2 control list_hardware_interfaces

# Joint states / clock
ros2 topic echo /joint_states --once
ros2 topic echo /clock --once

# MoveIt planning scene
ros2 service call /get_planning_scene moveit_msgs/srv/GetPlanningScene \
  "{components: {components: 0}}"

# Gazebo logs
ls -lt ~/.ignition/gazebo/log/ | head
tail -50 ~/.ignition/rendering/ogre2.log
```

---

## 14. Development guide and roadmap

### 14.1 Short-term improvements

1. **Add a `reset_sim.sh` / `start_sim.sh` script**
   - Kill orphan processes using anchored patterns.
   - Launch `gazebo_move.launch.py`.
   - Wait for all controllers to be active.
   - Optionally reset the cylinder with `ign service`.
   - This removes the most common operational failure mode.

2. **Parameterize the application**
   - Move `xCyl`, `yCyl`, `zCyl`, `pA*`, `pB*`, `gripper_open`,
     `gripper_close`, velocity/acceleration scaling, and tolerances into a YAML
     file loaded as ROS parameters.
   - This enables multi-object and multi-bin scenarios without recompiling.

3. **Add integration tests**
   - Launch the stack headless (`gz sim -s`), run the node, assert that the
     cylinder ends at B via the Gazebo service or a ROS bridge.
   - Add unit tests for pose construction and IK seeding.

4. **Initialize a git repository**
   - At the workspace root:
     ```bash
     cd /home/khalil/ur_robot_ws
     git init
     cat > .gitignore <<'EOF'
     build/
     install/
     log/
     __pycache__/
     *.pyc
     EOF
     ```
   - Commit `src/` and `WORKSPACE_SUMMARY.md`.
   - Decide whether to keep `src/ur_description/.git` (nested repo) or vendor it
     as a normal directory / git submodule.

5. **Professionalize package metadata**
   - Add license and description to `robot_gripper` and `robot_move`
     `package.xml`.
   - Add `set(CMAKE_CXX_STANDARD 17)` and
     `set(CMAKE_CXX_STANDARD_REQUIRED ON)` to `robot_move/CMakeLists.txt`.
   - Add clang-format / pre-commit.
   - Check the `planExecute()` return value from `execute()`; currently only
     `plan()` success is checked.

6. **Fix minor URDF issues**
   - `gazebo_env.xacro` uses `<interial>` instead of `<inertial>` for `tool0`.
     It is currently harmless but should be corrected.
   - Align the SRDF named gripper states with the program values
     (`0.005` / `0.015`), or remove the unused states.

7. **Add a top-level `README.md`**
   - Point to this file and give the three-command quick start.

### 14.2 Medium-term improvements

1. **Perception-driven pick**
   - Add a camera to `empty.sdf`.
   - Bridge images with `ros_gz_bridge`.
   - Detect the cylinder pose and update the target instead of hardcoded
     `xCyl/yCyl/zCyl`.
   - Use `tf2` to transform the detected pose into `base_link`.

2. **Multiple objects / bins**
   - Generalize `attachCylinder()` and `detachCylinder()` to take an object ID and
     pose.
   - Add a list of pick/place poses.
   - Add obstacle collision objects.

3. **Planner and trajectory improvements**
   - Currently OMPL RRTConnect. For industrial-style deterministic motions,
     configure `pilz_industrial_motion_planner` and use `PTP`/`LIN`.
   - Consider `iterative_time_parameterization` or Ruckig for smoother
     trajectories.
   - Tune `kinematics_solver_timeout` and `kinematics_solver_search_resolution`.

4. **Better error handling**
   - Track whether the cylinder is attached and detach it in `codeEnd` on
     failure.
   - Clear all non-table collision objects at startup if you use RViz Scene
     editing.
   - Add timeouts and execution-result checks to `planExecute()`.

5. **Real hardware migration**
   - Replace `ign_ros2_control/IgnitionSystem` with the UR driver
     (`ur_robot_driver` / `ur_ros2_control`).
   - Replace the gripper `ros2_control` hardware interface with the real gripper
     driver.
   - Keep the MoveIt config; update the URDF `<ros2_control>` blocks and
     controller YAML.
   - Add safety limits, calibration, and emergency-stop handling.

6. **CI / reproducibility**
   - GitHub Actions with ROS 2 Humble Docker.
   - `colcon build`, `colcon test`, `check_urdf`, and a headless integration
     test.
   - Optionally provide a `Dockerfile` / `devcontainer`.

### 14.3 Suggested first tasks for a new chat

If another chat continues this work, a good order is:

1. Read this file and `src/robot_move/src/robot_move_source.cpp`.
2. Add the `reset_sim.sh` script and a top-level `README.md`.
3. Parameterize the poses and gripper values into YAML.
4. Add a headless integration test that verifies the cylinder ends at B.
5. Initialize git and commit the working state.
6. Then add perception or multi-object support.

---

## 15. File reference

| Path | Purpose |
|---|---|
| `src/robot_move/src/robot_move_source.cpp` | Pick-and-place node |
| `src/robot_move/launch/gazebo_move.launch.py` | Full Gazebo + MoveIt + RViz stack |
| `src/robot_move/launch/run_move.launch.py` | Application-only launch |
| `src/robot_move/worlds/empty.sdf` | Table/cylinder world |
| `src/robot_gripper/urdf/robot_gripper.urdf.xacro` | Robot assembly |
| `src/robot_gripper/urdf/gripper_macro.xacro` | Gripper geometry |
| `src/robot_gripper/urdf/gazebo_env.xacro` | Gazebo control plugin |
| `src/robot_gripper/urdf/robot_gripper_final.urdf` | Generated URDF (absolute controller path) |
| `src/moveit_robot_setup/config/robot_gripper.srdf` | Planning groups and states |
| `src/moveit_robot_setup/config/kinematics.yaml` | KDL IK settings |
| `src/moveit_robot_setup/config/joint_limits.yaml` | Joint limits |
| `src/moveit_robot_setup/config/ros2_controllers.yaml` | Controller manager config |
| `src/moveit_robot_setup/config/moveit_controllers.yaml` | MoveIt controller mapping |
| `src/moveit_robot_setup/config/moveit.rviz` | RViz config |
| `src/moveit_robot_setup/config/robot_gripper.ros2_control.xacro` | Mock-control xacro (not used by Gazebo) |
| `src/moveit_robot_setup/.setup_assistant` | Setup Assistant metadata |
| `src/ur_description/` | Vendored UR description (2.14.0, `d5ccf73`) |
| `WORKSPACE_SUMMARY.md` | This document |

---

## Appendix A — Exact joint limits

```text
shoulder_pan_joint   revolute  [-6.28318530718, +6.28318530718]  effort 150  velocity 3.14159265359
shoulder_lift_joint  revolute  [-6.28318530718, +6.28318530718]  effort 150  velocity 3.14159265359
elbow_joint          revolute  [-3.14159265359, +3.14159265359]  effort 150  velocity 3.14159265359
wrist_1_joint        revolute  [-6.28318530718, +6.28318530718]  effort  28  velocity 3.14159265359
wrist_2_joint        revolute  [-6.28318530718, +6.28318530718]  effort  28  velocity 3.14159265359
wrist_3_joint        revolute  [-6.28318530718, +6.28318530718]  effort  28  velocity 3.14159265359
left_finger_joint    prismatic [-0.0001, +0.02555]              effort  50  velocity 0.1
right_finger_joint   prismatic [-0.0001, +0.02555]              effort  50  velocity 0.1
```

## Appendix B — Exact program poses and constants

```cpp
double xCyl = 0.5, yCyl = 0.4, zCyl = 0.855;
double rCyl = 0.016, hCyl = 0.1;
double xTab = 0.0, yTab = 0.0, zTab = 0.399;
double wTab = 2.0, lTab = 2.0, hTab = 0.798;

std::vector<double> upright_pose = {0.0, -1.047, 1.57, 0.0, 0.0, 0.0};
std::vector<double> gripper_open  = {0.005, 0.005};
std::vector<double> gripper_close = {0.015, 0.015};

pAabove = (0.5, 0.4, 0.35),  rpy (0, π, 0)
pApre   = (0.5, 0.4, 0.20),  rpy (0, π, 0)
pAgrasp = (0.5, 0.4, 0.13),  rpy (0, π, 0)
pBabove = (-0.5, -0.4, 0.35), rpy (0, π, π)
pBpre   = (-0.5, -0.4, 0.20), rpy (0, π, π)
pBgrasp = (-0.5, -0.4, 0.13), rpy (0, π, π)

const double stepSize = 0.005;   // 5 mm Cartesian steps
fraction >= 0.95                 // Cartesian success threshold
```

## Appendix C — Failure log excerpt (before the IK fix)

```text
[moveit.ompl_planning.model_based_planning_context]: Planner configuration 'arm'
  will use planner 'geometric::RRTConnect'.

[kinematic_constraints]: Constraint satisfied:: Joint name: 'shoulder_lift_joint',
  actual value: -5.077971, desired value: -5.077936

[moveit_collision_detection_fcl.collision_common]: Found a contact between
  'table' (type 'Object') and 'upper_arm_link' (type 'Robot link')

[ompl]: RRTConnect.cpp:265 - arm/arm: Unable to sample any valid states for goal tree
[moveit.ompl_planning.model_based_planning_context]: Invalid goal state
[moveit.ompl_planning.model_based_planning_context]: Unable to solve the planning problem
```

This is the failure mode the seeded-IK fix eliminates.

## Appendix D — Clean restart quick reference

```bash
# Stop everything
pkill -f '^/usr/bin/python3 /opt/ros/humble/bin/ros2 launch'
sleep 1
pkill -f '^ign gazebo'
pkill -f '^/opt/ros/humble/lib/moveit_ros_move_group/move_group'
pkill -f '^/opt/ros/humble/lib/rviz2/rviz2'
pkill -f '^/opt/ros/humble/lib/robot_state_publisher/robot_state_publisher'
pkill -f '^/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge'
pkill -f '^/opt/ros/humble/lib/controller_manager/spawner'
sleep 3

# Verify clean
pgrep -a -f '^ign gazebo'
ign model --list          # should fail/time out

# Start fresh
source /opt/ros/humble/setup.bash
source /home/khalil/ur_robot_ws/install/setup.bash
ros2 launch robot_move gazebo_move.launch.py
```

In a second terminal:

```bash
source /opt/ros/humble/setup.bash
source /home/khalil/ur_robot_ws/install/setup.bash
ros2 control list_controllers
# wait for all three active
ros2 launch robot_move run_move.launch.py
```

---

## 16. Development update — 2026-11-09

This section records the engineering improvements made after the original
hand-off document. The pick-and-place behaviour is unchanged; the changes make
the demo configurable, testable, and safer to operate.

### 16.1 Parameterized application

`robot_move_source.cpp` now loads every tunable value from ROS parameters:

| Parameter group | Examples | Default source |
|---|---|---|
| `world_frame`, `base_frame` | `world`, `base_link` | same as before |
| `object.*` | `id`, `radius`, `height`, `center_x/y/z` | cylinder in `empty.sdf` |
| `table.*` | `id`, `center_x/y/z`, `width/length/height` | MoveIt table |
| `pick.*` | `x`, `y`, `above_z`, `pre_z`, `grasp_z`, `roll`, `pitch`, `yaw` | A pose |
| `place.*` | same keys | B pose |
| `upright_pose` | 6 joint values | `{0, -1.047, 1.57, 0, 0, 0}` |
| `gripper.open` / `gripper.close` | 2 finger positions | `{0.005}` / `{0.015}` |
| `planning.*` | time, scaling, tolerances, Cartesian step/threshold | original values |

The defaults in the C++ source reproduce the original program exactly. The
canonical configuration is
`src/robot_move/config/pick_place.yaml`, installed to
`share/robot_move/config/` and loaded by `run_move.launch.py`. Override it with:

```bash
ros2 launch robot_move run_move.launch.py params_file:=/path/to/config.yaml
```

The node validates vector sizes, scaling factors, geometry and Cartesian
thresholds at startup and exits non-zero on invalid input.

### 16.2 Safer execution and cleanup

- `planExecute()` now checks the result of `execute()` as well as `plan()`.
- Cartesian paths check both the computed fraction and the execution result.
- The node returns `EXIT_FAILURE` when any step fails (previously always 0).
- If a run fails after attaching the cylinder, the cylinder is detached during
  shutdown, so the next run's planning scene is clean.
- Startup still removes leftover `cylinder1` objects from aborted runs.

### 16.3 Launch improvements

`gazebo_move.launch.py` gained:

| Argument | Default | Effect |
|---|---|---|
| `headless` | `false` | Run Gazebo server only (`gz sim -s`), no GUI |
| `use_rviz` | `true` | Start RViz or not |
| `world` | `worlds/empty.sdf` | Select the Gazebo world |

`run_move.launch.py` gained `params_file` and `use_sim_time` arguments and
explicitly names the node `control_node` so the YAML parameter block matches.

### 16.4 Lifecycle scripts

| Script | Purpose |
|---|---|
| `scripts/start_sim.sh [--headless] [--no-rviz]` | Stop stale processes, start the stack in the background, wait for controllers and `move_group` |
| `scripts/run_demo.sh [launch args]` | Run the application against a running simulation |
| `scripts/stop_sim.sh` | Stop every stack process with anchored `pkill` patterns |
| `scripts/reset_sim.sh [x y z]` | Reset the cylinder via the Gazebo `set_pose` service |
| `scripts/integration_test.sh` | Headless end-to-end test with a pose assertion |

The scripts source `scripts/lib.sh`, which makes ROS setup files safe under
`set -u`, waits for all three controllers, and provides the shared stop logic.

### 16.5 Headless integration test

`scripts/integration_test.sh`:

1. starts Gazebo server + MoveIt + controllers with `headless:=true`
   and `use_rviz:=false`,
2. resets the cylinder to A,
3. runs `run_move.launch.py` with a timeout,
4. requires the `Completed` marker in the log,
5. reads the Gazebo pose and asserts the cylinder is at B within 5 cm.

Verified result in this workspace:

```text
Cylinder pose: x=-0.501558 y=-0.406109 z=0.849999
Expected     : x=-0.500000 y=-0.400000 z=0.850000 (tolerance 0.050 m)
PASS: cylinder reached the expected target.
```

`colcon test --packages-select robot_gripper robot_move` also passes all
linters (cppcheck, flake8, lint_cmake, pep257, uncrustify, xmllint).

### 16.6 Quality fixes

- `gazebo_env.xacro`: `<interial>` → `<inertial>`; URDF regenerated and
  `check_urdf` passes.
- SRDF named gripper states aligned with the program values
  (`gripper_open = 0.005`, `gripper_closed = 0.015`).
- `robot_move` uses C++17 explicitly.
- `robot_move` and `robot_gripper` package metadata now have descriptions,
  versions and `Apache-2.0` licenses.
- `robot_move` declares its runtime launch dependencies (`ros_gz_sim`,
  `ros_gz_bridge`, `moveit_ros_move_group`, `controller_manager`, `rviz2`, …).

### 16.7 Repository

The workspace root is now a git repository. `build/`, `install/` and `log/` are
ignored. `src/ur_description` is tracked as a git submodule pointing at
`https://github.com/UniversalRobots/Universal_Robots_ROS2_Description.git`
(commit `d5ccf73`). Clone with:

```bash
git clone --recurse-submodules <repo-url> ur_robot_ws
```

### 16.8 Remaining roadmap

Items still open from §14:

- perception-driven pick (camera + `ros_gz_bridge` + `tf2`),
- multiple objects / bins and generalized attach/detach,
- Pilz `PTP`/`LIN` deterministic motion and Ruckig time parameterization,
- real-hardware migration (`ur_robot_driver`),
- CI (Humble Docker, `colcon build`, `colcon test`, headless integration test).

---

## 17. Development update — 2026-12-02 (Sessions 1–4)

The application is now split into modules with a task-level action interface.
The verified one-shot behaviour is preserved.

### 17.1 New package and modules

| Path | Role |
|---|---|
| `src/robot_move_interfaces/action/PickPlace.action` | Stable task contract: goal poses, result, feedback |
| `src/robot_move/include/robot_move/config.hpp`, `src/config.cpp` | Parameter loading, validation, pose helpers |
| `src/robot_move/include/robot_move/scene_manager.hpp`, `src/scene_manager.cpp` | Table/object attach/detach and cleanup |
| `src/robot_move/include/robot_move/motion_executor.hpp`, `src/motion_executor.cpp` | Pilz/OMPL planning, fallback, seeded IK, Cartesian execution |
| `src/robot_move/include/robot_move/pick_place_task.hpp`, `src/pick_place_task.cpp` | The single reusable pick-and-place sequence |
| `src/robot_move/src/pick_place_server.cpp` | Long-running `/pick_place` action server |
| `src/robot_move/src/robot_move_source.cpp` | Thin one-shot entry point using the same task |

### 17.2 Action contract

`PickPlace.action`:

- **Goal:** `object_id`, `pick_pose`, `place_pose`, `approach_offset`,
  `pre_grasp_offset`, `attach_object`.
- **Result:** `success`, `error_code`, `message`.
- **Feedback:** `state`, `progress`, `current_pose`.

`pick_pose` and `place_pose` are tool grasp/release poses, not object centres.
Poses may use any TF frame; the server transforms them to `base_link` with
`tf2_ros`. The goal is validated before execution (empty ID, negative offsets,
`pre_grasp_offset > approach_offset`, zero-length quaternions, non-finite
values). A second concurrent goal is rejected.

### 17.3 Server behaviour

`run_action_server.launch.py` starts `pick_place_server` under the node name
`control_node`, so it reuses `config/pick_place.yaml`. The server uses a
`ReentrantCallbackGroup` and a three-thread `MultiThreadedExecutor` so MoveIt
action clients keep spinning while the blocking task runs and cancel requests
are still processed.

- Feedback is published on every state transition.
- Cancellation is cooperative: it is checked between motion steps.
- If a task fails after attaching the object, the object is detached during
  cleanup.
- The one-shot `run_move.launch.py` still works and now calls the same
  `PickPlaceTask`.

### 17.4 Planner selection

`motion_executor.cpp` supports:

| Parameter | Default | Purpose |
|---|---|---|
| `planning.pilz_pipeline` | `pilz_industrial_motion_planner` | Industrial planner pipeline |
| `planning.ompl_pipeline` | `ompl` | Fallback and gripper motions |
| `planning.ptp_planner` | `PTP` | Free-space joint moves |
| `planning.lin_planner` | `LIN` | Straight Cartesian moves |

Fallback order is Pilz → OMPL → manual Cartesian interpolation. Gripper moves
intentionally stay on OMPL because they are simple joint moves.

### 17.5 Verification (2026-12-02)

- `colcon build --packages-select robot_move` passes.
- `colcon test --packages-select robot_move`: **56 tests, 0 errors, 0 failures,
  12 skipped** (includes 5 new `test_task` validation cases).
- One-shot integration test: cylinder reached
  `(-0.499926, -0.407700, 0.850000)`.
- Action integration test: goal sent through `/pick_place` with feedback,
  result `success: true`, status `SUCCEEDED`, cylinder reached
  `(-0.499514, -0.406253, 0.850000)`.

New test script: `scripts/action_test.sh`.

### 17.6 Runtime commands

```bash
# Terminal 1
ros2 launch robot_move gazebo_move.launch.py

# Terminal 2
ros2 launch robot_move run_action_server.launch.py

# Terminal 3
ros2 action list | grep pick_place
ros2 action send_goal /pick_place robot_move_interfaces/action/PickPlace \
  "{object_id: cylinder1, ...}" --feedback
```

See `README.md` for the full goal YAML.

### 17.7 Git state and next steps

The workspace root is a git repository on `main`; earlier commits are local and
not pushed. Session 4 changes are not committed yet. Suggested next commits:

```text
Add PickPlace action interface for task-level control
Refactor configuration and planning-scene logic into modules
Add MotionExecutor with Pilz industrial motion planning and OMPL fallback
Add PickPlace action server and shared task layer
```

Possible next sessions: action cancellation test, multi-object support,
perception-driven goals, and CI.

---

*End of document.*
