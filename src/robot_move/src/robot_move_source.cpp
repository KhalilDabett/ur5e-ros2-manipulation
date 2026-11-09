// ROS2 includes
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_state/robot_state.h>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

// C++ includes
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>
#include <vector>

// Declare this to reduce verbosity
using MoveGroup = moveit::planning_interface::MoveGroupInterface;
using PlanningScene = moveit::planning_interface::PlanningSceneInterface;
using Pose = geometry_msgs::msg::Pose;

namespace
{

constexpr double kPi = 3.14159265358979323846;

// A vertical pick/place target. Positions are in the configured base frame.
struct Target
{
  double x = 0.0;
  double y = 0.0;
  double above_z = 0.0;
  double pre_z = 0.0;
  double grasp_z = 0.0;
  double roll = 0.0;
  double pitch = kPi;
  double yaw = 0.0;
};

// All tunable values of the pick-and-place cycle. Defaults reproduce the
// original hard-coded program; every value can be overridden with ROS
// parameters (see config/pick_place.yaml).
struct Config
{
  std::string world_frame = "world";
  std::string base_frame = "base_link";

  std::string object_id = "cylinder1";
  double object_radius = 0.016;
  double object_height = 0.1;
  double object_center_x = 0.5;
  double object_center_y = 0.4;
  double object_center_z = 0.855;

  std::string table_id = "table";
  double table_center_x = 0.0;
  double table_center_y = 0.0;
  double table_center_z = 0.399;
  double table_width = 2.0;
  double table_length = 2.0;
  double table_height = 0.798;

  Target pick;
  Target place;

  std::vector<double> upright_pose = {0.0, -1.047, 1.57, 0.0, 0.0, 0.0};
  std::vector<double> gripper_open = {0.005, 0.005};
  std::vector<double> gripper_close = {0.015, 0.015};

  double planning_time = 15.0;
  double velocity_scaling = 0.2;
  double acceleration_scaling = 0.2;
  double position_tolerance = 0.01;
  double orientation_tolerance = 0.05;
  double gripper_joint_tolerance = 0.002;
  double cartesian_step = 0.005;
  double cartesian_fraction_threshold = 0.95;
};

// Create a pose from (x,y,z) and Euler angles.
Pose createPose(double x, double y, double z,
                double roll, double pitch, double yaw)
{
  Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = z;

  tf2::Quaternion q;
  q.setRPY(roll, pitch, yaw);
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();

  return pose;
}

Pose targetPose(const Target& target, double z)
{
  return createPose(target.x, target.y, z,
                    target.roll, target.pitch, target.yaw);
}

Target loadTarget(const std::shared_ptr<rclcpp::Node>& node,
                  const std::string& prefix,
                  const Target& defaults)
{
  Target target;
  target.x = node->declare_parameter<double>(prefix + ".x", defaults.x);
  target.y = node->declare_parameter<double>(prefix + ".y", defaults.y);
  target.above_z = node->declare_parameter<double>(prefix + ".above_z", defaults.above_z);
  target.pre_z = node->declare_parameter<double>(prefix + ".pre_z", defaults.pre_z);
  target.grasp_z = node->declare_parameter<double>(prefix + ".grasp_z", defaults.grasp_z);
  target.roll = node->declare_parameter<double>(prefix + ".roll", defaults.roll);
  target.pitch = node->declare_parameter<double>(prefix + ".pitch", defaults.pitch);
  target.yaw = node->declare_parameter<double>(prefix + ".yaw", defaults.yaw);
  return target;
}

Config loadConfig(const std::shared_ptr<rclcpp::Node>& node)
{
  Config config;

  config.world_frame = node->declare_parameter<std::string>("world_frame", config.world_frame);
  config.base_frame = node->declare_parameter<std::string>("base_frame", config.base_frame);

  config.object_id = node->declare_parameter<std::string>("object.id", config.object_id);
  config.object_radius = node->declare_parameter<double>("object.radius", config.object_radius);
  config.object_height = node->declare_parameter<double>("object.height", config.object_height);
  config.object_center_x = node->declare_parameter<double>("object.center_x", config.object_center_x);
  config.object_center_y = node->declare_parameter<double>("object.center_y", config.object_center_y);
  config.object_center_z = node->declare_parameter<double>("object.center_z", config.object_center_z);

  config.table_id = node->declare_parameter<std::string>("table.id", config.table_id);
  config.table_center_x = node->declare_parameter<double>("table.center_x", config.table_center_x);
  config.table_center_y = node->declare_parameter<double>("table.center_y", config.table_center_y);
  config.table_center_z = node->declare_parameter<double>("table.center_z", config.table_center_z);
  config.table_width = node->declare_parameter<double>("table.width", config.table_width);
  config.table_length = node->declare_parameter<double>("table.length", config.table_length);
  config.table_height = node->declare_parameter<double>("table.height", config.table_height);

  // Defaults describe the original A (pick) and B (place) targets.
  Target pick_defaults;
  pick_defaults.x = config.object_center_x;
  pick_defaults.y = config.object_center_y;
  pick_defaults.above_z = 0.35;
  pick_defaults.pre_z = 0.20;
  pick_defaults.grasp_z = 0.13;
  pick_defaults.roll = 0.0;
  pick_defaults.pitch = kPi;
  pick_defaults.yaw = 0.0;
  config.pick = loadTarget(node, "pick", pick_defaults);

  Target place_defaults;
  place_defaults.x = -config.object_center_x;
  place_defaults.y = -config.object_center_y;
  place_defaults.above_z = 0.35;
  place_defaults.pre_z = 0.20;
  place_defaults.grasp_z = 0.13;
  place_defaults.roll = 0.0;
  place_defaults.pitch = kPi;
  place_defaults.yaw = kPi;
  config.place = loadTarget(node, "place", place_defaults);

  config.upright_pose = node->declare_parameter<std::vector<double>>(
      "upright_pose", config.upright_pose);
  config.gripper_open = node->declare_parameter<std::vector<double>>(
      "gripper.open", config.gripper_open);
  config.gripper_close = node->declare_parameter<std::vector<double>>(
      "gripper.close", config.gripper_close);

  config.planning_time = node->declare_parameter<double>("planning.time", config.planning_time);
  config.velocity_scaling = node->declare_parameter<double>(
      "planning.velocity_scaling", config.velocity_scaling);
  config.acceleration_scaling = node->declare_parameter<double>(
      "planning.acceleration_scaling", config.acceleration_scaling);
  config.position_tolerance = node->declare_parameter<double>(
      "planning.position_tolerance", config.position_tolerance);
  config.orientation_tolerance = node->declare_parameter<double>(
      "planning.orientation_tolerance", config.orientation_tolerance);
  config.gripper_joint_tolerance = node->declare_parameter<double>(
      "planning.gripper_joint_tolerance", config.gripper_joint_tolerance);
  config.cartesian_step = node->declare_parameter<double>(
      "planning.cartesian_step", config.cartesian_step);
  config.cartesian_fraction_threshold = node->declare_parameter<double>(
      "planning.cartesian_fraction_threshold", config.cartesian_fraction_threshold);

  return config;
}

bool validateConfig(const Config& config,
                    const std::shared_ptr<rclcpp::Node>& node)
{
  const auto log = node->get_logger();
  bool ok = true;

  if (config.upright_pose.size() != 6)
  {
    RCLCPP_ERROR(log, "upright_pose must contain exactly 6 values, got %zu",
                 config.upright_pose.size());
    ok = false;
  }
  if (config.gripper_open.size() != 2 || config.gripper_close.size() != 2)
  {
    RCLCPP_ERROR(log, "gripper.open and gripper.close must each contain 2 values");
    ok = false;
  }
  if (config.velocity_scaling <= 0.0 || config.velocity_scaling > 1.0)
  {
    RCLCPP_ERROR(log, "planning.velocity_scaling must be in (0, 1], got %.3f",
                 config.velocity_scaling);
    ok = false;
  }
  if (config.acceleration_scaling <= 0.0 || config.acceleration_scaling > 1.0)
  {
    RCLCPP_ERROR(log, "planning.acceleration_scaling must be in (0, 1], got %.3f",
                 config.acceleration_scaling);
    ok = false;
  }
  if (config.cartesian_step <= 0.0)
  {
    RCLCPP_ERROR(log, "planning.cartesian_step must be positive, got %.4f",
                 config.cartesian_step);
    ok = false;
  }
  if (config.cartesian_fraction_threshold <= 0.0 ||
      config.cartesian_fraction_threshold > 1.0)
  {
    RCLCPP_ERROR(log,
                 "planning.cartesian_fraction_threshold must be in (0, 1], got %.3f",
                 config.cartesian_fraction_threshold);
    ok = false;
  }
  if (config.object_radius <= 0.0 || config.object_height <= 0.0)
  {
    RCLCPP_ERROR(log, "object.radius and object.height must be positive");
    ok = false;
  }
  if (config.table_width <= 0.0 || config.table_length <= 0.0 ||
      config.table_height <= 0.0)
  {
    RCLCPP_ERROR(log, "table.width, table.length and table.height must be positive");
    ok = false;
  }

  return ok;
}

void logConfig(const Config& config, const std::shared_ptr<rclcpp::Node>& node)
{
  const auto log = node->get_logger();
  RCLCPP_INFO(log, "Pick target : (%.3f, %.3f) z above/pre/grasp = %.3f/%.3f/%.3f",
              config.pick.x, config.pick.y,
              config.pick.above_z, config.pick.pre_z, config.pick.grasp_z);
  RCLCPP_INFO(log, "Place target: (%.3f, %.3f) z above/pre/grasp = %.3f/%.3f/%.3f",
              config.place.x, config.place.y,
              config.place.above_z, config.place.pre_z, config.place.grasp_z);
  RCLCPP_INFO(log, "Planning    : time=%.1fs vel=%.2f acc=%.2f step=%.3fm threshold=%.2f",
              config.planning_time, config.velocity_scaling,
              config.acceleration_scaling, config.cartesian_step,
              config.cartesian_fraction_threshold);
}

// Plan and execute a motion. Both plan() and execute() results are checked.
bool planExecute(MoveGroup& move_group,
                 MoveGroup::Plan& plan,
                 const std::shared_ptr<rclcpp::Node>& node,
                 const std::string& stepName)
{
  const auto plan_result = move_group.plan(plan);
  if (plan_result != moveit::core::MoveItErrorCode::SUCCESS)
  {
    RCLCPP_ERROR(node->get_logger(), "Failed to plan step: %s (error code %d)",
                 stepName.c_str(), plan_result.val);
    return false;
  }

  RCLCPP_INFO(node->get_logger(), "Execut the step: %s", stepName.c_str());

  const auto execute_result = move_group.execute(plan);
  if (execute_result != moveit::core::MoveItErrorCode::SUCCESS)
  {
    RCLCPP_ERROR(node->get_logger(), "Failed to execute step: %s (error code %d)",
                 stepName.c_str(), execute_result.val);
    return false;
  }

  return true;
}

// Compute and execute a straight-line Cartesian path. A single Cartesian path
// keeps the arm in one IK branch, which is required for reliable grasps.
bool executeCartesian(MoveGroup& arm,
                      const std::vector<Pose>& waypoints,
                      const Config& config,
                      const std::string& stepName,
                      const std::shared_ptr<rclcpp::Node>& node)
{
  moveit_msgs::msg::RobotTrajectory trajectory;
  const double fraction = arm.computeCartesianPath(
      waypoints, config.cartesian_step, 0.0, trajectory);

  if (fraction < config.cartesian_fraction_threshold)
  {
    RCLCPP_ERROR(node->get_logger(),
                 "PLANNING FAILED: %s reached only %.1f%% of the path",
                 stepName.c_str(), fraction * 100.0);
    return false;
  }

  RCLCPP_INFO(node->get_logger(), "%s (%.1f%% of the path)",
              stepName.c_str(), fraction * 100.0);

  const auto execute_result = arm.execute(trajectory);
  if (execute_result != moveit::core::MoveItErrorCode::SUCCESS)
  {
    RCLCPP_ERROR(node->get_logger(), "Failed to execute Cartesian path: %s (error code %d)",
                 stepName.c_str(), execute_result.val);
    return false;
  }

  return true;
}

// Attach the cylinder to the robot gripper in the planning scene. From this
// point on the planner treats the cylinder as part of the robot, so it must
// plan around it during the transport to B.
void attachCylinder(PlanningScene& planScene,
                    const Config& config,
                    const std::shared_ptr<rclcpp::Node>& node)
{
  moveit_msgs::msg::AttachedCollisionObject aco;

  // The tool0 link is the link to which the object is attached.
  aco.link_name = "tool0";

  // The reference coordinate frame.
  aco.object.header.frame_id = config.world_frame;

  // Give it a name.
  aco.object.id = config.object_id;

  // Define the primitive geometry: a cylinder.
  shape_msgs::msg::SolidPrimitive prim;
  prim.type = prim.CYLINDER;
  prim.dimensions = {config.object_height, config.object_radius};

  // Pose of the cylinder.
  Pose pose;
  pose.position.x = config.object_center_x;
  pose.position.y = config.object_center_y;
  pose.position.z = config.object_center_z;
  pose.orientation.w = 1.0;

  aco.object.primitives.push_back(prim);
  aco.object.primitive_poses.push_back(pose);
  aco.object.operation = aco.object.ADD;

  // Do not collision-check these links against the attached object.
  aco.touch_links = {"left_finger",
                     "right_finger",
                     "gripper_base_link",
                     "gripper_adapter_link",
                     "tool0"};

  planScene.applyAttachedCollisionObjects({aco});
  RCLCPP_INFO(node->get_logger(),
              "Cylinder '%s' added as the attached collision object!",
              config.object_id.c_str());
  rclcpp::sleep_for(std::chrono::milliseconds(500));
}

// Undo attachCylinder: remove the attached object and the collision object.
void detachCylinder(PlanningScene& planScene,
                    const Config& config,
                    const std::shared_ptr<rclcpp::Node>& node)
{
  moveit_msgs::msg::AttachedCollisionObject aco;
  aco.link_name = "tool0";
  aco.object.id = config.object_id;
  aco.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
  planScene.applyAttachedCollisionObjects({aco});

  // Completely remove the object from the planning scene so the fingers can
  // pull away safely.
  planScene.removeCollisionObjects({config.object_id});
  RCLCPP_INFO(node->get_logger(),
              "Cylinder '%s' removed as the collision object!",
              config.object_id.c_str());
  rclcpp::sleep_for(std::chrono::milliseconds(500));
}

// Remove leftovers from an aborted previous run. If the program stopped after
// attaching the cylinder, the object stays attached to tool0 in move_group and
// breaks the next run's planning.
void clearLeftoverObjects(PlanningScene& planScene,
                          const Config& config,
                          const std::shared_ptr<rclcpp::Node>& node)
{
  moveit_msgs::msg::AttachedCollisionObject leftover;
  leftover.link_name = "tool0";
  leftover.object.id = config.object_id;
  leftover.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
  planScene.applyAttachedCollisionObjects({leftover});
  planScene.removeCollisionObjects({config.object_id});
  RCLCPP_INFO(node->get_logger(), "Cleared any leftover '%s' object",
              config.object_id.c_str());
}

// Add the table to the planning scene so the arm plans around it.
void addTable(PlanningScene& planScene,
              const Config& config,
              const std::shared_ptr<rclcpp::Node>& node)
{
  moveit_msgs::msg::CollisionObject table;
  table.header.frame_id = config.world_frame;
  table.id = config.table_id;

  shape_msgs::msg::SolidPrimitive tableBox;
  tableBox.type = tableBox.BOX;
  tableBox.dimensions = {config.table_width, config.table_length, config.table_height};

  Pose tablePose;
  tablePose.position.x = config.table_center_x;
  tablePose.position.y = config.table_center_y;
  tablePose.position.z = config.table_center_z;
  tablePose.orientation.w = 1.0;

  table.primitives.push_back(tableBox);
  table.primitive_poses.push_back(tablePose);
  table.operation = table.ADD;

  planScene.applyCollisionObjects({table});
  RCLCPP_INFO(node->get_logger(), "Table '%s' added as the collision object!",
              config.table_id.c_str());
  rclcpp::sleep_for(std::chrono::milliseconds(500));
}

// Run the full pick-and-place cycle. Returns true only if every step succeeds.
bool runPickPlace(MoveGroup& arm,
                  MoveGroup& gripper,
                  PlanningScene& planning_scene,
                  const Config& config,
                  const std::shared_ptr<rclcpp::Node>& node)
{
  const Pose pAabove = targetPose(config.pick, config.pick.above_z);
  const Pose pApre = targetPose(config.pick, config.pick.pre_z);
  const Pose pAgrasp = targetPose(config.pick, config.pick.grasp_z);
  const Pose pBabove = targetPose(config.place, config.place.above_z);
  const Pose pBpre = targetPose(config.place, config.place.pre_z);
  const Pose pBgrasp = targetPose(config.place, config.place.grasp_z);

  MoveGroup::Plan plan;
  std::vector<double> currentJoints;
  bool cylinder_attached = false;

  //------------------------------------------------------------------
  // Sequence: (0) initial ->(1) home ->(2) gripper open ->(3) upright
  // -> (4) above A -> (5) pApre -> (6) pAgrasp -> (7) close gripper in A
  // -> (8) lift -> (9) rotate above B -> (10) pBpre -> (11) pBgrasp
  // -> (12) open gripper -> (13) pBpre -> (14) above B -> (15) home
  //------------------------------------------------------------------

  clearLeftoverObjects(planning_scene, config, node);
  addTable(planning_scene, config, node);

  // (0) initial -> (1) home
  arm.setNamedTarget("home");
  if (!planExecute(arm, plan, node, "Home position.")) goto codeEnd;

  // (1) home -> (2) gripper open
  gripper.setJointValueTarget(config.gripper_open);
  if (!planExecute(gripper, plan, node, "Open the gripper.")) goto codeEnd;
  rclcpp::sleep_for(std::chrono::milliseconds(1000));

  // (2) -> (3) upright shoulder pose
  arm.setJointValueTarget(config.upright_pose);
  if (!planExecute(arm, plan, node, "Move to upright shoulder pose")) goto codeEnd;

  // (3) upright -> (4) above A
  // Use a joint-space target computed by IK from the upright state.
  // A pose target lets the planner choose any IK branch (OMPL samples the
  // goal), and it often picks an elbow-down branch whose 180-degree base
  // rotation then collides with the table. Seeding the IK from the upright
  // pose keeps the arm in the elbow-up branch.
  {
    moveit::core::RobotState ik_state(*arm.getCurrentState());
    const moveit::core::JointModelGroup* arm_group =
        ik_state.getRobotModel()->getJointModelGroup("arm");
    ik_state.setJointGroupPositions(arm_group, config.upright_pose);

    // setFromIK expects the target in the model frame ("world" here),
    // while pAabove is expressed in the base frame.
    Eigen::Isometry3d pose_in_base_link = Eigen::Isometry3d::Identity();
    pose_in_base_link.translation() << pAabove.position.x,
                                       pAabove.position.y,
                                       pAabove.position.z;
    pose_in_base_link.linear() =
        Eigen::Quaterniond(pAabove.orientation.w,
                           pAabove.orientation.x,
                           pAabove.orientation.y,
                           pAabove.orientation.z).toRotationMatrix();
    Eigen::Isometry3d pose_in_model =
        ik_state.getGlobalLinkTransform(config.base_frame) * pose_in_base_link;

    geometry_msgs::msg::Pose ik_target;
    ik_target.position.x = pose_in_model.translation().x();
    ik_target.position.y = pose_in_model.translation().y();
    ik_target.position.z = pose_in_model.translation().z();
    Eigen::Quaterniond ik_q(pose_in_model.linear());
    ik_target.orientation.x = ik_q.x();
    ik_target.orientation.y = ik_q.y();
    ik_target.orientation.z = ik_q.z();
    ik_target.orientation.w = ik_q.w();

    if (!ik_state.setFromIK(arm_group, ik_target, 1.0))
    {
      RCLCPP_ERROR(node->get_logger(), "IK failed for the pose above A");
      goto codeEnd;
    }

    std::vector<double> above_a_joints;
    ik_state.copyJointGroupPositions(arm_group, above_a_joints);
    arm.setJointValueTarget(above_a_joints);
  }
  if (!planExecute(arm, plan, node, "Move above A")) goto codeEnd;

  // (4) above A -> (5) pApre -> (6) pAgrasp
  // One linear Cartesian path downward prevents finger collision and keeps
  // the arm in the same IK branch.
  rclcpp::sleep_for(std::chrono::milliseconds(300));
  if (!executeCartesian(arm, {pApre, pAgrasp}, config,
                        "Straight line to grasp in A position", node))
    goto codeEnd;

  // (6) pAgrasp -> (7) close gripper in A
  gripper.setJointValueTarget(config.gripper_close);
  if (!planExecute(gripper, plan, node, "Close gripper to pick A")) goto codeEnd;
  rclcpp::sleep_for(std::chrono::milliseconds(1000));

  // Attach the cylinder to the robot for collision-aware transport.
  attachCylinder(planning_scene, config, node);
  cylinder_attached = true;
  rclcpp::sleep_for(std::chrono::milliseconds(500));

  // (7) -> (8) lift straight up
  rclcpp::sleep_for(std::chrono::milliseconds(300));
  if (!executeCartesian(arm, {pApre, pAabove}, config,
                        "Straight line back up to pAabove", node))
    goto codeEnd;

  // (8) pAabove -> (9) rotate to above B
  // Rotate the base by 180 degrees, choosing the equivalent pan angle that
  // stays inside the joint limits. Adding +pi unconditionally can exceed
  // +2*pi; MoveIt then clamps it and the arm ends up above A instead of B.
  arm.getCurrentState()->copyJointGroupPositions(
      arm.getCurrentState()->getRobotModel()->getJointModelGroup("arm"),
      currentJoints);
  currentJoints[0] += (currentJoints[0] > 0.0) ? -kPi : kPi;
  arm.setJointValueTarget(currentJoints);
  if (!planExecute(arm, plan, node, "Rotate to above B")) goto codeEnd;

  // (9) rotate to above B -> (10) pBpre -> (11) pBgrasp
  rclcpp::sleep_for(std::chrono::milliseconds(300));
  if (!executeCartesian(arm, {pBpre, pBgrasp}, config,
                        "Straight line to grasp in B position", node))
    goto codeEnd;

  // (11) pBgrasp -> (12) open gripper
  gripper.setJointValueTarget(config.gripper_open);
  if (!planExecute(gripper, plan, node, "Open gripper at B")) goto codeEnd;
  rclcpp::sleep_for(std::chrono::milliseconds(1000));

  // Detach the cylinder from the gripper.
  detachCylinder(planning_scene, config, node);
  cylinder_attached = false;
  rclcpp::sleep_for(std::chrono::milliseconds(500));

  // (12) open gripper -> (13) pBpre -> (14) above B
  if (!executeCartesian(arm, {pBpre, pBabove}, config,
                        "Go to Bpre and above B", node))
    goto codeEnd;

  // (14) above B -> (15) home
  arm.setNamedTarget("home");
  if (!planExecute(arm, plan, node, "Back to home")) goto codeEnd;

  RCLCPP_INFO(node->get_logger(), "Completed");
  return true;

codeEnd:
  // Never leave an attached object behind when a step fails.
  if (cylinder_attached)
  {
    RCLCPP_WARN(node->get_logger(),
                "Detaching '%s' during shutdown after a failed step",
                config.object_id.c_str());
    detachCylinder(planning_scene, config, node);
  }
  return false;
}

// Background thread executor function.
void runExecutor(rclcpp::executors::SingleThreadedExecutor* executor)
{
  executor->spin();
}

}  // namespace

int main(int argc, char * argv[])
{
  // Initialize ROS2 node and background executor thread.
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("control_node");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner(runExecutor, &executor);

  bool success = false;
  {
    // Initialize MoveGroup interfaces for the arm and gripper,
    // and the planning scene interface.
    MoveGroup arm(node, "arm");
    MoveGroup gripper(node, "gripper");
    PlanningScene planning_scene;

    const Config config = loadConfig(node);
    logConfig(config, node);

    if (!validateConfig(config, node))
    {
      RCLCPP_ERROR(node->get_logger(), "Invalid configuration, aborting");
    }
    else
    {
      // Define the planning parameters.
      arm.setPoseReferenceFrame(config.base_frame);
      arm.setPlanningTime(config.planning_time);
      arm.setMaxVelocityScalingFactor(config.velocity_scaling);
      arm.setMaxAccelerationScalingFactor(config.acceleration_scaling);
      arm.setGoalPositionTolerance(config.position_tolerance);
      arm.setGoalOrientationTolerance(config.orientation_tolerance);
      gripper.setGoalJointTolerance(config.gripper_joint_tolerance);

      success = runPickPlace(arm, gripper, planning_scene, config, node);
    }
  }

  rclcpp::shutdown();
  spinner.join();
  return success ? EXIT_SUCCESS : EXIT_FAILURE;
}
