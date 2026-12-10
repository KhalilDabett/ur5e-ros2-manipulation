#include "robot_move/motion_executor.hpp"

#include <Eigen/Geometry>

#include <moveit/robot_state/robot_state.h>
#include <moveit_msgs/msg/robot_trajectory.hpp>

namespace robot_move
{

MotionExecutor::MotionExecutor(
  MoveGroup & arm,
  MoveGroup & gripper,
  rclcpp::Logger logger)
: arm_(arm), gripper_(gripper), logger_(logger)
{}

void MotionExecutor::configure(const Config & config)
{
  config_ = config;

  arm_.setPoseReferenceFrame(config_.base_frame);
  arm_.setPlanningTime(config_.planning_time);
  arm_.setMaxVelocityScalingFactor(config_.velocity_scaling);
  arm_.setMaxAccelerationScalingFactor(config_.acceleration_scaling);
  arm_.setGoalPositionTolerance(config_.position_tolerance);
  arm_.setGoalOrientationTolerance(config_.orientation_tolerance);
  gripper_.setGoalJointTolerance(config_.gripper_joint_tolerance);

  RCLCPP_INFO(
    logger_, "MotionExecutor configured (time=%.1fs, vel=%.2f, acc=%.2f)",
    config_.planning_time, config_.velocity_scaling,
    config_.acceleration_scaling);
}

bool MotionExecutor::planAndExecute(
  MoveGroup & group,
  Plan & plan,
  const std::string & stepName,
  const std::string & pipeline,
  const std::string & planner)
{
  group.setPlanningPipelineId(pipeline);
  group.setPlannerId(planner);

  auto result = group.plan(plan);

  // Pilz may reject a request (e.g. LIN with an unreachable Cartesian goal).
  // Never fail the whole cycle in that case: retry once with general OMPL.
  if (result != moveit::core::MoveItErrorCode::SUCCESS &&
    pipeline != config_.ompl_pipeline)
  {
    RCLCPP_WARN(
      logger_, "Planner '%s/%s' failed for '%s' (code %d); retrying with '%s'",
      pipeline.c_str(), planner.c_str(), stepName.c_str(), result.val,
      config_.ompl_pipeline.c_str());

    group.setPlanningPipelineId(config_.ompl_pipeline);
    group.setPlannerId("");
    result = group.plan(plan);
  }

  if (result != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(
      logger_, "Failed to plan step: %s (error code %d)",
      stepName.c_str(), result.val);
    return false;
  }

  RCLCPP_INFO(logger_, "Executing step: %s", stepName.c_str());

  const auto execute_result = group.execute(plan);
  if (execute_result != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(
      logger_, "Failed to execute step: %s (error code %d)",
      stepName.c_str(), execute_result.val);
    return false;
  }

  return true;
}

bool MotionExecutor::planAndExecutePose(
  MoveGroup & group,
  Plan & plan,
  const geometry_msgs::msg::Pose & pose,
  const std::string & stepName,
  const std::string & pipeline,
  const std::string & planner)
{
  group.setPoseTarget(pose);
  return planAndExecute(group, plan, stepName, pipeline, planner);
}

bool MotionExecutor::executeCartesian(
  MoveGroup & group,
  const std::vector<geometry_msgs::msg::Pose> & waypoints,
  const std::string & stepName)
{
  moveit_msgs::msg::RobotTrajectory trajectory;
  const double fraction = group.computeCartesianPath(
    waypoints, config_.cartesian_step, 0.0, trajectory);

  if (fraction < config_.cartesian_fraction_threshold) {
    RCLCPP_ERROR(
      logger_, "PLANNING FAILED: %s reached only %.1f%% of the path",
      stepName.c_str(), fraction * 100.0);
    return false;
  }

  RCLCPP_INFO(
    logger_, "%s (%.1f%% of the path)", stepName.c_str(), fraction * 100.0);

  const auto execute_result = group.execute(trajectory);
  if (execute_result != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(
      logger_, "Failed to execute Cartesian path: %s (error code %d)",
      stepName.c_str(), execute_result.val);
    return false;
  }

  return true;
}

bool MotionExecutor::computeSeededIKJointTarget(
  const geometry_msgs::msg::Pose & pose_in_base,
  const std::vector<double> & seed_joints,
  const std::string & base_frame,
  std::vector<double> & out_joints)
{
  moveit::core::RobotState ik_state(*arm_.getCurrentState());
  const moveit::core::JointModelGroup * arm_group =
    ik_state.getRobotModel()->getJointModelGroup("arm");
  ik_state.setJointGroupPositions(arm_group, seed_joints);

  // setFromIK expects a pose in the robot model frame ("world" here), while
  // our target is expressed in the base frame. Convert it first.
  Eigen::Isometry3d pose_in_base_link = Eigen::Isometry3d::Identity();
  pose_in_base_link.translation() << pose_in_base.position.x,
    pose_in_base.position.y,
    pose_in_base.position.z;
  pose_in_base_link.linear() =
    Eigen::Quaterniond(
    pose_in_base.orientation.w,
    pose_in_base.orientation.x,
    pose_in_base.orientation.y,
    pose_in_base.orientation.z).toRotationMatrix();

  const Eigen::Isometry3d pose_in_model =
    ik_state.getGlobalLinkTransform(base_frame) * pose_in_base_link;

  geometry_msgs::msg::Pose ik_target;
  ik_target.position.x = pose_in_model.translation().x();
  ik_target.position.y = pose_in_model.translation().y();
  ik_target.position.z = pose_in_model.translation().z();
  const Eigen::Quaterniond ik_q(pose_in_model.linear());
  ik_target.orientation.x = ik_q.x();
  ik_target.orientation.y = ik_q.y();
  ik_target.orientation.z = ik_q.z();
  ik_target.orientation.w = ik_q.w();

  if (!ik_state.setFromIK(arm_group, ik_target, 1.0)) {
    RCLCPP_ERROR(logger_, "IK failed for the requested pose");
    return false;
  }

  ik_state.copyJointGroupPositions(arm_group, out_joints);
  return true;
}

std::vector<double> MotionExecutor::getCurrentJoints(MoveGroup & group)
{
  std::vector<double> joints;
  const moveit::core::JointModelGroup * arm_group =
    group.getCurrentState()->getRobotModel()->getJointModelGroup("arm");
  group.getCurrentState()->copyJointGroupPositions(arm_group, joints);
  return joints;
}

}  // namespace robot_move
