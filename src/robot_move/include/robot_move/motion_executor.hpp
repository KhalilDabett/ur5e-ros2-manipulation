#ifndef ROBOT_MOVE__MOTION_EXECUTOR_HPP_
#define ROBOT_MOVE__MOTION_EXECUTOR_HPP_

#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <rclcpp/logger.hpp>

#include "robot_move/config.hpp"

namespace robot_move
{

/// Owns all MoveIt planning and execution for the pick-and-place cycle.
///
/// The orchestrator only decides *where* to move. This class decides *how*:
/// which pipeline/planner to use, how to fall back, and how to interpolate
/// Cartesian paths.
class MotionExecutor
{
public:
  using MoveGroup = moveit::planning_interface::MoveGroupInterface;
  using Plan = MoveGroup::Plan;

  MotionExecutor(MoveGroup & arm, MoveGroup & gripper, rclcpp::Logger logger);

  /// Apply planning time, scaling factors and tolerances from Config.
  void configure(const Config & config);

  /// Plan and execute whatever target is currently set on `group`.
  /// If the requested pipeline fails, retry once with the OMPL fallback.
  bool planAndExecute(
    MoveGroup & group,
    Plan & plan,
    const std::string & stepName,
    const std::string & pipeline,
    const std::string & planner);

  /// Convenience wrapper: set a pose target, then plan/execute it.
  bool planAndExecutePose(
    MoveGroup & group,
    Plan & plan,
    const geometry_msgs::msg::Pose & pose,
    const std::string & stepName,
    const std::string & pipeline,
    const std::string & planner);

  /// Interpolate a straight Cartesian path through the given waypoints.
  /// Kept as a fallback when a Pilz LIN request cannot be solved.
  bool executeCartesian(
    MoveGroup & group,
    const std::vector<geometry_msgs::msg::Pose> & waypoints,
    const std::string & stepName);

  /// Solve IK for a pose expressed in the robot base frame, seeded from a
  /// known joint configuration. This keeps the arm in the intended IK branch.
  bool computeSeededIKJointTarget(
    const geometry_msgs::msg::Pose & pose_in_base,
    const std::vector<double> & seed_joints,
    const std::string & base_frame,
    std::vector<double> & out_joints);

  /// Read the current arm joint values in group order.
  std::vector<double> getCurrentJoints(MoveGroup & group);

private:
  MoveGroup & arm_;
  MoveGroup & gripper_;
  rclcpp::Logger logger_;
  Config config_;
};

}  // namespace robot_move

#endif  // ROBOT_MOVE__MOTION_EXECUTOR_HPP_
