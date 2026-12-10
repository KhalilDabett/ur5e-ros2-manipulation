#ifndef ROBOT_MOVE__PICK_PLACE_TASK_HPP_
#define ROBOT_MOVE__PICK_PLACE_TASK_HPP_

#include <functional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <rclcpp/logger.hpp>

#include "robot_move/config.hpp"
#include "robot_move/motion_executor.hpp"
#include "robot_move/scene_manager.hpp"

namespace robot_move
{

/// One request to perform a pick-and-place cycle.
/// Poses are expressed in `base_frame` unless a server transforms them first.
struct PickPlaceRequest
{
  std::string object_id;
  geometry_msgs::msg::Pose pick_pose;
  geometry_msgs::msg::Pose place_pose;
  double approach_offset{0.22};
  double pre_grasp_offset{0.07};
  bool attach_object{true};
};

/// Final outcome of one request. This maps directly onto the action Result.
struct PickPlaceOutcome
{
  bool success{false};
  std::string error_code;
  std::string message;
};

/// Called on every state transition. `progress` is in [0, 1].
using FeedbackCallback = std::function<void (
      const std::string & state,
      double progress,
      const geometry_msgs::msg::Pose & current_pose)>;

/// Returns true when the request should be canceled.
using CancelCheck = std::function<bool ()>;

/// Check a request without touching the robot. Useful for unit tests and for
/// rejecting bad action goals before they start moving the arm.
bool validateRequest(
  const PickPlaceRequest & request,
  std::vector<std::string> & errors);

/// The reusable task layer. Both the one-shot demo and the action server call
/// this class, so there is exactly one implementation of the motion sequence.
class PickPlaceTask
{
public:
  using MoveGroup = moveit::planning_interface::MoveGroupInterface;

  PickPlaceTask(
    MoveGroup & arm,
    MoveGroup & gripper,
    SceneManager & scene,
    MotionExecutor & motion,
    const Config & config,
    rclcpp::Logger logger);

  PickPlaceOutcome run(
    const PickPlaceRequest & request,
    const FeedbackCallback & feedback = {},
    const CancelCheck & is_canceled = {});

private:
  MoveGroup & arm_;
  MoveGroup & gripper_;
  SceneManager & scene_;
  MotionExecutor & motion_;
  Config config_;
  rclcpp::Logger logger_;
};

}  // namespace robot_move

#endif  // ROBOT_MOVE__PICK_PLACE_TASK_HPP_
