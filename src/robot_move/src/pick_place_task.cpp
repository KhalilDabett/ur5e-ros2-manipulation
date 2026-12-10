#include "robot_move/pick_place_task.hpp"

#include <chrono>
#include <cmath>
#include <string>
#include <vector>

namespace robot_move
{
namespace
{

constexpr double kQuaternionEpsilon = 1e-6;
constexpr double kPi = 3.14159265358979323846;

bool isFinitePose(const geometry_msgs::msg::Pose & pose)
{
  const auto & p = pose.position;
  const auto & q = pose.orientation;
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
         std::isfinite(q.x) && std::isfinite(q.y) &&
         std::isfinite(q.z) && std::isfinite(q.w);
}

geometry_msgs::msg::Pose normalizeOrientation(geometry_msgs::msg::Pose pose)
{
  const auto & q = pose.orientation;
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (norm > kQuaternionEpsilon) {
    pose.orientation.x /= norm;
    pose.orientation.y /= norm;
    pose.orientation.z /= norm;
    pose.orientation.w /= norm;
  }
  return pose;
}

geometry_msgs::msg::Pose offsetZ(
  const geometry_msgs::msg::Pose & pose,
  double dz)
{
  geometry_msgs::msg::Pose out = pose;
  out.position.z += dz;
  return out;
}

std::string joinErrors(const std::vector<std::string> & errors)
{
  std::string joined;
  for (const auto & error : errors) {
    if (!joined.empty()) {
      joined += "; ";
    }
    joined += error;
  }
  return joined;
}

}  // namespace

bool validateRequest(
  const PickPlaceRequest & request,
  std::vector<std::string> & errors)
{
  errors.clear();

  if (request.object_id.empty()) {
    errors.push_back("object_id must not be empty");
  }
  if (!std::isfinite(request.approach_offset) || request.approach_offset < 0.0) {
    errors.push_back("approach_offset must be a finite value >= 0");
  }
  if (!std::isfinite(request.pre_grasp_offset) || request.pre_grasp_offset < 0.0) {
    errors.push_back("pre_grasp_offset must be a finite value >= 0");
  }
  if (request.pre_grasp_offset > request.approach_offset) {
    errors.push_back("pre_grasp_offset must not be larger than approach_offset");
  }
  if (!isFinitePose(request.pick_pose)) {
    errors.push_back("pick_pose contains a non-finite position or orientation");
  }
  if (!isFinitePose(request.place_pose)) {
    errors.push_back("place_pose contains a non-finite position or orientation");
  }

  const auto & pick_q = request.pick_pose.orientation;
  const auto & place_q = request.place_pose.orientation;
  const double pick_norm = std::sqrt(
    pick_q.x * pick_q.x + pick_q.y * pick_q.y +
    pick_q.z * pick_q.z + pick_q.w * pick_q.w);
  const double place_norm = std::sqrt(
    place_q.x * place_q.x + place_q.y * place_q.y +
    place_q.z * place_q.z + place_q.w * place_q.w);
  if (pick_norm <= kQuaternionEpsilon) {
    errors.push_back("pick_pose orientation has zero length");
  }
  if (place_norm <= kQuaternionEpsilon) {
    errors.push_back("place_pose orientation has zero length");
  }

  return errors.empty();
}

PickPlaceTask::PickPlaceTask(
  MoveGroup & arm,
  MoveGroup & gripper,
  SceneManager & scene,
  MotionExecutor & motion,
  const Config & config,
  rclcpp::Logger logger)
: arm_(arm),
  gripper_(gripper),
  scene_(scene),
  motion_(motion),
  config_(config),
  logger_(logger)
{}

PickPlaceOutcome PickPlaceTask::run(
  const PickPlaceRequest & request,
  const FeedbackCallback & feedback,
  const CancelCheck & is_canceled)
{
  PickPlaceOutcome outcome;

  std::vector<std::string> errors;
  if (!validateRequest(request, errors)) {
    outcome.error_code = "invalid_request";
    outcome.message = joinErrors(errors);
    return outcome;
  }

  PickPlaceRequest req = request;
  req.pick_pose = normalizeOrientation(req.pick_pose);
  req.place_pose = normalizeOrientation(req.place_pose);

  const auto pAabove = offsetZ(req.pick_pose, req.approach_offset);
  const auto pApre = offsetZ(req.pick_pose, req.pre_grasp_offset);
  const auto pAgrasp = req.pick_pose;
  const auto pBabove = offsetZ(req.place_pose, req.approach_offset);
  const auto pBpre = offsetZ(req.place_pose, req.pre_grasp_offset);
  const auto pBgrasp = req.place_pose;

  MotionExecutor::Plan plan;
  std::vector<double> above_a_joints;
  bool object_attached = false;

  auto ptpArm = [&](const std::string & name) {
      return motion_.planAndExecute(
        arm_, plan, name, config_.pilz_pipeline, config_.ptp_planner);
    };
  auto linArm = [&](const geometry_msgs::msg::Pose & pose, const std::string & name) {
      return motion_.planAndExecutePose(
        arm_, plan, pose, name, config_.pilz_pipeline, config_.lin_planner);
    };
  auto omplGripper = [&](const std::string & name) {
      return motion_.planAndExecute(
        gripper_, plan, name, config_.ompl_pipeline, "");
    };
  auto cartesianFallback = [&](const std::vector<geometry_msgs::msg::Pose> & waypoints,
      const std::string & name)
    {
      return motion_.executeCartesian(arm_, waypoints, name + " (Cartesian fallback)");
    };

  auto report = [&](const std::string & state, double progress) {
      if (feedback) {
        feedback(state, progress, arm_.getCurrentPose().pose);
      }
    };
  auto canceled = [&]() {
      return is_canceled && is_canceled();
    };

  // One exit path so an attached object is always detached on failure.
  auto finish = [&](bool success, const std::string & code, const std::string & message) {
      if (object_attached) {
        RCLCPP_WARN(logger_, "Detaching '%s' during cleanup", req.object_id.c_str());
        scene_.detachObject(req.object_id);
        object_attached = false;
      }
      outcome.success = success;
      outcome.error_code = code;
      outcome.message = message;
      return outcome;
    };
  auto checkCancel = [&]() {
      return finish(false, "canceled", "Task canceled by client");
    };

  if (canceled()) {
    return finish(false, "canceled", "Task canceled before it started");
  }

  report("clearing_scene", 0.02);
  scene_.clearLeftover(req.object_id);
  scene_.addTable(
    config_.table_id,
    config_.world_frame,
    config_.table_center_x, config_.table_center_y, config_.table_center_z,
    config_.table_width, config_.table_length, config_.table_height);

  if (canceled()) {return checkCancel();}

  report("home", 0.08);
  arm_.setNamedTarget("home");
  if (!ptpArm("Home position.")) {
    return finish(false, "motion_failed", "Failed to move to the home position");
  }

  if (canceled()) {return checkCancel();}

  report("gripper_open", 0.15);
  gripper_.setJointValueTarget(config_.gripper_open);
  if (!omplGripper("Open the gripper.")) {
    return finish(false, "motion_failed", "Failed to open the gripper");
  }
  rclcpp::sleep_for(std::chrono::milliseconds(1000));

  if (canceled()) {return checkCancel();}

  report("upright", 0.22);
  arm_.setJointValueTarget(config_.upright_pose);
  if (!ptpArm("Move to upright shoulder pose")) {
    return finish(false, "motion_failed", "Failed to move to the upright pose");
  }

  if (canceled()) {return checkCancel();}

  report("above_pick", 0.32);
  if (!motion_.computeSeededIKJointTarget(
      pAabove, config_.upright_pose, config_.base_frame, above_a_joints))
  {
    return finish(false, "ik_failed", "IK failed for the pose above the pick location");
  }
  arm_.setJointValueTarget(above_a_joints);
  if (!ptpArm("Move above pick")) {
    return finish(false, "motion_failed", "Failed to move above the pick location");
  }

  if (canceled()) {return checkCancel();}

  report("approach_pick", 0.45);
  rclcpp::sleep_for(std::chrono::milliseconds(300));
  if (!linArm(pAgrasp, "Straight line to grasp at pick") &&
    !cartesianFallback({pApre, pAgrasp}, "Straight line to grasp at pick"))
  {
    return finish(false, "motion_failed", "Failed to approach the pick location");
  }

  if (canceled()) {return checkCancel();}

  report("close_gripper", 0.55);
  gripper_.setJointValueTarget(config_.gripper_close);
  if (!omplGripper("Close gripper to pick")) {
    return finish(false, "motion_failed", "Failed to close the gripper");
  }
  rclcpp::sleep_for(std::chrono::milliseconds(1000));

  if (req.attach_object) {
    if (canceled()) {return checkCancel();}
    report("attach_object", 0.60);
    const auto attach_pose = createPose(
      req.pick_pose.position.x,
      req.pick_pose.position.y,
      req.pick_pose.position.z + config_.object_attach_offset_z,
      0.0, 0.0, 0.0);
    scene_.attachObject(
      req.object_id,
      config_.base_frame,
      attach_pose,
      config_.object_radius,
      config_.object_height);
    object_attached = true;
    rclcpp::sleep_for(std::chrono::milliseconds(500));
  }

  if (canceled()) {return checkCancel();}

  report("lift", 0.66);
  rclcpp::sleep_for(std::chrono::milliseconds(300));
  if (!linArm(pAabove, "Straight line back up from pick") &&
    !cartesianFallback({pApre, pAabove}, "Straight line back up from pick"))
  {
    return finish(false, "motion_failed", "Failed to lift from the pick location");
  }

  if (canceled()) {return checkCancel();}

  report("above_place", 0.75);
  // Rotate the base toward the place location while staying above the pick
  // point, then use a straight-line LIN move downward. Deriving the angle from
  // the goal keeps this working for place poses that are not exactly opposite.
  const double pick_angle = std::atan2(
    req.pick_pose.position.y, req.pick_pose.position.x);
  const double place_angle = std::atan2(
    req.place_pose.position.y, req.place_pose.position.x);
  double base_delta = place_angle - pick_angle;
  while (base_delta > kPi) {
    base_delta -= 2.0 * kPi;
  }
  while (base_delta < -kPi) {
    base_delta += 2.0 * kPi;
  }
  auto above_place_joints = motion_.getCurrentJoints(arm_);
  above_place_joints[0] += base_delta;
  arm_.setJointValueTarget(above_place_joints);
  if (!ptpArm("Rotate toward place")) {
    return finish(false, "motion_failed", "Failed to rotate toward the place location");
  }

  if (canceled()) {return checkCancel();}

  report("approach_place", 0.85);
  rclcpp::sleep_for(std::chrono::milliseconds(300));
  if (!linArm(pBgrasp, "Straight line to release at place") &&
    !cartesianFallback({pBpre, pBgrasp}, "Straight line to release at place"))
  {
    return finish(false, "motion_failed", "Failed to approach the place location");
  }

  if (canceled()) {return checkCancel();}

  report("release", 0.90);
  gripper_.setJointValueTarget(config_.gripper_open);
  if (!omplGripper("Open gripper at place")) {
    return finish(false, "motion_failed", "Failed to open the gripper at the place location");
  }
  rclcpp::sleep_for(std::chrono::milliseconds(1000));

  if (object_attached) {
    scene_.detachObject(req.object_id);
    object_attached = false;
    rclcpp::sleep_for(std::chrono::milliseconds(500));
  }

  if (canceled()) {return checkCancel();}

  report("retract", 0.95);
  if (!linArm(pBabove, "Retract from place") &&
    !cartesianFallback({pBpre, pBabove}, "Retract from place"))
  {
    return finish(false, "motion_failed", "Failed to retract from the place location");
  }

  if (canceled()) {return checkCancel();}

  report("home", 0.98);
  arm_.setNamedTarget("home");
  if (!ptpArm("Back to home")) {
    return finish(false, "motion_failed", "Failed to return home");
  }

  report("completed", 1.0);
  return finish(true, "", "Pick-and-place completed");
}

}  // namespace robot_move
