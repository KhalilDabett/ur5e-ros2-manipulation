#include <atomic>
#include <cstdlib>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <rcl_action/action_server.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2/time.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "robot_move/config.hpp"
#include "robot_move/motion_executor.hpp"
#include "robot_move/pick_place_task.hpp"
#include "robot_move/scene_manager.hpp"
#include "robot_move_interfaces/action/pick_place.hpp"

namespace
{

using PickPlace = robot_move_interfaces::action::PickPlace;
using GoalHandle = rclcpp_action::ServerGoalHandle<PickPlace>;

class PickPlaceServer
{
public:
  explicit PickPlaceServer(const rclcpp::Node::SharedPtr & node)
  : node_(node),
    arm_(node_, "arm"),
    gripper_(node_, "gripper"),
    planning_scene_(),
    scene_(planning_scene_, node_->get_logger()),
    motion_(arm_, gripper_, node_->get_logger()),
    tf_buffer_(node_->get_clock()),
    tf_listener_(tf_buffer_)
  {
    config_ = robot_move::loadConfig(node_);
    robot_move::logConfig(config_, node_->get_logger());

    std::vector<std::string> errors;
    if (!robot_move::validateConfig(config_, errors)) {
      std::string joined;
      for (const auto & error : errors) {
        if (!joined.empty()) {
          joined += "; ";
        }
        joined += error;
      }
      throw std::runtime_error("Invalid configuration: " + joined);
    }

    motion_.configure(config_);
    task_ = std::make_unique<robot_move::PickPlaceTask>(
      arm_, gripper_, scene_, motion_, config_, node_->get_logger());

    callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::Reentrant);

    const auto options = rcl_action_server_get_default_options();
    diagnostics_pub_ = node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/pick_place/diagnostics", 10);

    action_server_ = rclcpp_action::create_server<PickPlace>(
      node_,
      "pick_place",
      std::bind(
        &PickPlaceServer::handleGoal, this,
        std::placeholders::_1, std::placeholders::_2),
      std::bind(&PickPlaceServer::handleCancel, this, std::placeholders::_1),
      std::bind(&PickPlaceServer::handleAccepted, this, std::placeholders::_1),
      options,
      callback_group_);

    publishDiagnostics(
      "READY", diagnostic_msgs::msg::DiagnosticStatus::OK,
      "Action server ready");
    RCLCPP_INFO(node_->get_logger(), "PickPlace action server ready on /pick_place");
  }

private:
  void publishDiagnostics(
    const std::string & state,
    unsigned char level,
    const std::string & message,
    const std::string & error_code = "")
  {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = node_->now();
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "pick_place_server";
    status.hardware_id = "ur5e_gazebo";
    status.level = level;
    status.message = message;
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = "state";
    kv.value = state;
    status.values.push_back(kv);
    kv.key = "busy";
    kv.value = busy_.load() ? "true" : "false";
    status.values.push_back(kv);
    if (!error_code.empty()) {
      kv.key = "error_code";
      kv.value = error_code;
      status.values.push_back(kv);
    }
    array.status.push_back(status);
    diagnostics_pub_->publish(array);
  }

  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const PickPlace::Goal> goal)
  {
    robot_move::PickPlaceRequest request;
    request.object_id = goal->object_id;
    request.pick_pose = goal->pick_pose.pose;
    request.place_pose = goal->place_pose.pose;
    request.approach_offset = goal->approach_offset;
    request.pre_grasp_offset = goal->pre_grasp_offset;
    request.attach_object = goal->attach_object;

    std::vector<std::string> errors;
    if (!robot_move::validateRequest(request, errors)) {
      std::string joined;
      for (const auto & error : errors) {
        if (!joined.empty()) {
          joined += "; ";
        }
        joined += error;
      }
      RCLCPP_WARN(
        node_->get_logger(), "event=goal_rejected reason=invalid_request detail=\"%s\"",
        joined.c_str());
      publishDiagnostics(
        "REJECTED", diagnostic_msgs::msg::DiagnosticStatus::WARN, joined,
        "invalid_request");
      return rclcpp_action::GoalResponse::REJECT;
    }

    bool expected = false;
    if (!busy_.compare_exchange_strong(expected, true)) {
      RCLCPP_WARN(node_->get_logger(), "event=goal_rejected reason=busy");
      publishDiagnostics(
        "REJECTED", diagnostic_msgs::msg::DiagnosticStatus::WARN,
        "Another pick-and-place task is already running", "busy");
      return rclcpp_action::GoalResponse::REJECT;
    }

    cancel_requested_.store(false);
    RCLCPP_INFO(node_->get_logger(), "event=goal_accepted object_id=%s", goal->object_id.c_str());
    publishDiagnostics("ACCEPTED", diagnostic_msgs::msg::DiagnosticStatus::OK, "Goal accepted");
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handleCancel(
    const std::shared_ptr<GoalHandle>)
  {
    cancel_requested_.store(true);
    RCLCPP_WARN(node_->get_logger(), "event=cancel_requested");
    publishDiagnostics(
      "CANCEL_REQUESTED", diagnostic_msgs::msg::DiagnosticStatus::WARN,
      "Cancel requested");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handleAccepted(const std::shared_ptr<GoalHandle> goal_handle)
  {
    // The callback group is reentrant and the executor has several threads, so
    // this blocking call still allows cancel requests to be processed.
    execute(goal_handle);
  }

  geometry_msgs::msg::PoseStamped toBaseFrame(
    const geometry_msgs::msg::PoseStamped & pose,
    std::string & error)
  {
    error.clear();

    if (pose.header.frame_id.empty() ||
      pose.header.frame_id == config_.base_frame)
    {
      return pose;
    }

    try {
      return tf_buffer_.transform(
        pose, config_.base_frame, tf2::durationFromSec(2.0));
    } catch (const tf2::TransformException & ex) {
      error = "Cannot transform pose from '" + pose.header.frame_id +
        "' to '" + config_.base_frame + "': " + ex.what();
      return pose;
    }
  }

  void execute(const std::shared_ptr<GoalHandle> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<PickPlace::Result>();

    robot_move::PickPlaceRequest request;
    request.object_id = goal->object_id;
    request.approach_offset = goal->approach_offset;
    request.pre_grasp_offset = goal->pre_grasp_offset;
    request.attach_object = goal->attach_object;

    std::string frame_error;
    const auto pick = toBaseFrame(goal->pick_pose, frame_error);
    if (!frame_error.empty()) {
      result->success = false;
      result->error_code = "transform_failed";
      result->message = frame_error;
      RCLCPP_ERROR(
        node_->get_logger(), "event=goal_aborted error_code=transform_failed message=\"%s\"",
        frame_error.c_str());
      publishDiagnostics(
        "ABORTED", diagnostic_msgs::msg::DiagnosticStatus::ERROR, frame_error,
        "transform_failed");
      goal_handle->abort(result);
      busy_.store(false);
      return;
    }

    const auto place = toBaseFrame(goal->place_pose, frame_error);
    if (!frame_error.empty()) {
      result->success = false;
      result->error_code = "transform_failed";
      result->message = frame_error;
      RCLCPP_ERROR(
        node_->get_logger(), "event=goal_aborted error_code=transform_failed message=\"%s\"",
        frame_error.c_str());
      publishDiagnostics(
        "ABORTED", diagnostic_msgs::msg::DiagnosticStatus::ERROR, frame_error,
        "transform_failed");
      goal_handle->abort(result);
      busy_.store(false);
      return;
    }

    request.pick_pose = pick.pose;
    request.place_pose = place.pose;

    auto feedback_callback =
      [this, goal_handle](
      const std::string & state,
      double progress,
      const geometry_msgs::msg::Pose & current_pose)
      {
        auto feedback = std::make_shared<PickPlace::Feedback>();
        feedback->state = state;
        feedback->progress = progress;
        feedback->current_pose.header.stamp = node_->now();
        feedback->current_pose.header.frame_id = config_.base_frame;
        feedback->current_pose.pose = current_pose;
        goal_handle->publish_feedback(feedback);

        RCLCPP_INFO(
          node_->get_logger(), "event=feedback state=%s progress=%.0f",
          state.c_str(), progress * 100.0);
        publishDiagnostics(
          state, diagnostic_msgs::msg::DiagnosticStatus::OK,
          "Executing pick-and-place");
      };

    auto cancel_check = [this]() {
        return cancel_requested_.load();
      };

    robot_move::PickPlaceOutcome outcome;
    try {
      outcome = task_->run(request, feedback_callback, cancel_check);
    } catch (const std::exception & ex) {
      outcome.success = false;
      outcome.error_code = "exception";
      outcome.message = ex.what();
    }

    result->success = outcome.success;
    result->error_code = outcome.error_code;
    result->message = outcome.message;

    if (!outcome.success && outcome.error_code == "canceled") {
      RCLCPP_WARN(
        node_->get_logger(), "event=goal_canceled object_id=%s",
        request.object_id.c_str());
      publishDiagnostics(
        "CANCELED", diagnostic_msgs::msg::DiagnosticStatus::WARN,
        outcome.message, outcome.error_code);
      goal_handle->canceled(result);
    } else if (outcome.success) {
      RCLCPP_INFO(
        node_->get_logger(), "event=goal_succeeded object_id=%s",
        request.object_id.c_str());
      publishDiagnostics(
        "SUCCEEDED", diagnostic_msgs::msg::DiagnosticStatus::OK,
        outcome.message);
      goal_handle->succeed(result);
    } else {
      RCLCPP_ERROR(
        node_->get_logger(), "event=goal_aborted object_id=%s error_code=%s message=\"%s\"",
        request.object_id.c_str(), outcome.error_code.c_str(), outcome.message.c_str());
      publishDiagnostics(
        "ABORTED", diagnostic_msgs::msg::DiagnosticStatus::ERROR,
        outcome.message, outcome.error_code);
      goal_handle->abort(result);
    }

    busy_.store(false);
  }

  rclcpp::Node::SharedPtr node_;
  moveit::planning_interface::MoveGroupInterface arm_;
  moveit::planning_interface::MoveGroupInterface gripper_;
  moveit::planning_interface::PlanningSceneInterface planning_scene_;
  robot_move::SceneManager scene_;
  robot_move::MotionExecutor motion_;
  robot_move::Config config_;
  std::unique_ptr<robot_move::PickPlaceTask> task_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp_action::Server<PickPlace>::SharedPtr action_server_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  std::atomic_bool busy_{false};
  std::atomic_bool cancel_requested_{false};
};

}  // namespace

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<rclcpp::Node>("control_node");

  std::shared_ptr<PickPlaceServer> server;
  try {
    server = std::make_shared<PickPlaceServer>(node);
  } catch (const std::exception & ex) {
    RCLCPP_FATAL(node->get_logger(), "Failed to start server: %s", ex.what());
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  rclcpp::executors::MultiThreadedExecutor executor(
    rclcpp::ExecutorOptions(), 3);
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
