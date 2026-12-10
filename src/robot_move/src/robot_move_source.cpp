// One-shot demo entry point. It builds a PickPlaceRequest from the YAML
// parameters and runs exactly the same task used by the action server.
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>

#include "robot_move/config.hpp"
#include "robot_move/motion_executor.hpp"
#include "robot_move/pick_place_task.hpp"
#include "robot_move/scene_manager.hpp"

#include <cstdlib>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using MoveGroup = moveit::planning_interface::MoveGroupInterface;
using PlanningScene = moveit::planning_interface::PlanningSceneInterface;

namespace
{

void runExecutor(rclcpp::executors::SingleThreadedExecutor * executor)
{
  executor->spin();
}

}  // namespace

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("control_node");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner(runExecutor, &executor);

  bool success = false;
  {
    MoveGroup arm(node, "arm");
    MoveGroup gripper(node, "gripper");
    PlanningScene planning_scene;
    robot_move::SceneManager scene(planning_scene, node->get_logger());
    robot_move::MotionExecutor motion(arm, gripper, node->get_logger());

    const robot_move::Config config = robot_move::loadConfig(node);
    robot_move::logConfig(config, node->get_logger());

    std::vector<std::string> errors;
    if (!robot_move::validateConfig(config, errors)) {
      for (const auto & error : errors) {
        RCLCPP_ERROR(node->get_logger(), "%s", error.c_str());
      }
      RCLCPP_ERROR(node->get_logger(), "Invalid configuration, aborting");
    } else {
      motion.configure(config);

      robot_move::PickPlaceRequest request;
      request.object_id = config.object_id;
      request.pick_pose = robot_move::createPose(
        config.pick.x, config.pick.y, config.pick.grasp_z,
        config.pick.roll, config.pick.pitch, config.pick.yaw);
      request.place_pose = robot_move::createPose(
        config.place.x, config.place.y, config.place.grasp_z,
        config.place.roll, config.place.pitch, config.place.yaw);
      request.approach_offset = config.pick.above_z - config.pick.grasp_z;
      request.pre_grasp_offset = config.pick.pre_z - config.pick.grasp_z;
      request.attach_object = true;

      robot_move::PickPlaceTask task(
        arm, gripper, scene, motion, config, node->get_logger());
      const auto outcome = task.run(request);
      success = outcome.success;

      if (success) {
        RCLCPP_INFO(node->get_logger(), "Completed");
      } else {
        RCLCPP_ERROR(
          node->get_logger(), "Pick-and-place failed [%s]: %s",
          outcome.error_code.c_str(), outcome.message.c_str());
      }
    }
  }

  rclcpp::shutdown();
  spinner.join();
  return success ? EXIT_SUCCESS : EXIT_FAILURE;
}
