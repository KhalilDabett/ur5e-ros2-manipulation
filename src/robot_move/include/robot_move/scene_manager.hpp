#ifndef ROBOT_MOVE__SCENE_MANAGER_HPP_
#define ROBOT_MOVE__SCENE_MANAGER_HPP_

#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <rclcpp/logger.hpp>

namespace robot_move
{

/// Small wrapper around MoveIt's PlanningSceneInterface.
///
/// It owns the three scene operations the application needs:
///   1. clear a leftover object from an aborted run,
///   2. add the table,
///   3. attach and detach the object during transport.
class SceneManager
{
public:
  explicit SceneManager(
    moveit::planning_interface::PlanningSceneInterface & planning_scene,
    rclcpp::Logger logger);

  /// Remove a leftover attached/collision object from a previous failed run.
  void clearLeftover(const std::string & object_id);

  /// Add the table as a box collision object.
  void addTable(
    const std::string & id,
    const std::string & frame_id,
    double center_x, double center_y, double center_z,
    double width, double length, double height);

  /// Attach an object to tool0 so MoveIt plans around it while carrying it.
  void attachObject(
    const std::string & object_id,
    const std::string & frame_id,
    const geometry_msgs::msg::Pose & pose,
    double radius,
    double height,
    const std::vector<std::string> & touch_links =
    {"left_finger", "right_finger", "gripper_base_link", "gripper_adapter_link", "tool0"});

  /// Detach the object and remove it from the planning scene.
  void detachObject(const std::string & object_id);

private:
  moveit::planning_interface::PlanningSceneInterface & planning_scene_;
  rclcpp::Logger logger_;
};

}  // namespace robot_move

#endif  // ROBOT_MOVE__SCENE_MANAGER_HPP_
