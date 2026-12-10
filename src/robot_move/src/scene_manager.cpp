#include "robot_move/scene_manager.hpp"

#include <chrono>

#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

namespace robot_move
{

SceneManager::SceneManager(
  moveit::planning_interface::PlanningSceneInterface & planning_scene,
  rclcpp::Logger logger)
: planning_scene_(planning_scene), logger_(logger)
{}

void SceneManager::clearLeftover(const std::string & object_id)
{
  moveit_msgs::msg::AttachedCollisionObject leftover;
  leftover.link_name = "tool0";
  leftover.object.id = object_id;
  leftover.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
  planning_scene_.applyAttachedCollisionObjects({leftover});
  planning_scene_.removeCollisionObjects({object_id});
  RCLCPP_INFO(logger_, "Cleared any leftover '%s' object", object_id.c_str());
}

void SceneManager::addTable(
  const std::string & id,
  const std::string & frame_id,
  double center_x, double center_y, double center_z,
  double width, double length, double height)
{
  moveit_msgs::msg::CollisionObject table;
  table.header.frame_id = frame_id;
  table.id = id;

  shape_msgs::msg::SolidPrimitive box;
  box.type = box.BOX;
  box.dimensions = {width, length, height};

  geometry_msgs::msg::Pose pose;
  pose.position.x = center_x;
  pose.position.y = center_y;
  pose.position.z = center_z;
  pose.orientation.w = 1.0;

  table.primitives.push_back(box);
  table.primitive_poses.push_back(pose);
  table.operation = table.ADD;

  planning_scene_.applyCollisionObjects({table});
  RCLCPP_INFO(logger_, "Table '%s' added as the collision object!", id.c_str());
  rclcpp::sleep_for(std::chrono::milliseconds(500));
}

void SceneManager::attachObject(
  const std::string & object_id,
  const std::string & frame_id,
  const geometry_msgs::msg::Pose & pose,
  double radius,
  double height,
  const std::vector<std::string> & touch_links)
{
  moveit_msgs::msg::AttachedCollisionObject aco;
  aco.link_name = "tool0";
  aco.object.header.frame_id = frame_id;
  aco.object.id = object_id;

  shape_msgs::msg::SolidPrimitive primitive;
  primitive.type = primitive.CYLINDER;
  primitive.dimensions = {height, radius};

  aco.object.primitives.push_back(primitive);
  aco.object.primitive_poses.push_back(pose);
  aco.object.operation = aco.object.ADD;
  aco.touch_links = touch_links;

  planning_scene_.applyAttachedCollisionObjects({aco});
  RCLCPP_INFO(
    logger_, "Object '%s' added as the attached collision object!", object_id.c_str());
  rclcpp::sleep_for(std::chrono::milliseconds(500));
}

void SceneManager::detachObject(const std::string & object_id)
{
  moveit_msgs::msg::AttachedCollisionObject aco;
  aco.link_name = "tool0";
  aco.object.id = object_id;
  aco.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
  planning_scene_.applyAttachedCollisionObjects({aco});
  planning_scene_.removeCollisionObjects({object_id});
  RCLCPP_INFO(
    logger_, "Object '%s' removed as the collision object!", object_id.c_str());
  rclcpp::sleep_for(std::chrono::milliseconds(500));
}

}  // namespace robot_move
