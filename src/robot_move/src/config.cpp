#include "robot_move/config.hpp"

#include <cmath>

#include <tf2/LinearMath/Quaternion.h>

namespace robot_move
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

Target loadTarget(
  const rclcpp::Node::SharedPtr & node,
  const std::string & prefix,
  const Target & defaults)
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

}  // namespace

geometry_msgs::msg::Pose createPose(
  double x, double y, double z,
  double roll, double pitch, double yaw)
{
  geometry_msgs::msg::Pose pose;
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

geometry_msgs::msg::Pose targetPose(const Target & target, double z)
{
  return createPose(target.x, target.y, z, target.roll, target.pitch, target.yaw);
}

bool validateConfig(const Config & config, std::vector<std::string> & errors)
{
  errors.clear();

  if (config.upright_pose.size() != 6) {
    errors.push_back("upright_pose must contain exactly 6 values");
  }
  if (config.gripper_open.size() != 2 || config.gripper_close.size() != 2) {
    errors.push_back("gripper.open and gripper.close must each contain 2 values");
  }
  if (config.velocity_scaling <= 0.0 || config.velocity_scaling > 1.0) {
    errors.push_back("planning.velocity_scaling must be in (0, 1]");
  }
  if (config.acceleration_scaling <= 0.0 || config.acceleration_scaling > 1.0) {
    errors.push_back("planning.acceleration_scaling must be in (0, 1]");
  }
  if (config.cartesian_step <= 0.0) {
    errors.push_back("planning.cartesian_step must be positive");
  }
  if (config.cartesian_fraction_threshold <= 0.0 ||
    config.cartesian_fraction_threshold > 1.0)
  {
    errors.push_back("planning.cartesian_fraction_threshold must be in (0, 1]");
  }
  if (config.object_radius <= 0.0 || config.object_height <= 0.0) {
    errors.push_back("object.radius and object.height must be positive");
  }
  if (config.table_width <= 0.0 || config.table_length <= 0.0 ||
    config.table_height <= 0.0)
  {
    errors.push_back("table.width, table.length and table.height must be positive");
  }
  if (config.pilz_pipeline.empty() || config.ompl_pipeline.empty() ||
    config.ptp_planner.empty() || config.lin_planner.empty())
  {
    errors.push_back("planner pipeline and planner ids must not be empty");
  }

  return errors.empty();
}

Config loadConfig(const rclcpp::Node::SharedPtr & node)
{
  Config config;

  config.world_frame = node->declare_parameter<std::string>("world_frame", config.world_frame);
  config.base_frame = node->declare_parameter<std::string>("base_frame", config.base_frame);

  config.object_id = node->declare_parameter<std::string>("object.id", config.object_id);
  config.object_radius = node->declare_parameter<double>("object.radius", config.object_radius);
  config.object_height = node->declare_parameter<double>("object.height", config.object_height);
  config.object_center_x =
    node->declare_parameter<double>("object.center_x", config.object_center_x);
  config.object_center_y =
    node->declare_parameter<double>("object.center_y", config.object_center_y);
  config.object_center_z =
    node->declare_parameter<double>("object.center_z", config.object_center_z);
  config.object_attach_offset_z = node->declare_parameter<double>(
    "object.attach_offset_z", config.object_attach_offset_z);

  config.table_id = node->declare_parameter<std::string>("table.id", config.table_id);
  config.table_center_x = node->declare_parameter<double>("table.center_x", config.table_center_x);
  config.table_center_y = node->declare_parameter<double>("table.center_y", config.table_center_y);
  config.table_center_z = node->declare_parameter<double>("table.center_z", config.table_center_z);
  config.table_width = node->declare_parameter<double>("table.width", config.table_width);
  config.table_length = node->declare_parameter<double>("table.length", config.table_length);
  config.table_height = node->declare_parameter<double>("table.height", config.table_height);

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
  config.pilz_pipeline = node->declare_parameter<std::string>(
    "planning.pilz_pipeline", config.pilz_pipeline);
  config.ompl_pipeline = node->declare_parameter<std::string>(
    "planning.ompl_pipeline", config.ompl_pipeline);
  config.ptp_planner = node->declare_parameter<std::string>(
    "planning.ptp_planner", config.ptp_planner);
  config.lin_planner = node->declare_parameter<std::string>(
    "planning.lin_planner", config.lin_planner);

  return config;
}

void logConfig(const Config & config, const rclcpp::Logger & logger)
{
  RCLCPP_INFO(
    logger, "Pick target : (%.3f, %.3f) z above/pre/grasp = %.3f/%.3f/%.3f",
    config.pick.x, config.pick.y,
    config.pick.above_z, config.pick.pre_z, config.pick.grasp_z);
  RCLCPP_INFO(
    logger, "Place target: (%.3f, %.3f) z above/pre/grasp = %.3f/%.3f/%.3f",
    config.place.x, config.place.y,
    config.place.above_z, config.place.pre_z, config.place.grasp_z);
  RCLCPP_INFO(
    logger, "Planning    : time=%.1fs vel=%.2f acc=%.2f step=%.3fm threshold=%.2f",
    config.planning_time, config.velocity_scaling,
    config.acceleration_scaling, config.cartesian_step,
    config.cartesian_fraction_threshold);
  RCLCPP_INFO(
    logger, "Planners    : free-space=%s/%s  linear=%s/%s  fallback=%s",
    config.pilz_pipeline.c_str(), config.ptp_planner.c_str(),
    config.pilz_pipeline.c_str(), config.lin_planner.c_str(),
    config.ompl_pipeline.c_str());
}

}  // namespace robot_move
