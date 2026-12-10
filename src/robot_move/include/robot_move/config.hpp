#ifndef ROBOT_MOVE__CONFIG_HPP_
#define ROBOT_MOVE__CONFIG_HPP_

#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/node.hpp>

namespace robot_move
{

/// One pick or place location. Positions are expressed in `base_frame`.
struct Target
{
  double x{0.0};
  double y{0.0};
  double above_z{0.0};
  double pre_z{0.0};
  double grasp_z{0.0};
  double roll{0.0};
  double pitch{0.0};
  double yaw{0.0};
};

/// Every tunable value of the pick-and-place cycle.
struct Config
{
  std::string world_frame{"world"};
  std::string base_frame{"base_link"};

  std::string object_id{"cylinder1"};
  double object_radius{0.016};
  double object_height{0.1};
  double object_center_x{0.5};
  double object_center_y{0.4};
  double object_center_z{0.855};
  // Offset from the grasp pose to the object's geometric center, expressed in
  // base_frame. Used only to build the attached collision object.
  double object_attach_offset_z{-0.075};

  std::string table_id{"table"};
  double table_center_x{0.0};
  double table_center_y{0.0};
  double table_center_z{0.399};
  double table_width{2.0};
  double table_length{2.0};
  double table_height{0.798};

  Target pick;
  Target place;

  std::vector<double> upright_pose{0.0, -1.047, 1.57, 0.0, 0.0, 0.0};
  std::vector<double> gripper_open{0.005, 0.005};
  std::vector<double> gripper_close{0.015, 0.015};

  double planning_time{15.0};
  double velocity_scaling{0.2};
  double acceleration_scaling{0.2};
  double position_tolerance{0.01};
  double orientation_tolerance{0.05};
  double gripper_joint_tolerance{0.002};
  double cartesian_step{0.005};
  double cartesian_fraction_threshold{0.95};

  // Planner selection. Pilz is used for deterministic industrial motion;
  // OMPL stays available as a general-purpose fallback.
  std::string pilz_pipeline{"pilz_industrial_motion_planner"};
  std::string ompl_pipeline{"ompl"};
  std::string ptp_planner{"PTP"};
  std::string lin_planner{"LIN"};
};

/// Build a Pose from position and Euler angles. Pure function, no ROS needed.
geometry_msgs::msg::Pose createPose(
  double x, double y, double z,
  double roll, double pitch, double yaw);

/// Build a pose for a Target at a specific z height.
geometry_msgs::msg::Pose targetPose(const Target & target, double z);

/// Validate a Config. Returns true when valid; otherwise fills `errors`.
bool validateConfig(const Config & config, std::vector<std::string> & errors);

/// Read all ROS parameters from a node and return a Config.
Config loadConfig(const rclcpp::Node::SharedPtr & node);

/// Log the main configuration values once at startup.
void logConfig(const Config & config, const rclcpp::Logger & logger);

}  // namespace robot_move

#endif  // ROBOT_MOVE__CONFIG_HPP_
