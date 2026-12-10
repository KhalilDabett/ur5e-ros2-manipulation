#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "robot_move/config.hpp"

using robot_move::Config;
using robot_move::Target;

TEST(TestConfig, DefaultsMatchOriginalProgram)
{
  Config config;

  EXPECT_EQ(config.world_frame, "world");
  EXPECT_EQ(config.base_frame, "base_link");
  EXPECT_EQ(config.object_id, "cylinder1");
  EXPECT_DOUBLE_EQ(config.object_center_x, 0.5);
  EXPECT_DOUBLE_EQ(config.object_center_y, 0.4);
  EXPECT_DOUBLE_EQ(config.object_center_z, 0.855);
  EXPECT_DOUBLE_EQ(config.gripper_open[0], 0.005);
  EXPECT_DOUBLE_EQ(config.gripper_close[0], 0.015);
  EXPECT_DOUBLE_EQ(config.velocity_scaling, 0.2);
  EXPECT_EQ(config.pilz_pipeline, "pilz_industrial_motion_planner");
  EXPECT_EQ(config.ompl_pipeline, "ompl");
  EXPECT_EQ(config.ptp_planner, "PTP");
  EXPECT_EQ(config.lin_planner, "LIN");
}

TEST(TestConfig, CreatePoseBuildsExpectedQuaternion)
{
  // RPY (0, pi, 0) is a 180-degree rotation about Y.
  const auto pose = robot_move::createPose(0.5, 0.4, 0.13, 0.0, M_PI, 0.0);

  EXPECT_DOUBLE_EQ(pose.position.x, 0.5);
  EXPECT_DOUBLE_EQ(pose.position.y, 0.4);
  EXPECT_DOUBLE_EQ(pose.position.z, 0.13);
  EXPECT_NEAR(pose.orientation.x, 0.0, 1e-9);
  EXPECT_NEAR(pose.orientation.y, 1.0, 1e-9);
  EXPECT_NEAR(pose.orientation.z, 0.0, 1e-9);
  EXPECT_NEAR(pose.orientation.w, 0.0, 1e-9);
}

TEST(TestConfig, TargetPoseUsesRequestedHeight)
{
  Target target;
  target.x = -0.5;
  target.y = -0.4;
  target.roll = 0.0;
  target.pitch = M_PI;
  target.yaw = M_PI;

  const auto pose = robot_move::targetPose(target, 0.35);

  EXPECT_DOUBLE_EQ(pose.position.x, -0.5);
  EXPECT_DOUBLE_EQ(pose.position.y, -0.4);
  EXPECT_DOUBLE_EQ(pose.position.z, 0.35);
}

TEST(TestConfig, DefaultConfigIsValid)
{
  Config config;
  std::vector<std::string> errors;

  EXPECT_TRUE(robot_move::validateConfig(config, errors));
  EXPECT_TRUE(errors.empty());
}

TEST(TestConfig, RejectsInvalidConfigurations)
{
  std::vector<std::string> errors;

  Config bad_pose;
  bad_pose.upright_pose = {0.0, -1.047};
  EXPECT_FALSE(robot_move::validateConfig(bad_pose, errors));

  Config bad_gripper;
  bad_gripper.gripper_open = {0.005};
  EXPECT_FALSE(robot_move::validateConfig(bad_gripper, errors));

  Config bad_speed;
  bad_speed.velocity_scaling = 0.0;
  EXPECT_FALSE(robot_move::validateConfig(bad_speed, errors));

  Config bad_step;
  bad_step.cartesian_step = -0.005;
  EXPECT_FALSE(robot_move::validateConfig(bad_step, errors));

  Config bad_object;
  bad_object.object_radius = 0.0;
  EXPECT_FALSE(robot_move::validateConfig(bad_object, errors));

  Config bad_planner;
  bad_planner.lin_planner.clear();
  EXPECT_FALSE(robot_move::validateConfig(bad_planner, errors));
}
