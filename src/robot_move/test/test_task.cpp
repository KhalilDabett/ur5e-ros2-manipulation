#include <gtest/gtest.h>

#include <limits>
#include <string>
#include <vector>

#include "robot_move/pick_place_task.hpp"

namespace
{

robot_move::PickPlaceRequest validRequest()
{
  robot_move::PickPlaceRequest request;
  request.object_id = "cylinder1";

  request.pick_pose.position.x = 0.5;
  request.pick_pose.position.y = 0.4;
  request.pick_pose.position.z = 0.13;
  request.pick_pose.orientation.w = 1.0;

  request.place_pose.position.x = -0.5;
  request.place_pose.position.y = -0.4;
  request.place_pose.position.z = 0.13;
  request.place_pose.orientation.w = 1.0;

  request.approach_offset = 0.22;
  request.pre_grasp_offset = 0.07;
  request.attach_object = true;
  return request;
}

}  // namespace

TEST(TestTask, ValidRequestPasses)
{
  std::vector<std::string> errors;
  EXPECT_TRUE(robot_move::validateRequest(validRequest(), errors));
  EXPECT_TRUE(errors.empty());
}

TEST(TestTask, RejectsEmptyObjectId)
{
  auto request = validRequest();
  request.object_id.clear();

  std::vector<std::string> errors;
  EXPECT_FALSE(robot_move::validateRequest(request, errors));
  ASSERT_FALSE(errors.empty());
}

TEST(TestTask, RejectsBadOffsets)
{
  auto negative = validRequest();
  negative.approach_offset = -0.1;
  std::vector<std::string> errors;
  EXPECT_FALSE(robot_move::validateRequest(negative, errors));

  auto reversed = validRequest();
  reversed.pre_grasp_offset = 0.3;
  EXPECT_FALSE(robot_move::validateRequest(reversed, errors));
}

TEST(TestTask, RejectsZeroLengthQuaternion)
{
  auto request = validRequest();
  request.pick_pose.orientation.x = 0.0;
  request.pick_pose.orientation.y = 0.0;
  request.pick_pose.orientation.z = 0.0;
  request.pick_pose.orientation.w = 0.0;

  std::vector<std::string> errors;
  EXPECT_FALSE(robot_move::validateRequest(request, errors));
}

TEST(TestTask, RejectsNonFinitePose)
{
  auto request = validRequest();
  request.place_pose.position.z = std::numeric_limits<double>::quiet_NaN();

  std::vector<std::string> errors;
  EXPECT_FALSE(robot_move::validateRequest(request, errors));
}
