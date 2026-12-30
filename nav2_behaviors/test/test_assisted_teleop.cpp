// Copyright (c) 2026 Clutterbot
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <cmath>

#include "gtest/gtest.h"
#include "nav2_behaviors/plugins/assisted_teleop.hpp"
#include "nav2_util/geometry_utils.hpp"

class AssistedTeleopShim : public nav2_behaviors::AssistedTeleop
{
public:
  using nav2_behaviors::AssistedTeleop::projectPose;
  using nav2_behaviors::AssistedTeleop::getTeleopSnapshot;
  using nav2_behaviors::AssistedTeleop::preemptTeleopCallback;
  using nav2_behaviors::AssistedTeleop::teleop_command_timeout_;
  using nav2_behaviors::AssistedTeleop::received_first_command_;
  using nav2_behaviors::AssistedTeleop::teleop_twist_;
};

TEST(AssistedTeleopTest, teleopCommandStaleDisabled)
{
  AssistedTeleopShim behavior;
  behavior.teleop_command_timeout_ = 0.0;
  behavior.received_first_command_ = true;
  behavior.teleop_twist_.header.stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);

  // A non-positive timeout disables the check no matter how old the command is
  EXPECT_FALSE(behavior.getTeleopSnapshot(rclcpp::Time(1000, 0, RCL_ROS_TIME)).stale);
  behavior.teleop_command_timeout_ = -1.0;
  EXPECT_FALSE(behavior.getTeleopSnapshot(rclcpp::Time(1000, 0, RCL_ROS_TIME)).stale);
}

TEST(AssistedTeleopTest, teleopCommandStaleBeforeFirstCommand)
{
  AssistedTeleopShim behavior;
  behavior.teleop_command_timeout_ = 0.25;
  behavior.received_first_command_ = false;
  behavior.teleop_twist_.header.stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);

  // Nothing received yet for this goal: never stale, the operator may not have started
  EXPECT_FALSE(behavior.getTeleopSnapshot(rclcpp::Time(1000, 0, RCL_ROS_TIME)).stale);
}

TEST(AssistedTeleopTest, teleopCommandStaleWithinAndPastTimeout)
{
  AssistedTeleopShim behavior;
  behavior.teleop_command_timeout_ = 0.25;
  behavior.received_first_command_ = true;
  behavior.teleop_twist_.header.stamp = rclcpp::Time(100, 0, RCL_ROS_TIME);

  EXPECT_FALSE(behavior.getTeleopSnapshot(rclcpp::Time(100, 0, RCL_ROS_TIME)).stale);
  EXPECT_FALSE(behavior.getTeleopSnapshot(rclcpp::Time(100, 200000000, RCL_ROS_TIME)).stale);
  EXPECT_TRUE(behavior.getTeleopSnapshot(rclcpp::Time(100, 300000000, RCL_ROS_TIME)).stale);
  EXPECT_TRUE(behavior.getTeleopSnapshot(rclcpp::Time(105, 0, RCL_ROS_TIME)).stale);
}

TEST(AssistedTeleopTest, commandSnapshotSurvivesActionCompletion)
{
  AssistedTeleopShim behavior;
  behavior.teleop_command_timeout_ = 0.25;
  behavior.received_first_command_ = true;
  behavior.teleop_twist_.header.stamp = rclcpp::Time(100, 0, RCL_ROS_TIME);
  behavior.teleop_twist_.twist.linear.x = 0.5;
  behavior.preemptTeleopCallback(std::make_shared<std_msgs::msg::Empty>());

  const rclcpp::Time now(101, 0, RCL_ROS_TIME);
  const auto snapshot = behavior.getTeleopSnapshot(now);
  behavior.onActionCompletion(nullptr);
  const auto reset = behavior.getTeleopSnapshot(now);

  EXPECT_DOUBLE_EQ(snapshot.command.twist.linear.x, 0.5);
  EXPECT_TRUE(snapshot.preempt);
  EXPECT_TRUE(snapshot.stale);
  EXPECT_DOUBLE_EQ(reset.command.twist.linear.x, 0.0);
  EXPECT_FALSE(reset.preempt);
  EXPECT_FALSE(reset.stale);
}

TEST(AssistedTeleopTest, projectPoseDiffDrive)
{
  AssistedTeleopShim behavior;

  geometry_msgs::msg::Pose pose;
  pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(M_PI_4);

  geometry_msgs::msg::Twist twist;
  twist.linear.x = 1.0;

  auto projected = behavior.projectPose(pose, twist, 1.0);

  EXPECT_NEAR(projected.position.x, M_SQRT1_2, 1e-9);
  EXPECT_NEAR(projected.position.y, M_SQRT1_2, 1e-9);
}

TEST(AssistedTeleopTest, projectPoseHolonomic)
{
  AssistedTeleopShim behavior;

  geometry_msgs::msg::Pose pose;
  pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(M_PI_4);

  // Distinct magnitudes, so a formula that swaps the two axes cannot pass.
  geometry_msgs::msg::Twist twist;
  twist.linear.x = 1.0;
  twist.linear.y = 2.0;

  auto projected = behavior.projectPose(pose, twist, 1.0);

  EXPECT_NEAR(projected.position.x, -M_SQRT1_2, 1e-9);
  EXPECT_NEAR(projected.position.y, 3.0 * M_SQRT1_2, 1e-9);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
