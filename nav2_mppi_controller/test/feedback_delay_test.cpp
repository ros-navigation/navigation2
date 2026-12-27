// Copyright (c) 2026 Dexory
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

#include <algorithm>
#include <cmath>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_mppi_controller/optimizer.hpp"
#include "nav2_mppi_controller/tools/parameters_handler.hpp"
#include "nav2_mppi_controller/tools/utils.hpp"
#include "nav2_ros_common/transform_manager.hpp"
#include "nav2_util/geometry_utils.hpp"

// Drives a simulated robot with the optimizer on an empty straight path, from standstill. The robot
// follows the commands with an acceleration of 0.25 m/s^2, and its speed is measured 0.3 s late.

constexpr double kDt = 0.1;
constexpr int kDelaySteps = 3;
constexpr double kAxMax = 0.25;
constexpr double kAxMin = -0.25;

geometry_msgs::msg::PoseStamped makePose(double x, double y, double yaw)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(yaw);
  return pose;
}

// Time (s) until the robot drives at 0.45 m/s. All parameters that are not set here have their
// default value, except for the critics, which are the ones of the example in the README.
double timeToSpeedUp(double feedback_delay)
{
  std::string name = "FollowPath";
  const auto options = rclcpp::NodeOptions().parameter_overrides(
    {{"controller_frequency", 1.0 / kDt},
      {name + ".model_dt", kDt},
      {name + ".time_steps", 50},
      {name + ".ax_max", kAxMax},
      {name + ".ax_min", kAxMin},
      {name + ".feedback_delay", feedback_delay},
      {name + ".diff_drive.plugin", "mppi::DiffDriveMotionModel"},
      {name + ".critics", std::vector<std::string>{
          "ConstraintCritic", "CostCritic", "GoalCritic", "GoalAngleCritic", "PathAlignCritic",
          "PathFollowCritic", "PathAngleCritic", "PreferForwardCritic"}}});
  auto node = std::make_shared<nav2::LifecycleNode>("controller", options);
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>(
    rclcpp::NodeOptions().parameter_overrides({{"plugins", std::vector<std::string>{}}}));
  costmap_ros->on_configure(rclcpp_lifecycle::State{});
  costmap_ros->getCostmap()->resizeMap(240, 100, 0.05, -1.0, -2.5);
  mppi::ParametersHandler param_handler(node, name);
  auto transform_manager = nav2::create_transform_manager(node);
  mppi::Optimizer optimizer;
  optimizer.initialize(node, name, costmap_ros, transform_manager, &param_handler);

  constexpr int path_points = 200;
  const auto goal = makePose(path_points * 0.05, 0.0, 0.0);
  double x = 0.0, y = 0.0, yaw = 0.0;
  geometry_msgs::msg::Twist speed;
  std::deque<geometry_msgs::msg::Twist> measured(kDelaySteps);
  int step = 0;
  for (; step != 100 && speed.linear.x < 0.45; step++) {
    nav_msgs::msg::Path path;
    for (int i = std::max(0, static_cast<int>(std::lround(x / 0.05))); i <= path_points; i++) {
      path.poses.push_back(makePose(i * 0.05, 0.0, 0.0));
    }
    const auto cmd = std::get<0>(
      optimizer.evalControl(
        makePose(x, y, yaw), measured.front(), path, goal.pose, nullptr)).twist;

    speed.linear.x = mppi::utils::clampVelocityByAccel(
      speed.linear.x, cmd.linear.x, kAxMin * kDt, kAxMax * kDt);
    speed.angular.z = cmd.angular.z;
    measured.push_back(speed);
    measured.pop_front();
    x += speed.linear.x * kDt * std::cos(yaw);
    y += speed.linear.x * kDt * std::sin(yaw);
    yaw += speed.angular.z * kDt;
  }
  optimizer.shutdown();
  return step * kDt;
}

TEST(FeedbackDelayTest, SpeedsUpWithLowAccelerationLimits)
{
  // The limit allows 0.45 / 0.25 = 1.8 s
  EXPECT_LT(timeToSpeedUp(0.3), 2.1);

  // Without feedback_delay, a command is at most two steps of 0.1 s above the speed of 0.3 s ago.
  // So the robot speeds up with 2/3 of the limit. If this is no longer the case, drop this check.
  EXPECT_GT(timeToSpeedUp(0.0), 2.4);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);

  rclcpp::init(0, nullptr);

  int result = RUN_ALL_TESTS();

  rclcpp::shutdown();

  return result;
}
