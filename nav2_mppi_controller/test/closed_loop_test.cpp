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
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_mppi_controller/optimizer.hpp"
#include "nav2_mppi_controller/tools/parameters_handler.hpp"
#include "nav2_mppi_controller/tools/utils.hpp"
#include "nav2_ros_common/transform_manager.hpp"
#include "nav2_util/geometry_utils.hpp"

// Drives a simulated robot with the optimizer, along a straight path with an obstacle on it

struct AccelerationLimits
{
  double ax_max, ax_min, az_max;
};

constexpr double kDt = 0.1;
constexpr double kGoalX = 8.0;

geometry_msgs::msg::PoseStamped makePose(double x, double y, double yaw)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(yaw);
  return pose;
}

// The robot is 1.5 m x 1.1 m. The obstacle reaches 0.6 m into its track, so it must steer around.
std::shared_ptr<nav2_costmap_2d::Costmap2DROS> makeCostmap()
{
  const auto options = rclcpp::NodeOptions().parameter_overrides(
    {{"footprint", "[[0.75, 0.55], [0.75, -0.55], [-0.75, -0.55], [-0.75, 0.55]]"},
      {"plugins", std::vector<std::string>{}}});
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>(options);
  costmap_ros->on_configure(rclcpp_lifecycle::State{});

  auto * costmap = costmap_ros->getCostmap();
  costmap->resizeMap(260, 120, 0.05, -2.5, -3.0);
  constexpr double inscribed_radius = 0.55;
  for (unsigned int i = 0; i != costmap->getSizeInCellsX(); i++) {
    for (unsigned int j = 0; j != costmap->getSizeInCellsY(); j++) {
      double x, y;
      costmap->mapToWorld(i, j, x, y);
      const double distance = std::hypot(
        std::max({3.5 - x, x - 4.5, 0.0}), std::max({-0.05 - y, y - 1.5, 0.0}));
      unsigned char cost = nav2_costmap_2d::FREE_SPACE;
      if (distance == 0.0) {
        cost = nav2_costmap_2d::LETHAL_OBSTACLE;
      } else if (distance <= inscribed_radius) {
        cost = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
      } else if (distance < 1.5) {
        cost = static_cast<unsigned char>(252.0 * std::exp(-3.0 * (distance - inscribed_radius)));
      }
      costmap->setCost(i, j, cost);
    }
  }
  return costmap_ros;
}

// Whether the robot reaches the goal in 30 s. The robot follows commands within the same
// acceleration limits. All parameters that are not set here have their default value.
bool reachesGoal(const AccelerationLimits & limits, double ax_std)
{
  std::string name = "FollowPath";
  const auto options = rclcpp::NodeOptions().parameter_overrides(
    {{"controller_frequency", 1.0 / kDt},
      {name + ".model_dt", kDt},
      {name + ".time_steps", 50},
      {name + ".vx_min", -0.5},
      {name + ".ax_max", limits.ax_max},
      {name + ".ax_min", limits.ax_min},
      {name + ".az_max", limits.az_max},
      {name + ".ax_std", ax_std},
      {name + ".diff_drive.plugin", "mppi::DiffDriveMotionModel"},
      {name + ".CostCritic.consider_footprint", true},
      {name + ".critics", std::vector<std::string>{
          "ConstraintCritic", "CostCritic", "GoalCritic", "GoalAngleCritic", "PathAlignCritic",
          "PathFollowCritic", "PathAngleCritic"}}});
  auto node = std::make_shared<nav2::LifecycleNode>("controller", options);
  auto costmap_ros = makeCostmap();
  mppi::ParametersHandler param_handler(node, name);
  auto transform_manager = nav2::create_transform_manager(node);
  mppi::Optimizer optimizer;
  optimizer.initialize(node, name, costmap_ros, transform_manager, &param_handler);

  const auto goal = makePose(kGoalX, 0.0, 0.0);
  double x = 0.0, y = 0.0, yaw = 0.0;
  geometry_msgs::msg::Twist speed;
  bool reached = false;
  for (int step = 0; step != 300 && !reached; step++) {
    nav_msgs::msg::Path path;
    for (int i = std::max(0, static_cast<int>(std::lround(x / 0.05))); i <= 160; i++) {
      path.poses.push_back(makePose(i * 0.05, 0.0, 0.0));
    }
    geometry_msgs::msg::Twist cmd;
    try {
      cmd = std::get<0>(
        optimizer.evalControl(makePose(x, y, yaw), speed, path, goal.pose, nullptr)).twist;
    } catch (const nav2_core::NoValidControl &) {
      // Stop, as the controller server does
    }

    speed.linear.x = mppi::utils::clampVelocityByAccel(
      speed.linear.x, cmd.linear.x, limits.ax_min * kDt, limits.ax_max * kDt);
    speed.angular.z = mppi::utils::clampVelocityByAccel(
      speed.angular.z, cmd.angular.z, -limits.az_max * kDt, limits.az_max * kDt);
    x += speed.linear.x * kDt * std::cos(yaw);
    y += speed.linear.x * kDt * std::sin(yaw);
    yaw += speed.angular.z * kDt;
    reached = std::hypot(kGoalX - x, y) < 0.3;
  }
  optimizer.shutdown();
  return reached;
}

TEST(ClosedLoopTest, DrivesAroundObstacleWithLowAccelerationLimits)
{
  const AccelerationLimits low_limits{0.25, -0.5, 1.2};

  // Noise on the velocity: the samples are slower than the plan, and the robot gets stuck in front
  // of the obstacle. This is why ax_std exists. If it no longer gets stuck, drop this check.
  EXPECT_FALSE(reachesGoal(low_limits, 0.0));

  // Noise on the acceleration
  EXPECT_TRUE(reachesGoal(low_limits, 0.125));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);

  rclcpp::init(0, nullptr);

  int result = RUN_ALL_TESTS();

  rclcpp::shutdown();

  return result;
}
