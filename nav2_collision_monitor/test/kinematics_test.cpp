// Copyright (c) 2022 Samsung R&D Institute Russia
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

#include <gtest/gtest.h>

#include <math.h>
#include <cmath>
#include <chrono>
#include <limits>

#include "rclcpp/utilities.hpp"

#include "nav2_collision_monitor/types.hpp"
#include "nav2_collision_monitor/kinematics.hpp"

using namespace std::chrono_literals;

static constexpr double EPSILON = std::numeric_limits<float>::epsilon();

TEST(KinematicsTest, testProjectState)
{
  //     Y                                Y
  //     ^                                ^
  //     '                                '
  //     '                        ==>     '   *
  //     '     * <- robot's nose       2.0'   o <- moved robot
  //  1.0'   o <- robot's back            '
  //     ..........>X                     ..........>X
  //         2.0                              2.0

  // Initial pose of robot
  nav2_collision_monitor::Pose pose{2.0, 1.0, M_PI / 4.0};
  // Initial velocity of robot
  nav2_collision_monitor::Velocity vel{0.0, 1.0, M_PI / 4.0};
  const double dt = 1.0;

  // Moving robot and rotating velocity
  nav2_collision_monitor::projectState(dt, pose, vel);

  // Check pose of moved and rotated robot
  EXPECT_NEAR(pose.x, 2.0, EPSILON);
  EXPECT_NEAR(pose.y, 2.0, EPSILON);
  EXPECT_NEAR(pose.theta, M_PI / 2, EPSILON);

  // Check rotated velocity
  // Rotated velocity angle is an initial velocity angle + rotation
  const double rotated_vel_angle = M_PI / 2.0 + M_PI / 4.0;
  EXPECT_NEAR(vel.x, std::cos(rotated_vel_angle), EPSILON);
  EXPECT_NEAR(vel.y, std::sin(rotated_vel_angle), EPSILON);
  EXPECT_NEAR(vel.tw, M_PI / 4.0, EPSILON);  // should be the same
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);

  rclcpp::init(0, nullptr);

  int result = RUN_ALL_TESTS();

  rclcpp::shutdown();

  return result;
}
