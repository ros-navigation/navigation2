// Copyright (c) 2018 Intel Corporation
// Copyright (c) 2020 Sarthak Mittal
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

#include "nav2_util/geometry_utils.hpp"
#include "tf2/utils.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "nav_msgs/msg/path.hpp"
#include "gtest/gtest.h"

using nav2_util::geometry_utils::euclidean_distance;
using nav2_util::geometry_utils::calculate_path_length;
using nav2_util::geometry_utils::find_next_matching_goal_in_waypoint_statuses;

TEST(GeometryUtils, euclidean_distance_point_3d)
{
  geometry_msgs::msg::Point point1;
  point1.x = 3.0;
  point1.y = 2.0;
  point1.z = 1.0;

  geometry_msgs::msg::Point point2;
  point2.x = 1.0;
  point2.y = 2.0;
  point2.z = 3.0;

  ASSERT_NEAR(euclidean_distance(point1, point2, true), 2.82843, 1e-5);
}

TEST(GeometryUtils, euclidean_distance_point_2d)
{
  geometry_msgs::msg::Point point1;
  point1.x = 3.0;
  point1.y = 2.0;
  point1.z = 1.0;

  geometry_msgs::msg::Point point2;
  point2.x = 1.0;
  point2.y = 2.0;
  point2.z = 3.0;

  ASSERT_NEAR(euclidean_distance(point1, point2), 2.0, 1e-5);
}

TEST(GeometryUtils, euclidean_distance_pose_3d)
{
  geometry_msgs::msg::Pose pose1;
  pose1.position.x = 7.0;
  pose1.position.y = 4.0;
  pose1.position.z = 3.0;

  geometry_msgs::msg::Pose pose2;
  pose2.position.x = 17.0;
  pose2.position.y = 6.0;
  pose2.position.z = 2.0;

  ASSERT_NEAR(euclidean_distance(pose1, pose2, true), 10.24695, 1e-5);
}

TEST(GeometryUtils, euclidean_distance_pose_2d)
{
  geometry_msgs::msg::Pose pose1;
  pose1.position.x = 7.0;
  pose1.position.y = 4.0;
  pose1.position.z = 3.0;

  geometry_msgs::msg::Pose pose2;
  pose2.position.x = 17.0;
  pose2.position.y = 6.0;
  pose2.position.z = 2.0;

  ASSERT_NEAR(euclidean_distance(pose1, pose2), 10.19804, 1e-5);
}

TEST(GeometryUtils, calculate_path_length)
{
  nav_msgs::msg::Path straight_line_path;
  size_t nb_path_points = 10;
  float distance_between_poses = 2.0;
  float current_x_loc = 0.0;

  for (size_t i = 0; i < nb_path_points; ++i) {
    geometry_msgs::msg::PoseStamped pose_stamped_msg;
    pose_stamped_msg.pose.position.x = current_x_loc;

    straight_line_path.poses.push_back(pose_stamped_msg);

    current_x_loc += distance_between_poses;
  }

  ASSERT_NEAR(
    calculate_path_length(straight_line_path),
    (nb_path_points - 1) * distance_between_poses, 1e-5);

  ASSERT_NEAR(
    calculate_path_length(straight_line_path, straight_line_path.poses.size()),
    0.0, 1e-5);

  nav_msgs::msg::Path circle_path;
  float polar_distance = 2.0;
  uint32_t current_polar_angle_deg = 0;
  constexpr float pi = 3.14159265358979;

  while (current_polar_angle_deg != 360) {
    float x_loc = polar_distance * std::cos(current_polar_angle_deg * (pi / 180.0));
    float y_loc = polar_distance * std::sin(current_polar_angle_deg * (pi / 180.0));

    geometry_msgs::msg::PoseStamped pose_stamped_msg;
    pose_stamped_msg.pose.position.x = x_loc;
    pose_stamped_msg.pose.position.y = y_loc;

    circle_path.poses.push_back(pose_stamped_msg);

    current_polar_angle_deg += 1;
  }

  ASSERT_NEAR(
    calculate_path_length(circle_path),
    2 * pi * polar_distance, 1e-1);
}

TEST(GeometryUtils, find_next_matching_goal_in_waypoint_statuses)
{
  size_t nb_waypoints = 10;
  float distance_between_waypoints = 2.0;

  std::vector<nav2_msgs::msg::WaypointStatus> waypoint_statuses(nb_waypoints);
  for (size_t i = 0; i < nb_waypoints; ++i) {
    waypoint_statuses[i].waypoint_index = i;
    waypoint_statuses[i].waypoint_pose.pose.position.x = distance_between_waypoints * i;
  }

  // match success
  size_t matching_index = nb_waypoints / 2;
  ASSERT_EQ(
    find_next_matching_goal_in_waypoint_statuses(
      waypoint_statuses,
      waypoint_statuses[matching_index].waypoint_pose), matching_index);

  // match failed due to mismatch of pose
  geometry_msgs::msg::PoseStamped fake_pose;
  fake_pose.pose.position.x = -1.0;
  ASSERT_EQ(find_next_matching_goal_in_waypoint_statuses(waypoint_statuses, fake_pose), -1);

  // match failed due to waypoint_status is not PENDING
  waypoint_statuses[matching_index].waypoint_status = nav2_msgs::msg::WaypointStatus::COMPLETED;
  ASSERT_EQ(
    find_next_matching_goal_in_waypoint_statuses(
      waypoint_statuses,
      waypoint_statuses[matching_index].waypoint_pose), -1);
}

TEST(GeometryUtils, cross_product_2d_basic)
{
  geometry_msgs::msg::Point point;
  point.x = 1.0;
  point.y = 2.0;

  geometry_msgs::msg::Pose start;
  start.position.x = 0.0;
  start.position.y = 0.0;

  geometry_msgs::msg::Pose end;
  end.position.x = 2.0;
  end.position.y = 0.0;

  // The vector from start to end is (2,0)
  // The vector from start to point is (1,2)
  // Cross product: (2*2) - (0*1) = 4
  double result = nav2_util::geometry_utils::cross_product_2d(point, start, end);
  EXPECT_NEAR(result, 4.0, 1e-6);

  // Now test a point below the segment
  point.x = 1.0;
  point.y = -2.0;
  // Cross product: (2*-2) - (0*1) = -4
  result = nav2_util::geometry_utils::cross_product_2d(point, start, end);
  EXPECT_NEAR(result, -4.0, 1e-6);

  // Point on the segment
  point.x = 1.0;
  point.y = 0.0;
  // Cross product: (2*0) - (0*1) = 0
  result = nav2_util::geometry_utils::cross_product_2d(point, start, end);
  EXPECT_NEAR(result, 0.0, 1e-6);
}

TEST(GeometryUtils, getYawMatchesTf2)
{
  // Includes non-unit quaternions and both pitched straight up and down
  const std::vector<double> values{-1.3, -std::sqrt(0.5), -0.2, 0.0, 0.4, std::sqrt(0.5), 1.0};
  for (const double x : values) {
    for (const double y : values) {
      for (const double z : values) {
        for (const double w : values) {
          geometry_msgs::msg::Quaternion q;
          q.x = x;
          q.y = y;
          q.z = z;
          q.w = w;
          EXPECT_NEAR(nav2_util::geometry_utils::getYaw(q), tf2::getYaw(q), 1e-9)
            << x << " " << y << " " << z << " " << w;
        }
      }
    }
  }
}

TEST(GeometryUtils, orientationAroundZAxis)
{
  for (const double yaw : {0.0, 0.5, -2.0, 3.0}) {
    const auto q = nav2_util::geometry_utils::orientationAroundZAxis(yaw);
    EXPECT_NEAR(q.x, 0.0, 1e-9);
    EXPECT_NEAR(q.y, 0.0, 1e-9);
    EXPECT_NEAR(q.z, std::sin(yaw / 2.0), 1e-9);
    EXPECT_NEAR(q.w, std::cos(yaw / 2.0), 1e-9);
    EXPECT_NEAR(nav2_util::geometry_utils::getYaw(q), yaw, 1e-9);
  }
}
