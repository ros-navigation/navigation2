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

TEST(GeometryUtils, PointTransformer)
{
  // A default transform is the identity
  const nav2_util::geometry_utils::PointTransformer identity{geometry_msgs::msg::Transform()};
  const auto same = identity(1.0, -2.0, 3.0);
  EXPECT_DOUBLE_EQ(same.x, 1.0);
  EXPECT_DOUBLE_EQ(same.y, -2.0);
  EXPECT_DOUBLE_EQ(same.z, 3.0);

  // A quarter turn about z, then a translation
  geometry_msgs::msg::Transform transform;
  transform.translation.x = 10.0;
  transform.translation.y = 20.0;
  transform.translation.z = 30.0;
  transform.rotation = nav2_util::geometry_utils::orientationAroundZAxis(M_PI_2);
  const auto turned = nav2_util::geometry_utils::PointTransformer(transform)(1.0, 2.0);
  EXPECT_NEAR(turned.x, 8.0, 1e-9);
  EXPECT_NEAR(turned.y, 21.0, 1e-9);
  EXPECT_NEAR(turned.z, 30.0, 1e-9);

  // A rotation about all three axes, against tf2
  tf2::Quaternion q;
  q.setRPY(0.3, -0.7, 2.1);
  transform.rotation = tf2::toMsg(q);
  const auto actual = nav2_util::geometry_utils::PointTransformer(transform)(1.5, -2.5, 0.5);
  const auto expected =
    tf2::Transform(q, tf2::Vector3(10.0, 20.0, 30.0)) * tf2::Vector3(1.5, -2.5, 0.5);
  EXPECT_NEAR(actual.x, expected.x(), 1e-9);
  EXPECT_NEAR(actual.y, expected.y(), 1e-9);
  EXPECT_NEAR(actual.z, expected.z(), 1e-9);
}

TEST(GeometryUtils, compose)
{
  geometry_msgs::msg::Transform outer, inner;
  outer.translation.x = 1.0;
  outer.translation.z = -2.0;
  outer.rotation = nav2_util::geometry_utils::orientationAroundZAxis(0.7);
  tf2::Quaternion q;
  q.setRPY(0.3, -0.4, 1.9);
  inner.translation.y = 3.0;
  inner.rotation = tf2::toMsg(q);

  // Applying the result is the same as applying inner, then outer
  const nav2_util::geometry_utils::PointTransformer both(
    nav2_util::geometry_utils::compose(outer, inner));
  const auto first = nav2_util::geometry_utils::PointTransformer(inner)(1.5, -2.5, 0.5);
  const auto expected =
    nav2_util::geometry_utils::PointTransformer(outer)(first.x, first.y, first.z);
  const auto actual = both(1.5, -2.5, 0.5);
  EXPECT_NEAR(actual.x, expected.x, 1e-9);
  EXPECT_NEAR(actual.y, expected.y, 1e-9);
  EXPECT_NEAR(actual.z, expected.z, 1e-9);
}

TEST(GeometryUtils, angleBetween)
{
  using nav2_util::geometry_utils::angleBetween;
  using nav2_util::geometry_utils::orientationAroundZAxis;
  const auto a = orientationAroundZAxis(0.2);
  EXPECT_NEAR(angleBetween(a, a), 0.0, 1e-6);
  EXPECT_NEAR(angleBetween(a, orientationAroundZAxis(1.0)), 0.8, 1e-9);
  EXPECT_NEAR(angleBetween(orientationAroundZAxis(1.0), a), 0.8, 1e-9);

  // The short way round, across the wrap at pi
  EXPECT_NEAR(
    angleBetween(orientationAroundZAxis(3.0), orientationAroundZAxis(-3.0)),
    2.0 * M_PI - 6.0, 1e-9);

  // q and -q are the same orientation
  auto negated = a;
  negated.z = -a.z;
  negated.w = -a.w;
  EXPECT_NEAR(angleBetween(a, negated), 0.0, 1e-6);
}

TEST(GeometryUtils, slerp)
{
  using nav2_util::geometry_utils::getYaw;
  using nav2_util::geometry_utils::orientationAroundZAxis;
  using nav2_util::geometry_utils::slerp;
  const auto a = orientationAroundZAxis(0.2);
  const auto b = orientationAroundZAxis(1.0);
  EXPECT_NEAR(getYaw(slerp(a, b, 0.0)), 0.2, 1e-9);
  EXPECT_NEAR(getYaw(slerp(a, b, 0.25)), 0.4, 1e-9);
  EXPECT_NEAR(getYaw(slerp(a, b, 1.0)), 1.0, 1e-9);

  // Takes the short way round, across the wrap at pi
  const auto middle = slerp(orientationAroundZAxis(3.0), orientationAroundZAxis(-3.0), 0.5);
  EXPECT_NEAR(std::abs(getYaw(middle)), M_PI, 1e-9);
}

TEST(GeometryUtils, poseTransformConversions)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = 1.0;
  pose.position.y = -2.0;
  pose.position.z = 3.0;
  pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(0.6);

  const auto transform = nav2_util::geometry_utils::poseToTransform(pose);
  EXPECT_EQ(transform.translation.x, 1.0);
  EXPECT_EQ(transform.translation.y, -2.0);
  EXPECT_EQ(transform.translation.z, 3.0);
  EXPECT_EQ(transform.rotation, pose.orientation);
  EXPECT_EQ(nav2_util::geometry_utils::transformToPose(transform), pose);
}

TEST(GeometryUtils, composeOrientations)
{
  using nav2_util::geometry_utils::composeOrientations;
  using nav2_util::geometry_utils::orientationAroundZAxis;
  const auto sum = composeOrientations(orientationAroundZAxis(0.5), orientationAroundZAxis(0.3));
  EXPECT_NEAR(nav2_util::geometry_utils::getYaw(sum), 0.8, 1e-9);

  // The result is unit length even if an input is not
  auto scaled = orientationAroundZAxis(0.5);
  scaled.z *= 2.0;
  scaled.w *= 2.0;
  const auto unit = composeOrientations(scaled, orientationAroundZAxis(0.0));
  EXPECT_NEAR(unit.z * unit.z + unit.w * unit.w, 1.0, 1e-9);
}

TEST(GeometryUtils, orientationFromRPY)
{
  const auto yaw_only = nav2_util::geometry_utils::orientationFromRPY(0.0, 0.0, 0.8);
  EXPECT_NEAR(nav2_util::geometry_utils::getYaw(yaw_only), 0.8, 1e-9);

  // A quarter turn of roll about x takes +y to +z
  geometry_msgs::msg::Transform transform;
  transform.rotation = nav2_util::geometry_utils::orientationFromRPY(M_PI_2, 0.0, 0.0);
  const auto point = nav2_util::geometry_utils::PointTransformer(transform)(0.0, 1.0);
  EXPECT_NEAR(point.y, 0.0, 1e-9);
  EXPECT_NEAR(point.z, 1.0, 1e-9);
}
