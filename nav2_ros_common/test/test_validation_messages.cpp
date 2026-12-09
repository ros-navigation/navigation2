// Copyright (c) 2024 GoesM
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

#include <cmath>
#include <limits>

#include "geographic_msgs/msg/geo_pose.hpp"
#include "nav2_ros_common/validate_messages.hpp"
#include "sensor_msgs/msg/range.hpp"

TEST(ValidateMessagesTest, DoubleValueCheck) {
  // Test valid double value
  EXPECT_TRUE(nav2::validateMsg(3.14));
  // Test invalid double value (infinity)
  EXPECT_FALSE(nav2::validateMsg(std::numeric_limits<double>::infinity()));
  // Test invalid double value (NaN)
  EXPECT_FALSE(nav2::validateMsg(std::numeric_limits<double>::quiet_NaN()));
}

TEST(ValidateMessagesTest, DoubleValueInfValidCheck)
{
  EXPECT_TRUE(nav2::validateMsgInfValid(3.14));
  EXPECT_TRUE(nav2::validateMsgInfValid(-3.14));
  EXPECT_TRUE(nav2::validateMsgInfValid(0.0));
  EXPECT_TRUE(nav2::validateMsgInfValid(std::numeric_limits<double>::max()));
  EXPECT_TRUE(nav2::validateMsgInfValid(std::numeric_limits<double>::lowest()));
  EXPECT_TRUE(nav2::validateMsgInfValid(std::numeric_limits<double>::infinity()));
  EXPECT_FALSE(nav2::validateMsgInfValid(-std::numeric_limits<double>::infinity()));
  EXPECT_FALSE(nav2::validateMsgInfValid(std::numeric_limits<double>::quiet_NaN()));
}

TEST(ValidateMessagesTest, TimeStampCheck)
{
  // Test valid time stamp
  builtin_interfaces::msg::Time valid_time_stamp;
  valid_time_stamp.sec = 123;
  valid_time_stamp.nanosec = 456789;
  EXPECT_TRUE(nav2::validateMsg(valid_time_stamp));
  // Test invalid time stamp (nanosec out of range)
  builtin_interfaces::msg::Time invalid_time_stamp;
  invalid_time_stamp.sec = 123;
  invalid_time_stamp.nanosec = 1e9;   // 1 second = 1e9 nanoseconds
  EXPECT_FALSE(nav2::validateMsg(invalid_time_stamp));
}

TEST(ValidateMessagesTest, HeaderCheck)
{
  // Test valid header with non-empty frame_id
  std_msgs::msg::Header valid_header;
  valid_header.stamp.sec = 123;
  valid_header.stamp.nanosec = 456789;
  valid_header.frame_id = "map";
  EXPECT_TRUE(nav2::validateMsg(valid_header));
  // Test invalid header with empty frame_id
  std_msgs::msg::Header invalid_header;
  invalid_header.stamp.sec = 123;
  invalid_header.stamp.nanosec = 456789;
  invalid_header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid_header));
  invalid_header.stamp.sec = 123;
  invalid_header.stamp.nanosec = 1e9;
  invalid_header.frame_id = "map";
  EXPECT_FALSE(nav2::validateMsg(invalid_header));
}

TEST(ValidateMessagesTest, PointCheck)
{
  // Test valid Point message
  geometry_msgs::msg::Point valid_point;
  valid_point.x = 1.0;
  valid_point.y = 2.0;
  valid_point.z = 3.0;
  EXPECT_TRUE(nav2::validateMsg(valid_point));
  // Test invalid Point message with NaN value
  geometry_msgs::msg::Point invalid_point;
  invalid_point.x = 1.0;
  invalid_point.y = std::numeric_limits<double>::quiet_NaN();
  invalid_point.z = 3.0;
  EXPECT_FALSE(nav2::validateMsg(invalid_point));
  // Test invalid Point message with NaN value
  invalid_point.x = std::numeric_limits<double>::quiet_NaN();
  invalid_point.y = 2.0;
  invalid_point.z = 3.0;
  EXPECT_FALSE(nav2::validateMsg(invalid_point));
  // Test invalid Point message with NaN value
  invalid_point.x = 1.0;
  invalid_point.y = 2.0;
  invalid_point.z = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid_point));
}

TEST(ValidateMessagesTest, QuaternionCheck)
{
  // Test valid Quaternion message
  geometry_msgs::msg::Quaternion valid_quaternion;
  valid_quaternion.x = 0.0;
  valid_quaternion.y = 0.0;
  valid_quaternion.z = 0.0;
  valid_quaternion.w = 1.0;
  EXPECT_TRUE(nav2::validateMsg(valid_quaternion));
  // Test invalid Quaternion message with invalid magnitude
  geometry_msgs::msg::Quaternion invalid_quaternion;
  invalid_quaternion.x = 0.1;
  invalid_quaternion.y = 0.2;
  invalid_quaternion.z = 0.3;
  invalid_quaternion.w = 0.5;   // Invalid magnitude (should be 1.0)
  EXPECT_FALSE(nav2::validateMsg(invalid_quaternion));

  // One NaN value
  invalid_quaternion.x = 0.0;
  invalid_quaternion.y = std::numeric_limits<double>::quiet_NaN();
  invalid_quaternion.z = 0.0;
  invalid_quaternion.w = 1.0;
  EXPECT_FALSE(nav2::validateMsg(invalid_quaternion));
  invalid_quaternion.x = std::numeric_limits<double>::quiet_NaN();
  invalid_quaternion.y = 0.0;
  invalid_quaternion.z = 0.0;
  invalid_quaternion.w = 1.0;
  EXPECT_FALSE(nav2::validateMsg(invalid_quaternion));
  invalid_quaternion.x = 0.0;
  invalid_quaternion.y = 0.0;
  invalid_quaternion.z = std::numeric_limits<double>::quiet_NaN();
  invalid_quaternion.w = 1.0;
  EXPECT_FALSE(nav2::validateMsg(invalid_quaternion));
  invalid_quaternion.x = 0.0;
  invalid_quaternion.y = 0.0;
  invalid_quaternion.z = 1.0;
  invalid_quaternion.w = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid_quaternion));
}

TEST(ValidateMessagesTest, PoseCheck)
{
  // Test valid Pose message
  geometry_msgs::msg::Pose valid_pose;
  valid_pose.position.x = 1.0;
  valid_pose.position.y = 2.0;
  valid_pose.position.z = 3.0;
  valid_pose.orientation.x = 1.0;
  valid_pose.orientation.y = 0.0;
  valid_pose.orientation.z = 0.0;
  valid_pose.orientation.w = 0.0;
  EXPECT_TRUE(nav2::validateMsg(valid_pose));
  // Test invalid Pose message with invalid position
  geometry_msgs::msg::Pose invalid_pose;
  invalid_pose.position.x = 1.0;
  invalid_pose.position.y = std::numeric_limits<double>::quiet_NaN();
  invalid_pose.position.z = 3.0;
  invalid_pose.orientation.x = 1.0;
  invalid_pose.orientation.y = 0.0;
  invalid_pose.orientation.z = 0.0;
  invalid_pose.orientation.w = 0.0;
  EXPECT_FALSE(nav2::validateMsg(invalid_pose));
  // Test invalid Pose message with invalid orientation
  invalid_pose.position.x = 1.0;
  invalid_pose.position.y = 2.0;
  invalid_pose.position.z = 3.0;
  invalid_pose.orientation.x = 0.1;
  invalid_pose.orientation.y = 0.2;
  invalid_pose.orientation.z = 0.3;
  invalid_pose.orientation.w = 0.4;
  EXPECT_FALSE(nav2::validateMsg(invalid_pose));
}


TEST(ValidateMessagesTest, MapMetaDataCheck) {
  // Test valid MapMetaData message
  nav_msgs::msg::MapMetaData valid_map_meta_data;
  valid_map_meta_data.resolution = 0.05;
  valid_map_meta_data.width = 100;
  valid_map_meta_data.height = 100;
  geometry_msgs::msg::Pose valid_origin;
  valid_origin.position.x = 0.0;
  valid_origin.position.y = 0.0;
  valid_origin.position.z = 0.0;
  valid_origin.orientation.x = 0.0;
  valid_origin.orientation.y = 0.0;
  valid_origin.orientation.z = 0.0;
  valid_origin.orientation.w = 1.0;
  valid_map_meta_data.origin = valid_origin;
  EXPECT_TRUE(nav2::validateMsg(valid_map_meta_data));

  // Test invalid origin message
  nav_msgs::msg::MapMetaData invalid_map_meta_data;
  invalid_map_meta_data.resolution = 100.0;
  invalid_map_meta_data.width = 100;
  invalid_map_meta_data.height = 100;
  geometry_msgs::msg::Pose invalid_origin;
  invalid_origin.position.x = 0.0;
  invalid_origin.position.y = 0.0;
  invalid_origin.position.z = 0.0;
  invalid_origin.orientation.x = 0.0;
  invalid_origin.orientation.y = 0.0;
  invalid_origin.orientation.z = 1.0;
  invalid_origin.orientation.w = 1.0;
  invalid_map_meta_data.origin = invalid_origin;
  EXPECT_FALSE(nav2::validateMsg(invalid_map_meta_data));

  // Test invalid resolution message
  invalid_map_meta_data.resolution = std::numeric_limits<double>::quiet_NaN();
  invalid_map_meta_data.width = 100;
  invalid_map_meta_data.height = 100;
  invalid_map_meta_data.origin = valid_origin;
  EXPECT_FALSE(nav2::validateMsg(invalid_map_meta_data));

  // Test invalid resolution message (infinity)
  invalid_map_meta_data.resolution = std::numeric_limits<double>::infinity();
  invalid_map_meta_data.width = 100;
  invalid_map_meta_data.height = 100;
  invalid_map_meta_data.origin = valid_origin;
  EXPECT_FALSE(nav2::validateMsg(invalid_map_meta_data));

  // Test invalid resolution message (too small)
  invalid_map_meta_data.resolution = 1e-7;
  invalid_map_meta_data.width = 100;
  invalid_map_meta_data.height = 100;
  invalid_map_meta_data.origin = valid_origin;
  EXPECT_FALSE(nav2::validateMsg(invalid_map_meta_data));

  // Test borderline resolution message (minimum accepted)
  valid_map_meta_data.resolution = std::nextafterf(
    1e-6f, std::numeric_limits<float>::infinity());
  EXPECT_TRUE(nav2::validateMsg(valid_map_meta_data));

  // Test invalid MapMetaData message with zero width
  invalid_map_meta_data.resolution = 0.05;
  invalid_map_meta_data.width = 0;
  invalid_map_meta_data.height = 100;
  invalid_map_meta_data.origin = valid_origin;
  EXPECT_FALSE(nav2::validateMsg(invalid_map_meta_data));
}

TEST(ValidateMessagesTest, OccupancyGridCheck) {
  // Test valid OccupancyGrid message
  nav_msgs::msg::OccupancyGrid valid_occupancy_grid;
  valid_occupancy_grid.header.frame_id = "map";
  valid_occupancy_grid.info.resolution = 0.05;
  valid_occupancy_grid.info.width = 100;
  valid_occupancy_grid.info.height = 100;
  geometry_msgs::msg::Pose valid_origin;
  valid_origin.position.x = 0.0;
  valid_origin.position.y = 0.0;
  valid_origin.position.z = 0.0;
  valid_origin.orientation.x = 0.0;
  valid_origin.orientation.y = 0.0;
  valid_origin.orientation.z = 0.0;
  valid_origin.orientation.w = 1.0;
  valid_occupancy_grid.info.origin = valid_origin;
  std::vector<int8_t> data(100 * 100, 0);   // Initialize with zeros
  valid_occupancy_grid.data = data;
  EXPECT_TRUE(nav2::validateMsg(valid_occupancy_grid));

  // Test borderline resolution message
  valid_occupancy_grid.info.resolution = std::nextafterf(
    1e-6f, std::numeric_limits<float>::infinity());
  EXPECT_TRUE(nav2::validateMsg(valid_occupancy_grid));

  // Test invalid resolution message (too small)
  nav_msgs::msg::OccupancyGrid invalid_resolution_occupancy_grid = valid_occupancy_grid;
  invalid_resolution_occupancy_grid.info.resolution = 1e-7;
  EXPECT_FALSE(nav2::validateMsg(invalid_resolution_occupancy_grid));

  // Test invalid resolution message (infinity)
  invalid_resolution_occupancy_grid = valid_occupancy_grid;
  invalid_resolution_occupancy_grid.info.resolution = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid_resolution_occupancy_grid));

  // Test invalid resolution message (NaN)
  invalid_resolution_occupancy_grid = valid_occupancy_grid;
  invalid_resolution_occupancy_grid.info.resolution = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid_resolution_occupancy_grid));

  // Test invalid header message with wrong data size
  nav_msgs::msg::OccupancyGrid invalid_occupancy_grid;
  invalid_occupancy_grid.header.frame_id = "";    // Incorrect id
  invalid_occupancy_grid.info.resolution = 0.05;
  invalid_occupancy_grid.info.width = 100;
  invalid_occupancy_grid.info.height = 100;
  invalid_occupancy_grid.info.origin = valid_origin;
  invalid_occupancy_grid.data = data;
  EXPECT_FALSE(nav2::validateMsg(invalid_occupancy_grid));

  // Test invalid info message with wrong data size
  invalid_occupancy_grid.header.frame_id = "map";
  invalid_occupancy_grid.info.resolution = 0.05;
  invalid_occupancy_grid.info.width = 0;    // Incorrect width
  invalid_occupancy_grid.info.height = 100;
  invalid_occupancy_grid.info.origin = valid_origin;
  invalid_occupancy_grid.data = data;
  EXPECT_FALSE(nav2::validateMsg(invalid_occupancy_grid));

  // Test invalid OccupancyGrid message with wrong data size
  invalid_occupancy_grid.header.frame_id = "map";
  invalid_occupancy_grid.info.resolution = 0.05;
  invalid_occupancy_grid.info.width = 100;
  invalid_occupancy_grid.info.height = 100;
  invalid_occupancy_grid.info.origin = valid_origin;
  std::vector<int8_t> invalid_data(100 * 99, 0);   // Incorrect data size
  invalid_occupancy_grid.data = invalid_data;
  EXPECT_FALSE(nav2::validateMsg(invalid_occupancy_grid));

  // Test overflow uint32_t OccupancyGrid message
  invalid_occupancy_grid.header.frame_id = "map";
  invalid_occupancy_grid.info.resolution = 0.05;
  invalid_occupancy_grid.info.width = 65536;
  invalid_occupancy_grid.info.height = 65536;
  invalid_occupancy_grid.data = data;
  EXPECT_FALSE(nav2::validateMsg(invalid_occupancy_grid));

  // Test overflow INT16_MAX OccupancyGrid message
  invalid_occupancy_grid.header.frame_id = "map";
  invalid_occupancy_grid.info.resolution = 0.05;
  invalid_occupancy_grid.info.width = INT16_MAX + 1;
  invalid_occupancy_grid.info.height = 100;
  invalid_occupancy_grid.data = data;
  EXPECT_FALSE(nav2::validateMsg(invalid_occupancy_grid));

  // Test overflow INT16_MAX OccupancyGrid message
  invalid_occupancy_grid.header.frame_id = "map";
  invalid_occupancy_grid.info.resolution = 0.05;
  invalid_occupancy_grid.info.width = 100;
  invalid_occupancy_grid.info.height = INT16_MAX + 1;
  invalid_occupancy_grid.data = data;
  EXPECT_FALSE(nav2::validateMsg(invalid_occupancy_grid));
}

TEST(ValidateMessagesTest, PoseStampedCheck)
{
  geometry_msgs::msg::PoseStamped valid;
  valid.header.frame_id = "map";
  valid.pose.orientation.w = 1.0;
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto invalid = valid;
  invalid.header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.pose.orientation.w = 0.0;  // not a unit quaternion
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, CircleObjectCheck)
{
  nav2_msgs::msg::CircleObject valid;
  valid.center.x = 1.0f;
  valid.radius = 0.5f;
  EXPECT_TRUE(nav2::validateMsg(valid));  // empty frame_id is allowed

  auto zero = valid;
  zero.radius = 0.0f;
  EXPECT_TRUE(nav2::validateMsg(zero));

  auto invalid = valid;
  invalid.header.stamp.nanosec = 1000000000u;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.center.y = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.radius = -0.1f;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.radius = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.radius = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, PolygonObjectCheck)
{
  nav2_msgs::msg::PolygonObject valid;
  valid.points.resize(3);
  valid.points[1].x = 1.0f;
  valid.points[2].y = 1.0f;
  EXPECT_TRUE(nav2::validateMsg(valid));  // empty frame_id is allowed

  auto invalid = valid;
  invalid.header.stamp.nanosec = 1000000000u;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.points.pop_back();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.points[1].x = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, AddShapesCheck)
{
  nav2_msgs::msg::CircleObject circle;
  circle.radius = 1.0f;
  nav2_msgs::msg::PolygonObject polygon;
  polygon.points.resize(3);

  nav2_msgs::srv::AddShapes::Request valid;
  valid.circles = {circle};
  valid.polygons = {polygon};
  EXPECT_TRUE(nav2::validateMsg(valid));

  nav2_msgs::srv::AddShapes::Request empty;
  EXPECT_TRUE(nav2::validateMsg(empty));

  auto invalid = valid;
  invalid.circles[0].radius = -1.0f;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.polygons[0].points.pop_back();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  // one bad shape rejects the whole request
  invalid = valid;
  invalid.polygons.push_back(polygon);
  invalid.polygons[1].points[0].x = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, IsPathValidCheck)
{
  nav2_msgs::srv::IsPathValid::Request valid;
  valid.path.header.frame_id = "map";
  valid.path.poses.resize(2);
  valid.path.poses[1].pose.position.x = 1.0;
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto invalid = valid;
  invalid.path.header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.path.poses[1].pose.position.y = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.path.poses[0].pose.orientation.w = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, DynamicEdgesCheck)
{
  nav2_msgs::srv::DynamicEdges::Request valid;
  nav2_msgs::msg::EdgeCost edge;
  edge.edgeid = 3;
  edge.cost = 10.0f;
  valid.adjust_edges = {edge};
  valid.closed_edges = {1, 2};
  valid.opened_edges = {4};
  EXPECT_TRUE(nav2::validateMsg(valid));

  nav2_msgs::srv::DynamicEdges::Request empty;
  EXPECT_TRUE(nav2::validateMsg(empty));

  auto zero = valid;
  zero.adjust_edges[0].cost = 0.0f;
  EXPECT_TRUE(nav2::validateMsg(zero));

  auto invalid = valid;
  invalid.adjust_edges[0].cost = -1.0f;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.adjust_edges[0].cost = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.adjust_edges[0].cost = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, FollowWaypointsGoalCheck)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "map";
  pose.pose.orientation.w = 1.0;

  nav2_msgs::action::FollowWaypoints::Goal valid;
  valid.poses = {pose, pose, pose};
  valid.number_of_loops = 2;
  valid.goal_index = 2;  // last waypoint is a valid start
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto invalid = valid;
  invalid.poses.clear();
  invalid.goal_index = 0;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.goal_index = 3;  // one past the end
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.poses[1].header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.poses[2].pose.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, FollowGPSWaypointsGoalCheck)
{
  geographic_msgs::msg::GeoPose pose;
  pose.position.latitude = 45.0;
  pose.position.longitude = -122.0;
  pose.position.altitude = 10.0;
  pose.orientation.w = 1.0;

  nav2_msgs::action::FollowGPSWaypoints::Goal valid;
  valid.gps_poses = {pose, pose};
  valid.goal_index = 1;
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto unknown_altitude = valid;
  unknown_altitude.gps_poses[0].position.altitude = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(nav2::validateMsg(unknown_altitude));

  auto invalid = valid;
  invalid.gps_poses.clear();
  invalid.goal_index = 0;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.goal_index = 2;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.gps_poses[0].position.latitude = 90.5;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.gps_poses[1].position.longitude = -180.5;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.gps_poses[0].position.latitude = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.gps_poses[0].position.altitude = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.gps_poses[1].orientation.w = 0.0;  // not a unit quaternion
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, NavigateToPoseGoalCheck)
{
  nav2_msgs::action::NavigateToPose::Goal valid;
  valid.pose.header.frame_id = "map";
  valid.pose.pose.orientation.w = 1.0;
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto invalid = valid;
  invalid.pose.header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.pose.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.pose.pose.orientation.w = 0.0;  // not a unit quaternion
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, NavigateThroughPosesGoalCheck)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "map";
  pose.pose.orientation.w = 1.0;

  nav2_msgs::action::NavigateThroughPoses::Goal valid;
  valid.poses.header.frame_id = "map";
  valid.poses.goals = {pose, pose};
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto invalid = valid;
  invalid.poses.goals.clear();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.poses.header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.poses.goals[1].pose.position.y = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, AssistedTeleopGoalCheck)
{
  nav2_msgs::action::AssistedTeleop::Goal valid;
  valid.time_allowance.sec = 30;
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto zero = valid;
  zero.time_allowance.sec = 0;
  EXPECT_TRUE(nav2::validateMsg(zero));

  auto invalid = valid;
  invalid.time_allowance.sec = -1;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.time_allowance.nanosec = 1000000000u;
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, DummyBehaviorGoalCheck)
{
  nav2_msgs::action::DummyBehavior::Goal goal;
  goal.command.data = "anything";
  EXPECT_TRUE(nav2::validateMsg(goal));
}

TEST(ValidateMessagesTest, WaitGoalCheck)
{
  nav2_msgs::action::Wait::Goal valid;
  valid.time.sec = 5;
  valid.time.nanosec = 500000000u;
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto zero = valid;
  zero.time.sec = 0;
  zero.time.nanosec = 0;
  EXPECT_TRUE(nav2::validateMsg(zero));

  auto invalid = valid;
  invalid.time.sec = -1;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.time.nanosec = 1000000000u;
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, DriveOnHeadingGoalCheck)
{
  nav2_msgs::action::DriveOnHeading::Goal valid;
  valid.target.x = 0.5;
  valid.speed = 0.1f;
  valid.time_allowance.sec = 10;
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto mismatch = valid;  // sign mismatch is rejected later by onRun, not here
  mismatch.speed = -0.1f;
  EXPECT_TRUE(nav2::validateMsg(mismatch));

  auto invalid = valid;
  invalid.target.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.target.y = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.target.z = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.speed = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.time_allowance.sec = -1;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.time_allowance.nanosec = 1000000000u;
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, BackUpGoalCheck)
{
  nav2_msgs::action::BackUp::Goal valid;
  valid.target.x = -0.5;
  valid.speed = 0.1f;
  valid.time_allowance.sec = 10;
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto zero_speed = valid;
  zero_speed.speed = 0.0f;
  zero_speed.time_allowance.sec = 0;
  EXPECT_TRUE(nav2::validateMsg(zero_speed));

  auto invalid = valid;
  invalid.target.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.target.y = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.target.z = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.speed = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.time_allowance.sec = -1;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.time_allowance.nanosec = 1000000000u;
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, SpinGoalCheck)
{
  nav2_msgs::action::Spin::Goal valid;
  valid.target_yaw = 1.57f;
  valid.time_allowance.sec = 10;
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto multi_turn = valid;
  multi_turn.target_yaw = -20.0f;  // more than one full rotation is allowed
  multi_turn.time_allowance.sec = 0;  // zero means no limit
  EXPECT_TRUE(nav2::validateMsg(multi_turn));

  auto invalid = valid;
  invalid.target_yaw = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.target_yaw = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.time_allowance.sec = -1;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.time_allowance.nanosec = 1000000000u;
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, SmoothPathGoalCheck)
{
  nav2_msgs::action::SmoothPath::Goal valid;
  valid.path.header.frame_id = "map";
  valid.path.poses.resize(2);
  valid.max_smoothing_duration.sec = 1;
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto zero = valid;
  zero.max_smoothing_duration.sec = 0;
  EXPECT_TRUE(nav2::validateMsg(zero));

  auto invalid = valid;
  invalid.path.header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.path.poses[0].pose.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.max_smoothing_duration.sec = -1;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.max_smoothing_duration.nanosec = 1000000000u;
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, DockRobotGoalCheck)
{
  nav2_msgs::action::DockRobot::Goal by_id;
  by_id.use_dock_id = true;
  by_id.dock_id = "home_dock";
  by_id.max_staging_time = 100.0f;
  // the dock pose is ignored when looking the dock up by id
  EXPECT_TRUE(nav2::validateMsg(by_id));

  auto by_pose = by_id;
  by_pose.use_dock_id = false;
  by_pose.dock_pose.header.frame_id = "map";
  by_pose.dock_pose.pose.orientation.w = 1.0;
  EXPECT_TRUE(nav2::validateMsg(by_pose));

  auto zero_time = by_id;
  zero_time.max_staging_time = 0.0f;
  EXPECT_TRUE(nav2::validateMsg(zero_time));

  auto invalid = by_pose;
  invalid.dock_pose.header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = by_pose;
  invalid.dock_pose.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = by_id;
  invalid.max_staging_time = -1.0f;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = by_id;
  invalid.max_staging_time = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = by_id;
  invalid.max_staging_time = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, UndockRobotGoalCheck)
{
  nav2_msgs::action::UndockRobot::Goal valid;
  valid.max_undocking_time = 30.0f;
  EXPECT_TRUE(nav2::validateMsg(valid));

  valid.max_undocking_time = 0.0f;
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto invalid = valid;
  invalid.max_undocking_time = -1.0f;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid.max_undocking_time = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid.max_undocking_time = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, FollowObjectGoalCheck)
{
  nav2_msgs::action::FollowObject::Goal valid;
  valid.pose_topic = "detected_object";
  valid.max_duration.sec = 60;
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto no_timeout = valid;
  no_timeout.max_duration.sec = 0;  // zero means no timeout
  EXPECT_TRUE(nav2::validateMsg(no_timeout));

  auto invalid = valid;
  invalid.max_duration.sec = -1;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.max_duration.nanosec = 1000000000u;
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, ComputeRouteGoalCheck)
{
  nav2_msgs::action::ComputeRoute::Goal by_id;
  by_id.use_poses = false;
  by_id.start_id = 1;
  by_id.goal_id = 2;
  // the poses are ignored when using the ids
  EXPECT_TRUE(nav2::validateMsg(by_id));

  auto by_pose = by_id;
  by_pose.use_poses = true;
  by_pose.use_start = false;
  by_pose.goal.header.frame_id = "map";
  // start is ignored when use_start is false, and the orientation is never checked
  EXPECT_TRUE(nav2::validateMsg(by_pose));

  auto with_start = by_pose;
  with_start.use_start = true;
  with_start.start.header.frame_id = "map";
  EXPECT_TRUE(nav2::validateMsg(with_start));

  auto invalid = by_pose;
  invalid.goal.header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = by_pose;
  invalid.goal.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = with_start;
  invalid.start.header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = with_start;
  invalid.start.pose.position.y = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = by_pose;
  invalid.start.header.frame_id = "";  // use_start is false, so this is ignored
  EXPECT_TRUE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, ComputeAndTrackRouteGoalCheck)
{
  nav2_msgs::action::ComputeAndTrackRoute::Goal valid;
  valid.use_poses = true;
  valid.use_start = true;
  valid.goal.header.frame_id = "map";
  valid.start.header.frame_id = "map";
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto invalid = valid;
  invalid.goal.pose.position.z = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.start.header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.use_poses = false;  // the poses are ignored when using the ids
  invalid.goal.header.frame_id = "";
  EXPECT_TRUE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, FollowPathGoalCheck)
{
  nav2_msgs::action::FollowPath::Goal valid;
  valid.path.header.frame_id = "map";
  valid.path.poses.resize(2);
  valid.path.poses[1].pose.position.x = 1.0;
  EXPECT_TRUE(nav2::validateMsg(valid));  // all-zero orientation is allowed

  auto invalid = valid;
  invalid.path.header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.path.poses[1].pose.position.y = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.path.poses[0].pose.orientation.w = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, ComputePathToPoseGoalCheck)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "map";
  pose.pose.orientation.w = 1.0;

  nav2_msgs::action::ComputePathToPose::Goal valid;
  valid.goal = pose;
  valid.use_start = false;
  EXPECT_TRUE(nav2::validateMsg(valid));  // start is ignored when use_start is false

  auto with_start = valid;
  with_start.use_start = true;
  with_start.start = pose;
  with_start.viapoints = {pose, pose};
  EXPECT_TRUE(nav2::validateMsg(with_start));

  auto invalid = valid;
  invalid.goal.header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.goal.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = with_start;
  invalid.start.header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.start.header.frame_id = "";  // use_start is false, so this is ignored
  EXPECT_TRUE(nav2::validateMsg(invalid));

  invalid = with_start;
  invalid.viapoints[1].pose.position.y = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, ComputePathThroughPosesGoalCheck)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "map";
  pose.pose.orientation.w = 1.0;

  nav2_msgs::action::ComputePathThroughPoses::Goal valid;
  valid.goals.header.frame_id = "map";
  valid.goals.goals = {pose, pose};
  valid.use_start = false;
  EXPECT_TRUE(nav2::validateMsg(valid));  // start is ignored when use_start is false

  auto with_start = valid;
  with_start.use_start = true;
  with_start.start = pose;
  EXPECT_TRUE(nav2::validateMsg(with_start));

  auto invalid = valid;
  invalid.goals.goals.clear();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.goals.header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.goals.goals[1].pose.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = with_start;
  invalid.start.header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.start.header.frame_id = "";  // use_start is false, so this is ignored
  EXPECT_TRUE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, SaveMapCheck)
{
  nav2_msgs::srv::SaveMap::Request valid;
  valid.free_thresh = 0.25f;
  valid.occupied_thresh = 0.65f;
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto defaults = valid;
  defaults.free_thresh = 0.0f;  // unspecified, the node uses its default
  defaults.occupied_thresh = 0.0f;
  EXPECT_TRUE(nav2::validateMsg(defaults));

  auto invalid = valid;
  invalid.free_thresh = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.occupied_thresh = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.free_thresh = -0.1f;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.occupied_thresh = 1.1f;
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, GetCostsCheck)
{
  nav2_msgs::srv::GetCosts::Request valid;
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "map";
  pose.pose.position.x = 1.0;
  valid.poses = {pose, pose};
  EXPECT_TRUE(nav2::validateMsg(valid));  // all-zero orientation is ignored

  auto footprint = valid;
  footprint.use_footprint = true;
  EXPECT_TRUE(nav2::validateMsg(footprint));

  auto empty = valid;
  empty.poses.clear();
  EXPECT_TRUE(nav2::validateMsg(empty));

  auto invalid = valid;
  invalid.poses[1].header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.poses[0].pose.position.y = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.poses[1].pose.position.x = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, ClearCostmapAroundPoseCheck)
{
  nav2_msgs::srv::ClearCostmapAroundPose::Request valid;
  valid.pose.header.frame_id = "map";
  valid.pose.pose.position.x = 1.0;
  valid.reset_distance = 2.0;
  EXPECT_TRUE(nav2::validateMsg(valid));  // all-zero orientation is ignored

  auto invalid = valid;
  invalid.pose.header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.pose.pose.position.y = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.reset_distance = -1.0;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.reset_distance = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, ClearCostmapAroundRobotCheck)
{
  nav2_msgs::srv::ClearCostmapAroundRobot::Request valid;
  valid.reset_distance = 2.0f;
  EXPECT_TRUE(nav2::validateMsg(valid));

  valid.reset_distance = 0.0f;
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto invalid = valid;
  invalid.reset_distance = -1.0f;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid.reset_distance = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid.reset_distance = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, ClearCostmapExceptRegionCheck)
{
  nav2_msgs::srv::ClearCostmapExceptRegion::Request valid;
  valid.reset_distance = 2.0f;
  EXPECT_TRUE(nav2::validateMsg(valid));

  valid.reset_distance = 0.0f;
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto invalid = valid;
  invalid.reset_distance = -1.0f;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid.reset_distance = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid.reset_distance = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, ExclusionZoneDescriptionCheck)
{
  nav2_msgs::msg::ExclusionZoneDescription circle;
  circle.zone_name = "zone";
  circle.type = "circle";
  circle.radius = 1.0;
  EXPECT_TRUE(nav2::validateMsg(circle));  // no points needed for a circle

  nav2_msgs::msg::ExclusionZoneDescription polygon;
  polygon.zone_name = "zone";
  polygon.type = "polygon";
  polygon.points.resize(3);
  polygon.points[1].x = 1.0f;
  polygon.points[2].y = 1.0f;
  EXPECT_TRUE(nav2::validateMsg(polygon));  // radius is ignored for a polygon

  auto invalid = circle;
  invalid.zone_name = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = circle;
  invalid.type = "square";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = circle;
  invalid.radius = 0.0;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = circle;
  invalid.radius = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = polygon;
  invalid.points.pop_back();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = polygon;
  invalid.points[1].x = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = circle;
  invalid.min_height = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = circle;
  invalid.min_height = 1.0;
  invalid.max_height = 0.0;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = circle;
  invalid.transform_staleness_threshold = -1.0;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = circle;
  invalid.transform_staleness_threshold = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, PolygonCheck)
{
  geometry_msgs::msg::Polygon valid;
  valid.points.resize(3);
  valid.points[1].x = 1.0f;
  valid.points[2].y = 1.0f;
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto invalid = valid;
  invalid.points.clear();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.points.pop_back();  // fewer than 3 points
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.points[1].x = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.points[2].z = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, PolygonStampedCheck)
{
  geometry_msgs::msg::PolygonStamped valid;
  valid.header.frame_id = "base_link";
  valid.polygon.points.resize(3);
  valid.polygon.points[1].x = 1.0f;
  valid.polygon.points[2].y = 1.0f;
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto invalid = valid;
  invalid.header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.polygon.points.clear();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, PolygonInstanceStampedCheck)
{
  geometry_msgs::msg::PolygonInstanceStamped valid;
  valid.header.frame_id = "base_link";
  valid.polygon.id = 1;
  valid.polygon.polygon.points.resize(3);
  valid.polygon.polygon.points[1].x = 1.0f;
  valid.polygon.polygon.points[2].y = 1.0f;
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto invalid = valid;
  invalid.header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.polygon.polygon.points.pop_back();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, TwistCheck)
{
  geometry_msgs::msg::Twist valid;
  valid.linear.x = 0.5;
  valid.angular.z = 0.1;
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto invalid = valid;
  invalid.linear.y = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.angular.z = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, TwistStampedCheck)
{
  geometry_msgs::msg::TwistStamped valid;
  valid.twist.linear.x = 0.5;
  EXPECT_TRUE(nav2::validateMsg(valid));  // empty frame_id is allowed

  auto invalid = valid;
  invalid.header.stamp.nanosec = 1000000000u;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.twist.angular.z = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, OdometryCheck)
{
  nav_msgs::msg::Odometry valid;
  valid.header.frame_id = "odom";
  valid.child_frame_id = "base_link";
  valid.pose.pose.orientation.w = 1.0;
  valid.twist.twist.linear.x = 0.5;
  EXPECT_TRUE(nav2::validateMsg(valid));

  // velocity-only sources may leave everything but the stamp and twist unset
  nav_msgs::msg::Odometry twist_only;
  twist_only.twist.twist.linear.x = 0.5;
  EXPECT_TRUE(nav2::validateMsg(twist_only));

  // the frames, pose and covariances are not checked
  auto ignored = valid;
  ignored.header.frame_id = "";
  ignored.child_frame_id = "";
  ignored.pose.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  ignored.pose.pose.orientation.w = 0.0;
  ignored.pose.covariance[0] = std::numeric_limits<double>::quiet_NaN();
  ignored.twist.covariance[7] = -0.5;
  EXPECT_TRUE(nav2::validateMsg(ignored));

  auto invalid = valid;
  invalid.twist.twist.linear.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.twist.twist.linear.y = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.twist.twist.angular.z = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, Float32Check)
{
  std_msgs::msg::Float32 valid;
  valid.data = 0.5f;
  EXPECT_TRUE(nav2::validateMsg(valid));

  valid.data = 0.0f;
  EXPECT_TRUE(nav2::validateMsg(valid));

  valid.data = -1.0f;
  EXPECT_TRUE(nav2::validateMsg(valid));

  std_msgs::msg::Float32 invalid;
  invalid.data = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid.data = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, ImageCheck)
{
  sensor_msgs::msg::Image valid;
  valid.height = 2;
  valid.width = 3;
  valid.encoding = "rgb8";
  valid.step = 9;
  valid.data.resize(18);
  EXPECT_TRUE(nav2::validateMsg(valid));  // empty frame_id is allowed

  auto padded = valid;
  padded.step = 12;
  padded.data.resize(24);
  EXPECT_TRUE(nav2::validateMsg(padded));

  auto invalid = valid;
  invalid.header.stamp.nanosec = 1000000000u;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.height = 0;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.width = 0;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.encoding = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.step = 2;  // smaller than width
  invalid.data.resize(4);
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.data.resize(17);  // less data than step * height
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.data.resize(19);  // more data than step * height
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, JointStateCheck)
{
  sensor_msgs::msg::JointState valid;
  valid.header.frame_id = "base_link";
  valid.name = {"left_wheel", "right_wheel"};
  valid.position = {0.0, 0.0};
  valid.velocity = {1.0, 1.0};
  valid.effort = {0.5, 0.5};
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto positions_only = valid;
  positions_only.velocity.clear();
  positions_only.effort.clear();
  EXPECT_TRUE(nav2::validateMsg(positions_only));

  auto empty_frame = valid;
  empty_frame.header.frame_id = "";  // frame_id is not required
  EXPECT_TRUE(nav2::validateMsg(empty_frame));

  auto invalid = valid;
  invalid.position.pop_back();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.velocity.push_back(1.0);
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.effort.pop_back();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, BatteryStateCheck)
{
  sensor_msgs::msg::BatteryState valid;
  valid.header.frame_id = "battery";
  valid.voltage = 24.0f;
  valid.current = -2.0f;  // negative current is fine
  valid.percentage = 0.8f;
  EXPECT_TRUE(nav2::validateMsg(valid));

  // NaN means unknown
  auto unknown = valid;
  unknown.voltage = std::numeric_limits<float>::quiet_NaN();
  unknown.current = std::numeric_limits<float>::quiet_NaN();
  unknown.percentage = std::numeric_limits<float>::quiet_NaN();
  EXPECT_TRUE(nav2::validateMsg(unknown));

  // some drivers publish percentage as 0 to 100
  auto percent = valid;
  percent.percentage = 80.0f;
  EXPECT_TRUE(nav2::validateMsg(percent));

  auto empty_frame = valid;
  empty_frame.header.frame_id = "";  // frame_id is not required
  EXPECT_TRUE(nav2::validateMsg(empty_frame));

  auto invalid = valid;
  invalid.voltage = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.current = -std::numeric_limits<float>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.percentage = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.voltage = -1.0f;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.percentage = -0.1f;
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, SpeedLimitCheck)
{
  nav2_msgs::msg::SpeedLimit valid;
  valid.header.frame_id = "map";
  valid.percentage = false;
  valid.speed_limit = 0.5;
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto percent = valid;
  percent.percentage = true;
  percent.speed_limit = 100.0;
  EXPECT_TRUE(nav2::validateMsg(percent));

  auto no_limit = valid;
  no_limit.speed_limit = 0.0;  // 0.0 means no limit
  EXPECT_TRUE(nav2::validateMsg(no_limit));

  auto absolute_large = valid;
  absolute_large.speed_limit = 150.0;  // only capped when percentage is true
  EXPECT_TRUE(nav2::validateMsg(absolute_large));

  auto invalid = valid;
  invalid.header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.speed_limit = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.speed_limit = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.speed_limit = -0.1;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = percent;
  invalid.speed_limit = 100.1;
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, CostmapFilterInfoCheck)
{
  nav2_msgs::msg::CostmapFilterInfo valid;
  valid.header.frame_id = "map";
  valid.filter_mask_topic = "keepout_mask";
  valid.base = 0.0f;
  valid.multiplier = 1.0f;
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto empty_frame = valid;
  empty_frame.header.frame_id = "";  // the info server publishes an empty frame_id
  EXPECT_TRUE(nav2::validateMsg(empty_frame));

  auto invalid = valid;
  invalid.filter_mask_topic = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.base = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.multiplier = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, PathCheck)
{
  nav_msgs::msg::Path valid;
  valid.header.frame_id = "map";
  valid.poses.resize(2);
  valid.poses[1].pose.position.x = 1.0;
  EXPECT_TRUE(nav2::validateMsg(valid));  // all-zero orientation is allowed

  auto empty = valid;
  empty.poses.clear();
  EXPECT_TRUE(nav2::validateMsg(empty));  // an empty path means no path

  auto invalid = valid;
  invalid.header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.poses[1].pose.position.y = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.poses[0].pose.orientation.w = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, GoalsCheck)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "map";
  pose.pose.orientation.w = 1.0;

  nav_msgs::msg::Goals valid;
  valid.header.frame_id = "map";
  valid.goals = {pose, pose};
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto invalid = valid;
  invalid.header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.goals.clear();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.goals[1].pose.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.goals[0].header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, PoseWithCovarianceCheck) {
  // Valid message
  geometry_msgs::msg::PoseWithCovariance validate_msg;
  validate_msg.covariance[0] = 0.25;
  // assign other covariance values...
  validate_msg.covariance[35] = 0.06853891909122467;

  validate_msg.pose.position.x = 0.50010401010515571;
  validate_msg.pose.position.y = 1.7468730211257935;
  validate_msg.pose.position.z = 0.0;

  validate_msg.pose.orientation.x = 0.9440542194053062;
  validate_msg.pose.orientation.y = 0.0;
  validate_msg.pose.orientation.z = 0.0;
  validate_msg.pose.orientation.w = -0.32979028309372299;

  EXPECT_TRUE(nav2::validateMsg(validate_msg));

  // Invalid messages
  geometry_msgs::msg::PoseWithCovariance invalidate_msg1;
  invalidate_msg1.covariance[0] = 0.25;
  // assign other covariance values...
  invalidate_msg1.covariance[7] = NAN;
  invalidate_msg1.covariance[9] = NAN;
  invalidate_msg1.covariance[35] = 0.06853891909122467;

  invalidate_msg1.pose.position.x = 0.50010401010515571;
  invalidate_msg1.pose.position.y = 1.7468730211257935;
  invalidate_msg1.pose.position.z = 0.0;

  invalidate_msg1.pose.orientation.x = 0.9440542194053062;
  invalidate_msg1.pose.orientation.y = 0.0;
  invalidate_msg1.pose.orientation.z = 0.0;
  invalidate_msg1.pose.orientation.w = -0.32979028309372299;

  EXPECT_FALSE(nav2::validateMsg(invalidate_msg1));

  geometry_msgs::msg::PoseWithCovariance invalidate_msg2;
  invalidate_msg2.covariance[0] = 0.25;
  // assign other covariance values...
  invalidate_msg2.covariance[35] = 0.06853891909122467;

  invalidate_msg2.pose.position.x = NAN;
  invalidate_msg2.pose.position.y = 1.7468730211257935;
  invalidate_msg2.pose.position.z = 0.0;

  invalidate_msg2.pose.orientation.x = 0.9440542194053062;
  invalidate_msg2.pose.orientation.y = 0.0;
  invalidate_msg2.pose.orientation.z = 0.0;
  invalidate_msg2.pose.orientation.w = -0.32979028309372299;

  EXPECT_FALSE(nav2::validateMsg(invalidate_msg2));

  // Test over MAX value PoseWithCovariance message
  geometry_msgs::msg::PoseWithCovariance invalidate_msg3;

  invalidate_msg3.covariance[0] = 2e9;  // > MAX_COVARIANCE (1e9)
  for (size_t i = 1; i < invalidate_msg3.covariance.size(); ++i) {
    invalidate_msg3.covariance[i] = 0.01;  // Valid value
  }

  invalidate_msg3.pose.position.x = 0.0;
  invalidate_msg3.pose.position.y = 0.0;
  invalidate_msg3.pose.position.z = 0.0;

  invalidate_msg3.pose.orientation.x = 0.0;
  invalidate_msg3.pose.orientation.y = 0.0;
  invalidate_msg3.pose.orientation.z = 0.0;
  invalidate_msg3.pose.orientation.w = 1.0;

  EXPECT_FALSE(nav2::validateMsg(invalidate_msg3));

  // Test below MIN value PoseWithCovariance message
  geometry_msgs::msg::PoseWithCovariance invalidate_msg4;

  invalidate_msg4.covariance[0] = -0.01;  // < MIN_COVARIANCE (0)
  for (size_t i = 1; i < invalidate_msg4.covariance.size(); ++i) {
    invalidate_msg4.covariance[i] = 0.01;  // Valid value
  }

  invalidate_msg4.pose.position.x = 0.0;
  invalidate_msg4.pose.position.y = 0.0;
  invalidate_msg4.pose.position.z = 0.0;

  invalidate_msg4.pose.orientation.x = 0.0;
  invalidate_msg4.pose.orientation.y = 0.0;
  invalidate_msg4.pose.orientation.z = 0.0;
  invalidate_msg4.pose.orientation.w = 1.0;

  EXPECT_FALSE(nav2::validateMsg(invalidate_msg4));
}

TEST(ValidateMessagesTest, PoseWithCovarianceStampedCheck) {
  // Valid message
  geometry_msgs::msg::PoseWithCovarianceStamped validate_msg;
  validate_msg.header.frame_id = "map";
  validate_msg.header.stamp.sec = 1711029956;
  validate_msg.header.stamp.nanosec = 146734875;

  validate_msg.pose.covariance[0] = 0.25;
  // assign other covariance values...
  validate_msg.pose.covariance[35] = 0.06853891909122467;

  validate_msg.pose.pose.position.x = 0.50010401010515571;
  validate_msg.pose.pose.position.y = 1.7468730211257935;
  validate_msg.pose.pose.position.z = 0.0;

  validate_msg.pose.pose.orientation.x = 0.9440542194053062;
  validate_msg.pose.pose.orientation.y = 0.0;
  validate_msg.pose.pose.orientation.z = 0.0;
  validate_msg.pose.pose.orientation.w = -0.32979028309372299;

  EXPECT_TRUE(nav2::validateMsg(validate_msg));

  // Invalid messages
  geometry_msgs::msg::PoseWithCovarianceStamped invalidate_msg1;
  invalidate_msg1.header.frame_id = "map";
  invalidate_msg1.header.stamp.sec = 1711029956;
  invalidate_msg1.header.stamp.nanosec = 146734875;

  invalidate_msg1.pose.covariance[0] = 0.25;
  // assign other covariance values...
  invalidate_msg1.pose.covariance[7] = NAN;
  invalidate_msg1.pose.covariance[9] = NAN;
  invalidate_msg1.pose.covariance[35] = 0.06853891909122467;

  invalidate_msg1.pose.pose.position.x = 0.50010401010515571;
  invalidate_msg1.pose.pose.position.y = 1.7468730211257935;
  invalidate_msg1.pose.pose.position.z = 0.0;

  invalidate_msg1.pose.pose.orientation.x = 0.9440542194053062;
  invalidate_msg1.pose.pose.orientation.y = 0.0;
  invalidate_msg1.pose.pose.orientation.z = 0.0;
  invalidate_msg1.pose.pose.orientation.w = -0.32979028309372299;

  EXPECT_FALSE(nav2::validateMsg(invalidate_msg1));

  geometry_msgs::msg::PoseWithCovarianceStamped invalidate_msg2;
  invalidate_msg2.header.frame_id = "";
  invalidate_msg2.header.stamp.sec = 1711029956;
  invalidate_msg2.header.stamp.nanosec = 146734875;

  invalidate_msg2.pose.covariance[0] = 0.25;
  // assign other covariance values...
  invalidate_msg2.pose.covariance[35] = 0.06853891909122467;

  invalidate_msg2.pose.pose.position.x = 0.50010401010515571;
  invalidate_msg2.pose.pose.position.y = 1.7468730211257935;
  invalidate_msg2.pose.pose.position.z = 0.0;

  invalidate_msg2.pose.pose.orientation.x = 0.9440542194053062;
  invalidate_msg2.pose.pose.orientation.y = 0.0;
  invalidate_msg2.pose.pose.orientation.z = 0.0;
  invalidate_msg2.pose.pose.orientation.w = -0.32979028309372299;

  EXPECT_FALSE(nav2::validateMsg(invalidate_msg2));
}

TEST(ValidateMessagesTest, RangeCheck)
{
  sensor_msgs::msg::Range valid_range;
  valid_range.header.frame_id = "range_sensor";
  valid_range.header.stamp.sec = 123;
  valid_range.header.stamp.nanosec = 456789;
  valid_range.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
  valid_range.field_of_view = M_PI / 2;
  valid_range.min_range = 0.1;
  valid_range.max_range = 2.0;
  valid_range.range = 1.0;
  EXPECT_TRUE(nav2::validateMsg(valid_range));

  auto invalid_range = valid_range;
  invalid_range.field_of_view = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid_range));

  invalid_range = valid_range;
  invalid_range.field_of_view = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid_range));

  invalid_range = valid_range;
  invalid_range.field_of_view = 0.0;
  EXPECT_FALSE(nav2::validateMsg(invalid_range));

  invalid_range = valid_range;
  invalid_range.field_of_view = -0.1;
  EXPECT_FALSE(nav2::validateMsg(invalid_range));

  invalid_range = valid_range;
  invalid_range.field_of_view = static_cast<float>(M_PI + 0.1);
  EXPECT_FALSE(nav2::validateMsg(invalid_range));

  invalid_range = valid_range;
  invalid_range.range = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid_range));

  invalid_range = valid_range;
  invalid_range.min_range = -0.1;
  EXPECT_FALSE(nav2::validateMsg(invalid_range));

  invalid_range = valid_range;
  invalid_range.max_range = invalid_range.min_range;
  EXPECT_FALSE(nav2::validateMsg(invalid_range));
}

TEST(ValidateMessagesTest, CostmapCheck)
{
  nav2_msgs::msg::Costmap valid_costmap;
  valid_costmap.header.frame_id = "map";
  valid_costmap.metadata.resolution = 0.05;
  valid_costmap.metadata.size_x = 2;
  valid_costmap.metadata.size_y = 2;
  valid_costmap.metadata.origin.orientation.w = 1.0;
  valid_costmap.data.resize(4);
  EXPECT_TRUE(nav2::validateMsg(valid_costmap));

  nav2_msgs::msg::Costmap invalid_costmap = valid_costmap;
  invalid_costmap.header.frame_id.clear();
  EXPECT_FALSE(nav2::validateMsg(invalid_costmap));

  invalid_costmap = valid_costmap;
  invalid_costmap.metadata.resolution = 0.0;
  EXPECT_FALSE(nav2::validateMsg(invalid_costmap));

  invalid_costmap = valid_costmap;
  invalid_costmap.metadata.size_x = 0;
  EXPECT_FALSE(nav2::validateMsg(invalid_costmap));

  invalid_costmap = valid_costmap;
  invalid_costmap.metadata.size_x = std::numeric_limits<uint32_t>::max();
  invalid_costmap.metadata.size_y = 2;
  EXPECT_FALSE(nav2::validateMsg(invalid_costmap));

  invalid_costmap = valid_costmap;
  invalid_costmap.data.resize(3);
  EXPECT_FALSE(nav2::validateMsg(invalid_costmap));
}

TEST(ValidateMessagesTest, LaserScanCheck)
{
  sensor_msgs::msg::LaserScan valid;
  valid.header.frame_id = "laser";
  valid.angle_min = 0.0f;
  valid.angle_max = 0.1f;
  valid.angle_increment = 0.1f;
  valid.range_max = std::numeric_limits<float>::infinity();
  valid.ranges = {1.0f, std::numeric_limits<float>::quiet_NaN()};
  EXPECT_TRUE(nav2::validateMsg(valid));

  // angle_max may be one increment past the last beam
  auto extra_beam = valid;
  extra_beam.ranges = {1.0f};
  EXPECT_TRUE(nav2::validateMsg(extra_beam));

  // zero is allowed for range_min, scan_time and time_increment
  auto zeros = valid;
  zeros.range_min = 0.0f;
  zeros.scan_time = 0.0f;
  zeros.time_increment = 0.0f;
  EXPECT_TRUE(nav2::validateMsg(zeros));

  auto with_intensities = valid;
  with_intensities.intensities = {1.0f, 2.0f};
  EXPECT_TRUE(nav2::validateMsg(with_intensities));

  auto invalid = valid;
  invalid.angle_min = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.angle_increment = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.range_min = 2.0f;
  invalid.range_max = 1.0f;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.angle_max = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.angle_increment = 0.0f;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.time_increment = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.range_min = -0.1f;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.range_min = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.ranges.clear();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.angle_min = 0.1f;
  invalid.angle_max = 0.1f;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.angle_min = 0.2f;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.ranges = {1.0f, 1.0f, 1.0f};
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.time_increment = -0.1f;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.range_min = 1.0f;
  invalid.range_max = 1.0f;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.range_min = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.range_max = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.scan_time = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.scan_time = -1.0f;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.intensities = {1.0f};
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, PointCloud2Check)
{
  sensor_msgs::msg::PointCloud2 valid;
  valid.header.frame_id = "laser";
  valid.height = 2;
  valid.width = 3;
  valid.point_step = 12;
  valid.row_step = 36;
  valid.data.resize(72);
  for (const auto & name : {"x", "y", "z"}) {
    sensor_msgs::msg::PointField field;
    field.name = name;
    field.offset = static_cast<uint32_t>(valid.fields.size() * 4);
    field.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field.count = 1;
    valid.fields.push_back(field);
  }
  EXPECT_TRUE(nav2::validateMsg(valid));

  // padding at the end of each row is allowed: row_step includes it
  auto padded = valid;
  padded.row_step = 40;
  padded.data.resize(80);  // row_step * height
  EXPECT_TRUE(nav2::validateMsg(padded));

  auto invalid = valid;
  invalid.height = 0;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.width = 0;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.point_step = 0;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.row_step = 24;  // smaller than width * point_step
  invalid.data.resize(48);
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.data.resize(84);  // more data than row_step * height
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.data.resize(71);  // less data than row_step * height
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.row_step = 40;  // data is 72, but row_step * height is 80
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

// Add more test cases for other validateMsg functions if needed
