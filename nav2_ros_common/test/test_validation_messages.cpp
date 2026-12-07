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

TEST(ValidateMessagesTest, VoxelGridCheck)
{
  nav2_msgs::msg::VoxelGrid valid;
  valid.header.frame_id = "map";
  valid.resolutions.x = 0.1;
  valid.resolutions.y = 0.1;
  valid.resolutions.z = 0.2;
  valid.size_x = 2;
  valid.size_y = 3;
  valid.size_z = 16;
  valid.data.resize(6);
  EXPECT_TRUE(nav2::validateMsg(valid));

  auto invalid = valid;
  invalid.header.frame_id = "";
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.origin.x = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.origin.y = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.origin.z = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.resolutions.x = 0.0;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.resolutions.y = -0.1;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.resolutions.z = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.size_x = 0;
  invalid.data.clear();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.size_y = 0;
  invalid.data.clear();
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.size_z = 0;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.size_z = 17;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.data.resize(5);
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

TEST(ValidateMessagesTest, LaserScanCheck)
{
  sensor_msgs::msg::LaserScan valid;
  valid.header.frame_id = "laser";
  valid.angle_increment = 0.1f;
  valid.range_max = std::numeric_limits<float>::infinity();
  valid.ranges = {1.0f, std::numeric_limits<float>::quiet_NaN()};
  EXPECT_TRUE(nav2::validateMsg(valid));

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

  auto invalid = valid;
  invalid.point_step = 0;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.data.resize(84);  // more data than height * width points
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.row_step = 40;
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.fields[2].offset = 10;  // runs past the end of the point
  EXPECT_FALSE(nav2::validateMsg(invalid));

  invalid = valid;
  invalid.fields.pop_back();  // no z
  EXPECT_FALSE(nav2::validateMsg(invalid));
}

// Add more test cases for other validateMsg functions if needed
