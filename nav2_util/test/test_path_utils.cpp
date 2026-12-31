// Copyright (c) 2025 Berkan Tali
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
#include <limits>
#include <vector>

#include "gtest/gtest.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_util/path_utils.hpp"
#include "nav2_ros_common/transform_manager.hpp"
#include "rclcpp/node.hpp"

geometry_msgs::msg::PoseStamped createPoseStamped(double x, double y)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.position.z = 0.0;
  pose.pose.orientation.w = 1.0;
  return pose;
}

geometry_msgs::msg::Pose createPose(double x, double y)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = 0.0;
  pose.orientation.w = 1.0;
  return pose;
}

void generateCirclePath(
  nav_msgs::msg::Path & path,
  double center_x, double center_y, double radius,
  int num_points, double start_angle = 0.0, double end_angle = 2.0 * M_PI)
{
  const double angle_step = (end_angle - start_angle) / (num_points - 1);
  for (int i = 0; i < num_points; ++i) {
    const double angle = start_angle + i * angle_step;
    path.poses.push_back(
      createPoseStamped(
        center_x + radius * std::cos(angle),
        center_y + radius * std::sin(angle)));
  }
}

void generateCircleTrajectory(
  std::vector<geometry_msgs::msg::Pose> & path,
  double center_x, double center_y, double radius,
  int num_points, double start_angle = 0.0, double end_angle = 2.0 * M_PI)
{
  const double angle_step = (end_angle - start_angle) / (num_points - 1);
  for (int i = 0; i < num_points; ++i) {
    const double angle = start_angle + i * angle_step;
    path.push_back(
      createPose(
        center_x + radius * std::cos(angle),
        center_y + radius * std::sin(angle)));
  }
}
class CloverleafPathTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    // Target path has three leaves with a radius of 5.0
    generateCirclePath(target_path, 5.0, 0.0, 5.0, 50);
    generateCirclePath(target_path, -5.0, 0.0, 5.0, 50);
    generateCirclePath(target_path, 0.0, 5.0, 5.0, 50);

    // Robot trajectory now also travels all three leaves, but with a radius of 4.8
    std::vector<geometry_msgs::msg::Pose> robot_path;
    generateCircleTrajectory(robot_path, 5.0, 0.0, 4.8, 50);
    generateCircleTrajectory(robot_path, -5.0, 0.0, 4.8, 50);
    generateCircleTrajectory(robot_path, 0.0, 5.0, 4.8, 50);
    robot_trajectory = robot_path;
  }
  nav_msgs::msg::Path target_path;
  std::vector<geometry_msgs::msg::Pose> robot_trajectory;
};

class RetracingCircleTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    generateCirclePath(target_path, 0.0, 0.0, 5.0, 50, 0.0, 2.0 * M_PI);
    generateCirclePath(target_path, 0.0, 0.0, 5.0, 50, 2.0 * M_PI, 0.0);
    std::vector<geometry_msgs::msg::Pose> robot_path;
    generateCircleTrajectory(robot_path, 0.0, 0.0, 5.2, 50, 0.0, 2.0 * M_PI);
    generateCircleTrajectory(robot_path, 0.0, 0.0, 5.2, 50, 2.0 * M_PI, 0.0);
    robot_trajectory = robot_path;
  }
  nav_msgs::msg::Path target_path;
  std::vector<geometry_msgs::msg::Pose> robot_trajectory;
};

class ZigZagPathTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    target_path.poses.push_back(createPoseStamped(0.0, 0.0));
    target_path.poses.push_back(createPoseStamped(10.0, 0.0));
    target_path.poses.push_back(createPoseStamped(10.0, 5.0));
    target_path.poses.push_back(createPoseStamped(0.0, 5.0));
    target_path.poses.push_back(createPoseStamped(0.0, 10.0));

    robot_trajectory = {
      createPose(1.0, 0.2), createPose(5.0, 0.2), createPose(9.0, 0.2),
      createPose(9.8, 1.0), createPose(10.2, 2.5), createPose(9.8, 4.0),
      createPose(8.0, 5.2), createPose(5.0, 5.2), createPose(2.0, 5.2),
      createPose(0.2, 6.0), createPose(0.2, 8.0), createPose(0.2, 9.8)
    };
  }
  nav_msgs::msg::Path target_path;
  std::vector<geometry_msgs::msg::Pose> robot_trajectory;
};

class HairpinTurnTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    target_path.poses.push_back(createPoseStamped(0.0, 1.0));
    target_path.poses.push_back(createPoseStamped(10.0, 1.0));
    target_path.poses.push_back(createPoseStamped(10.0, -1.0));
    target_path.poses.push_back(createPoseStamped(0.0, -1.0));

    robot_trajectory = {
      createPose(1.0, 1.2), createPose(3.0, 1.2), createPose(5.0, 1.2),
      createPose(7.0, 1.2), createPose(8.5, 1.0), createPose(9.2, 0.5),
      createPose(9.8, 0.0), createPose(9.8, -0.5), createPose(9.2, -1.0),
      createPose(8.0, -1.2), createPose(6.0, -1.2), createPose(4.0, -1.2),
      createPose(2.0, -1.2)
    };
  }
  nav_msgs::msg::Path target_path;
  std::vector<geometry_msgs::msg::Pose> robot_trajectory;
};

class CuttingCornerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    target_path.poses.push_back(createPoseStamped(0.0, 0.0));
    target_path.poses.push_back(createPoseStamped(10.0, 0.0));
    target_path.poses.push_back(createPoseStamped(10.0, 10.0));

    robot_trajectory = {
      createPose(0.0, 0.2), createPose(2.0, 0.2), createPose(4.0, 0.2),
      createPose(6.0, 0.2), createPose(8.0, 0.2), createPose(9.0, 1.0),
      createPose(9.8, 2.0), createPose(9.8, 4.0), createPose(9.8, 6.0),
      createPose(9.8, 8.0), createPose(9.8, 10.0)
    };
    expected_distances = {0.2, 0.2, 0.2, 0.2, 0.2, 1.0, 0.2, 0.2, 0.2, 0.2, 0.2};
  }
  nav_msgs::msg::Path target_path;
  std::vector<geometry_msgs::msg::Pose> robot_trajectory;
  std::vector<double> expected_distances;
};

class RetracingPathTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    for (int i = 0; i <= 10; ++i) {target_path.poses.push_back(createPoseStamped(i, 0.0));}
    for (int i = 9; i >= 0; --i) {target_path.poses.push_back(createPoseStamped(i, 0.0));}
    for (int i = 0; i <= 10; ++i) {
      robot_trajectory.push_back(createPose(i, 0.5));
    }
    for (int i = 9; i >= 0; --i) {
      robot_trajectory.push_back(createPose(i, 0.5));
    }
  }
  nav_msgs::msg::Path target_path;
  std::vector<geometry_msgs::msg::Pose> robot_trajectory;
};

TEST(PathUtilsTest, EmptyPath)
{
  auto robot_pose = createPose(5.0, 5.0);
  nav_msgs::msg::Path empty_path;

  auto result = nav2_util::distance_from_path(empty_path, robot_pose);
  // Check all fields of the result for empty path
  EXPECT_EQ(result.distance, std::numeric_limits<double>::max());
  EXPECT_EQ(result.closest_segment_index, 0);
}

TEST_F(CuttingCornerTest, TrajectoryCutsCorner)
{
  for (size_t i = 0; i < robot_trajectory.size(); ++i) {
    const auto & robot_pose = robot_trajectory[i];
    auto result = nav2_util::distance_from_path(target_path, robot_pose);
    EXPECT_NEAR(std::abs(result.distance), expected_distances[i], 0.1);
  }
}

TEST_F(RetracingPathTest, TrajectoryFollowsRetracingPath)
{
  const double expected_distance = 0.5;

  for (const auto & robot_pose : robot_trajectory) {
    auto result = nav2_util::distance_from_path(target_path, robot_pose);
    EXPECT_NEAR(std::abs(result.distance), expected_distance, 1e-6);
  }
}

TEST_F(CloverleafPathTest, TrajectoryFollowsCloverleafLoop)
{
  for (const auto & robot_pose : robot_trajectory) {
    auto result = nav2_util::distance_from_path(target_path, robot_pose);
    EXPECT_LT(std::abs(result.distance), 0.25);
  }
}

TEST_F(RetracingCircleTest, TrajectoryFollowsRetracingCircle)
{
  const double expected_distance = 0.2;

  for (const auto & robot_pose : robot_trajectory) {
    auto result = nav2_util::distance_from_path(target_path, robot_pose);
    EXPECT_NEAR(std::abs(result.distance), expected_distance, 0.01);
  }
}

TEST_F(ZigZagPathTest, TrajectoryFollowsZigZagPath)
{
  for (const auto & robot_pose : robot_trajectory) {
    auto result = nav2_util::distance_from_path(target_path, robot_pose);
    EXPECT_LT(std::abs(result.distance), 1.0);
  }
}

TEST_F(HairpinTurnTest, TrajectoryFollowsHairpinTurn)
{
  for (const auto & robot_pose : robot_trajectory) {
    auto result = nav2_util::distance_from_path(target_path, robot_pose);
    EXPECT_LT(std::abs(result.distance), 1.5);
  }
}

class CuttingCornerWindowedTest : public CuttingCornerTest {};

TEST_F(CuttingCornerWindowedTest, WindowedSearch)
{
  size_t start_index = 0;
  const double search_window = 11.0;

  for (size_t i = 0; i < robot_trajectory.size(); ++i) {
    const auto & robot_pose = robot_trajectory[i];
    auto result = nav2_util::distance_from_path(
      target_path, robot_pose, start_index,
      search_window);
    start_index = result.closest_segment_index;
    EXPECT_NEAR(std::abs(result.distance), expected_distances[i], 0.15);
  }
}

class RetracingPathWindowedTest : public RetracingPathTest {};

TEST_F(RetracingPathWindowedTest, WindowedSearch)
{
  const double expected_distance = 0.5;
  const double search_window = 21.0;
  size_t start_index = 0;

  for (size_t i = 0; i < robot_trajectory.size(); ++i) {
    const auto & robot_pose = robot_trajectory[i];
    auto result = nav2_util::distance_from_path(
      target_path, robot_pose, start_index,
      search_window);
    start_index = result.closest_segment_index;
    EXPECT_NEAR(std::abs(result.distance), expected_distance, 1e-6);
  }
}

class ZigZagPathWindowedTest : public ZigZagPathTest {};

TEST_F(ZigZagPathWindowedTest, WindowedSearch)
{
  const double search_window = 12.0;
  size_t start_index = 0;

  for (size_t i = 0; i < robot_trajectory.size(); ++i) {
    const auto & robot_pose = robot_trajectory[i];
    auto result = nav2_util::distance_from_path(
      target_path, robot_pose, start_index,
      search_window);
    start_index = result.closest_segment_index;
    EXPECT_LT(std::abs(result.distance), 1.0);
  }
}

class HairpinTurnWindowedTest : public HairpinTurnTest {};

TEST_F(HairpinTurnWindowedTest, WindowedSearch)
{
  const double search_window = 13.0;
  size_t start_index = 0;

  for (size_t i = 0; i < robot_trajectory.size(); ++i) {
    const auto & robot_pose = robot_trajectory[i];
    auto result = nav2_util::distance_from_path(
      target_path, robot_pose, start_index,
      search_window);
    start_index = result.closest_segment_index;
    EXPECT_LT(std::abs(result.distance), 1.5);
  }
}

TEST(PathUtilsWindowedTest, EdgeCases)
{
  auto robot_pose = createPose(5.0, 5.0);
  nav_msgs::msg::Path test_path;
  test_path.poses.push_back(createPoseStamped(0.0, 0.0));
  test_path.poses.push_back(createPoseStamped(10.0, 0.0));

  auto result = nav2_util::distance_from_path(test_path, robot_pose, 0, 5.0);
  EXPECT_NEAR(std::abs(result.distance), 5.0, 0.01);
}

TEST(PathUtilsTest, FourArgEmptyPath)
{
  nav_msgs::msg::Path empty_path;
  geometry_msgs::msg::Pose robot_pose = createPose(1.0, 1.0);
  auto result = nav2_util::distance_from_path(empty_path, robot_pose, 0, 5.0);

  // Check all fields of the result for empty path
  EXPECT_EQ(result.distance, std::numeric_limits<double>::max());
}

TEST(PathUtilsTest, FourArgSinglePointPath)
{
  nav_msgs::msg::Path path;
  path.poses.push_back(createPoseStamped(2.0, 3.0));
  geometry_msgs::msg::Pose robot_pose = createPose(5.0, 7.0);
  auto result = nav2_util::distance_from_path(path, robot_pose, 0, 5.0);
  // Distance between (5,7) and (2,3) is 5.0
  EXPECT_NEAR(result.distance, 5.0, 1e-6);
  EXPECT_EQ(result.closest_segment_index, 0);
}

TEST(PathUtilsTest, FourArgThrowsOnStartIndexOutOfBounds)
{
  nav_msgs::msg::Path path;
  path.poses.push_back(createPoseStamped(0.0, 0.0));
  path.poses.push_back(createPoseStamped(1.0, 0.0));
  path.poses.push_back(createPoseStamped(2.0, 0.0));  // 3 elements (indices 0, 1, 2)
  geometry_msgs::msg::Pose robot_pose = createPose(0.5, 0.0);

  // start_index is out of bounds (equal to path.poses.size())
  EXPECT_THROW(
    nav2_util::distance_from_path(path, robot_pose, 3, 5.0),  // 3 >= 3
    std::runtime_error);

  // start_index is way out of bounds
  EXPECT_THROW(
    nav2_util::distance_from_path(path, robot_pose, 100, 5.0),  // 100 >= 3
    std::runtime_error);
}

TEST(TransformPathTest, SuccessfulTransform)
{
  rclcpp::init(0, nullptr);
  rclcpp::Node::SharedPtr node_ = std::make_shared<rclcpp::Node>("test_transform_path");
  nav2::TransformManager::SharedPtr transform_manager_ =
    nav2::create_transform_manager(node_);

  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp = rclcpp::Time(0.0);
  tf.header.frame_id = "map";
  tf.child_frame_id = "base_link";
  tf.transform.translation.x = 1.0;
  tf.transform.translation.y = 2.0;
  tf.transform.translation.z = 0.0;
  tf.transform.rotation.w = 1.0;

  transform_manager_->getRawBuffer()->setTransform(tf, "test_authority");
  nav_msgs::msg::Path input_path, transformed_path;
  input_path.header.frame_id = "map";
  input_path.header.stamp = rclcpp::Time(0.0);

  geometry_msgs::msg::PoseStamped pose;
  pose.header = input_path.header;
  pose.pose.position.x = 3.0;
  pose.pose.position.y = 4.0;
  input_path.poses.push_back(pose);

  EXPECT_TRUE(nav2_util::transformPathInTargetFrame(
    input_path, transformed_path, *transform_manager_, "base_link", 1.0));

  EXPECT_EQ(transformed_path.header.frame_id, "base_link");
  EXPECT_EQ(transformed_path.poses.size(), 1u);
  EXPECT_NEAR(transformed_path.poses.front().pose.position.x, 2.0, 1e-3);
  EXPECT_NEAR(transformed_path.poses.front().pose.position.y, 2.0, 1e-3);
  rclcpp::shutdown();
}

TEST(TransformPathTest, PathAlreadyInTargetFrame)
{
  rclcpp::init(0, nullptr);
  rclcpp::Node::SharedPtr node_ = std::make_shared<rclcpp::Node>("test_transform_path");
  nav2::TransformManager::SharedPtr transform_manager_ =
    nav2::create_transform_manager(node_);
  nav_msgs::msg::Path input_path, transformed_path;
  input_path.header.frame_id = "map";

  geometry_msgs::msg::PoseStamped pose;
  pose.header = input_path.header;
  pose.pose.position.x = 1.0;
  pose.pose.position.y = 2.0;
  input_path.poses.push_back(pose);

  EXPECT_TRUE(nav2_util::transformPathInTargetFrame(
    input_path, transformed_path, *transform_manager_, "map", 0.1));

  EXPECT_EQ(transformed_path.header.frame_id, "map");
  EXPECT_EQ(transformed_path.poses.size(), 1u);
  rclcpp::shutdown();
}

TEST(TransformPathTest, MissingTransform)
{
  rclcpp::init(0, nullptr);
  rclcpp::Node::SharedPtr node_ = std::make_shared<rclcpp::Node>("test_transform_path");
  nav2::TransformManager::SharedPtr transform_manager_ =
    nav2::create_transform_manager(node_);
  nav_msgs::msg::Path input_path, transformed_path;
  input_path.header.frame_id = "odom";

  geometry_msgs::msg::PoseStamped pose;
  pose.header = input_path.header;
  pose.pose.position.x = 1.0;
  pose.pose.position.y = 1.0;
  input_path.poses.push_back(pose);

  EXPECT_FALSE(nav2_util::transformPathInTargetFrame(
    input_path, transformed_path, *transform_manager_, "base_link", 0.1));
  rclcpp::shutdown();
}

TEST(TransformPathTest, ZeroStampUsesLatestTransform)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("test_path_zero_stamp");
  auto transform_manager = nav2::create_transform_manager(node);
  const rclcpp::Time now(100, 0, RCL_ROS_TIME);
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = "odom";
  transform.header.stamp = now - rclcpp::Duration::from_seconds(5.0);
  transform.transform.translation.x = 1.0;
  transform.transform.rotation.w = 1.0;
  ASSERT_TRUE(transform_manager->getRawBuffer()->setTransform(transform, "test", false));
  nav_msgs::msg::Path path;
  path.header.frame_id = "odom";
  path.poses.push_back(createPoseStamped(2.0, 0.0));
  nav_msgs::msg::Path output;
  ASSERT_TRUE(nav2_util::transformPathInTargetFrame(
    path, output, *transform_manager, "map", 0.0));
  EXPECT_DOUBLE_EQ(output.poses.front().pose.position.x, 3.0);

  output = nav_msgs::msg::Path();
  transform.header.stamp = now;
  transform.transform.translation.x = 4.0;
  ASSERT_TRUE(transform_manager->getRawBuffer()->setTransform(transform, "test", false));
  ASSERT_TRUE(nav2_util::transformPathInTargetFrame(
    path, output, *transform_manager, "map", 0.0));
  EXPECT_DOUBLE_EQ(output.poses.front().pose.position.x, 6.0);

  output = nav_msgs::msg::Path();
  path.header.stamp = now - rclcpp::Duration::from_seconds(5.0);
  ASSERT_TRUE(nav2_util::transformPathInTargetFrame(
    path, output, *transform_manager, "map", 0.0));
  EXPECT_DOUBLE_EQ(output.poses.front().pose.position.x, 3.0);
  rclcpp::shutdown();
}

TEST(UtilsTests, FindPathInversionTest)
{
  // Straight path, no inversions to be found
  nav_msgs::msg::Path path;
  for (unsigned int i = 0; i != 10; i++) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = i;
    path.poses.push_back(pose);
  }
  EXPECT_EQ(nav2_util::findFirstPathConstraint(path, true, 0.0), 10u);

  // To short to process
  path.poses.erase(path.poses.begin(), path.poses.begin() + 7);
  EXPECT_EQ(nav2_util::findFirstPathConstraint(path, true, 0.0), 3u);

  // Has inversion at index 10, so should return 11 for the first point afterwards
  // 0 1 2 3 4 5 6 7 8 9 10 **9** 8 7 6 5 4 3 2 1
  path.poses.clear();
  for (unsigned int i = 0; i != 10; i++) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = i;
    path.poses.push_back(pose);
  }
  for (unsigned int i = 0; i != 10; i++) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = 10 - i;
    path.poses.push_back(pose);
  }
  EXPECT_EQ(nav2_util::findFirstPathConstraint(path, true, 0.0), 11u);

  // In place rotation
  path.poses.clear();
  for (unsigned int i = 0; i != 10; i++) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = i;
    path.poses.push_back(pose);
  }
  geometry_msgs::msg::PoseStamped last_pose;
  last_pose = path.poses.back();
  tf2::Quaternion q;
  q.setRPY(0, 0, M_PI_2);  // rotate 90 degrees
  last_pose.pose.orientation.x = q.x();
  last_pose.pose.orientation.y = q.y();
  last_pose.pose.orientation.z = q.z();
  last_pose.pose.orientation.w = q.w();
  path.poses.push_back(last_pose);
  last_pose.pose.position.x = 11.0;
  path.poses.push_back(last_pose);
  EXPECT_EQ(nav2_util::findFirstPathConstraint(path, true, 1.57), 10u);

  // Rotation never exceeds threshold (total 0.25 rad)
  path.poses.clear();
  for (unsigned int i = 0; i < 5; i++) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = i;
    path.poses.push_back(pose);
  }
  for (unsigned int i = 0; i < 5; i++) {
    geometry_msgs::msg::PoseStamped pose = path.poses.back();
    pose.pose.position.x = 4.0;
    q.setRPY(0, 0, i * 0.05);
    pose.pose.orientation = tf2::toMsg(q);
    path.poses.push_back(pose);
  }
  EXPECT_EQ(nav2_util::findFirstPathConstraint(path, true, 0.5), path.poses.size());
  // Multiple in-place rotations exceeding threshold after several steps
  path.poses.clear();
  for (unsigned int i = 0; i < 5; i++) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = i;
    path.poses.push_back(pose);
  }
  // In-place rotation sequence: small rotation 3 times
  for (unsigned int i = 0; i < 3; i++) {
    geometry_msgs::msg::PoseStamped pose = path.poses.back();
    pose.pose.position.x = 4.0;  // No translation
    q.setRPY(0, 0, (i + 1) * (M_PI / 6.0));
    pose.pose.orientation = tf2::toMsg(q);
    path.poses.push_back(pose);
  }
  EXPECT_EQ(nav2_util::findFirstPathConstraint(path, true, 1.5), 7u);
  // Now combine rotation and inversion
  path.poses.clear();
  for (unsigned int i = 0; i < 5; i++) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = i;
    path.poses.push_back(pose);
  }
  // In place rotation
  for (unsigned int i = 0; i < 2; i++) {
    geometry_msgs::msg::PoseStamped pose = path.poses.back();
    q.setRPY(0, 0, (i + 1) * M_PI_4 / 2.0);  // small steps: 22.5°, 45° (total 0.78rad accumulated)
    pose.pose.orientation = tf2::toMsg(q);
    path.poses.push_back(pose);
  }
  // Inversion
  for (unsigned int i = 0; i < 3; i++) {
    geometry_msgs::msg::PoseStamped pose = path.poses.back();
    pose.pose.position.x -= 1.0;  // reversing direction
    path.poses.push_back(pose);
  }
  EXPECT_EQ(nav2_util::findFirstPathConstraint(path, true, 0.7), 6u);
}

TEST(UtilsTests, RemovePosesAfterPathInversionTest)
{
  nav_msgs::msg::Path path;
  // straight path
  for (unsigned int i = 0; i != 10; i++) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = i;
    path.poses.push_back(pose);
  }
  EXPECT_EQ(nav2_util::removePosesAfterFirstConstraint(path, true, 0.0), 0u);

  // try empty path
  path.poses.clear();
  EXPECT_EQ(nav2_util::removePosesAfterFirstConstraint(path, true, 0.0), 0u);

  // cusping path
  for (unsigned int i = 0; i != 10; i++) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = i;
    path.poses.push_back(pose);
  }
  for (unsigned int i = 0; i != 10; i++) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = 10 - i;
    path.poses.push_back(pose);
  }
  EXPECT_EQ(nav2_util::removePosesAfterFirstConstraint(path, true, 0.0), 11u);
  // Check to see if removed
  EXPECT_EQ(path.poses.size(), 11u);
  EXPECT_EQ(path.poses.back().pose.position.x, 10);
}

TEST(UtilsTests, IsPathOrGoalUpdatedTest)
{
  auto makePose = [](double x, double y) {
      geometry_msgs::msg::PoseStamped pose;
      pose.pose.position.x = x;
      pose.pose.position.y = y;
      pose.pose.position.z = 0.0;
      return pose;
    };

  // Same end pose but different size
  nav_msgs::msg::Path old_path, new_path;
  old_path.poses.push_back(makePose(0.0, 0.0));
  old_path.poses.push_back(makePose(1.0, 1.0));
  new_path.poses.push_back(makePose(0.0, 0.0));
  new_path.poses.push_back(makePose(0.5, 0.5));
  new_path.poses.push_back(makePose(1.0, 1.0));
  EXPECT_TRUE(nav2_util::isPathUpdated(old_path, new_path));
  EXPECT_FALSE(nav2_util::isGoalUpdated(old_path, new_path));

  // Same size and same end pose
  old_path.poses.clear();
  new_path.poses.clear();
  old_path.poses.push_back(makePose(0.0, 0.0));
  old_path.poses.push_back(makePose(1.0, 1.0));
  new_path.poses.push_back(makePose(0.0, 0.0));
  new_path.poses.push_back(makePose(1.0, 1.0));
  EXPECT_FALSE(nav2_util::isPathUpdated(old_path, new_path));
  EXPECT_FALSE(nav2_util::isGoalUpdated(old_path, new_path));

  // Different end pose
  old_path.poses.clear();
  new_path.poses.clear();
  old_path.poses.push_back(makePose(0.0, 0.0));
  old_path.poses.push_back(makePose(1.0, 1.0));
  new_path.poses.push_back(makePose(0.0, 0.0));
  new_path.poses.push_back(makePose(2.0, 2.0));
  EXPECT_FALSE(nav2_util::isPathUpdated(old_path, new_path));
  EXPECT_TRUE(nav2_util::isGoalUpdated(old_path, new_path));
}

TEST(UtilsTests, InterpolateLineTest)
{
  geometry_msgs::msg::Pose start, end;
  start.position.x = 10.0;
  start.position.y = 10.0;
  end.position.x = 20.0;
  end.position.y = 20.0;
  nav_msgs::msg::Path path;
  nav2_util::interpolateLine(start, end, 0.05, path);

  EXPECT_EQ(path.poses.size(), 283u);  // regular density, start included and end left out
  for (const auto & pose : path.poses) {
    // Each pose faces along the line
    EXPECT_NEAR(tf2::getYaw(pose.pose.orientation), M_PI / 4.0, 1e-6);
  }
  for (unsigned int i = 0; i != path.poses.size() - 1; i++) {
    // Check its always closer than the requested density
    EXPECT_LT(
      std::hypot(
        path.poses[i].pose.position.x - path.poses[i + 1].pose.position.x,
        path.poses[i].pose.position.y - path.poses[i + 1].pose.position.y), 0.05);
  }
}

TEST(UtilsTests, InterpolateZeroLengthLineTest)
{
  geometry_msgs::msg::Pose start, end;
  start.position.x = 10.0;
  start.position.y = 10.0;
  end.position.x = 10.0;
  end.position.y = 10.0;
  nav_msgs::msg::Path path;
  nav2_util::interpolateLine(start, end, 0.05, path);
  EXPECT_TRUE(path.poses.empty());
}
