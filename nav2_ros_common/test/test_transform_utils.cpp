// Copyright (c) 2026 Joshua Wallace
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

#include "gtest/gtest.h"
#include "nav2_ros_common/transform_utils.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

// A quarter turn about z, then a translation of (1, 2, 3)
geometry_msgs::msg::TransformStamped makeTransform()
{
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.header.stamp.sec = 5;
  transform.child_frame_id = "base_link";
  transform.transform.translation.x = 1.0;
  transform.transform.translation.y = 2.0;
  transform.transform.translation.z = 3.0;
  transform.transform.rotation.z = std::sqrt(0.5);
  transform.transform.rotation.w = std::sqrt(0.5);
  return transform;
}

void expectPoint(const geometry_msgs::msg::Point & point, double x, double y, double z)
{
  EXPECT_NEAR(point.x, x, 1e-6);
  EXPECT_NEAR(point.y, y, 1e-6);
  EXPECT_NEAR(point.z, z, 1e-6);
}

void expectYaw90(const geometry_msgs::msg::Quaternion & q)
{
  EXPECT_NEAR(q.x, 0.0, 1e-6);
  EXPECT_NEAR(q.y, 0.0, 1e-6);
  EXPECT_NEAR(q.z, std::sqrt(0.5), 1e-6);
  EXPECT_NEAR(q.w, std::sqrt(0.5), 1e-6);
}

TEST(TransformUtils, PointAndPose)
{
  const auto transform = makeTransform();

  geometry_msgs::msg::Point point;
  point.x = 1.0;
  nav2::doTransform(point, point, transform);  // in place
  expectPoint(point, 1.0, 3.0, 3.0);

  geometry_msgs::msg::Pose pose, pose_out;
  pose.position.x = 1.0;
  pose.orientation.w = 1.0;
  nav2::doTransform(pose, pose_out, transform);
  expectPoint(pose_out.position, 1.0, 3.0, 3.0);
  expectYaw90(pose_out.orientation);
}

TEST(TransformUtils, StampedTypesTakeTransformHeader)
{
  const auto transform = makeTransform();

  geometry_msgs::msg::PointStamped point;
  point.point.x = 1.0;
  nav2::doTransform(point, point, transform);
  expectPoint(point.point, 1.0, 3.0, 3.0);
  EXPECT_EQ(point.header, transform.header);

  geometry_msgs::msg::PoseStamped pose;
  pose.pose.position.x = 1.0;
  pose.pose.orientation.w = 1.0;
  nav2::doTransform(pose, pose, transform);
  expectPoint(pose.pose.position, 1.0, 3.0, 3.0);
  expectYaw90(pose.pose.orientation);
  EXPECT_EQ(pose.header, transform.header);

  geometry_msgs::msg::QuaternionStamped quaternion;
  quaternion.quaternion.w = 1.0;
  nav2::doTransform(quaternion, quaternion, transform);
  expectYaw90(quaternion.quaternion);
  EXPECT_EQ(quaternion.header, transform.header);

  geometry_msgs::msg::PolygonStamped polygon, polygon_out;
  polygon.polygon.points.resize(1);
  polygon.polygon.points[0].x = 1.0f;
  nav2::doTransform(polygon, polygon_out, transform);
  ASSERT_EQ(polygon_out.polygon.points.size(), 1u);
  EXPECT_NEAR(polygon_out.polygon.points[0].x, 1.0f, 1e-6);
  EXPECT_NEAR(polygon_out.polygon.points[0].y, 3.0f, 1e-6);
  EXPECT_NEAR(polygon_out.polygon.points[0].z, 3.0f, 1e-6);
  EXPECT_EQ(polygon_out.header, transform.header);
}

TEST(TransformUtils, PointCloud)
{
  const auto transform = makeTransform();

  sensor_msgs::msg::PointCloud2 cloud, cloud_out;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(1);
  *sensor_msgs::PointCloud2Iterator<float>(cloud, "x") = 1.0f;
  *sensor_msgs::PointCloud2Iterator<float>(cloud, "y") = 0.0f;
  *sensor_msgs::PointCloud2Iterator<float>(cloud, "z") = 0.0f;

  nav2::doTransform(cloud, cloud_out, transform);
  EXPECT_NEAR(*sensor_msgs::PointCloud2Iterator<float>(cloud_out, "x"), 1.0f, 1e-6);
  EXPECT_NEAR(*sensor_msgs::PointCloud2Iterator<float>(cloud_out, "y"), 3.0f, 1e-6);
  EXPECT_NEAR(*sensor_msgs::PointCloud2Iterator<float>(cloud_out, "z"), 3.0f, 1e-6);
  EXPECT_EQ(cloud_out.header, transform.header);
}

TEST(TransformUtils, GetYaw)
{
  geometry_msgs::msg::Quaternion orientation;
  orientation.w = 1.0;
  EXPECT_NEAR(nav2::getYaw(orientation), 0.0, 1e-9);

  orientation.z = std::sqrt(0.5);
  orientation.w = std::sqrt(0.5);
  EXPECT_NEAR(nav2::getYaw(orientation), M_PI_2, 1e-9);

  orientation.z = -std::sqrt(0.5);
  EXPECT_NEAR(nav2::getYaw(orientation), -M_PI_2, 1e-9);
}

TEST(TransformUtils, OrientationAroundZAxis)
{
  for (const double yaw : {0.0, 0.5, -2.0, 3.0}) {
    const auto orientation = nav2::orientationAroundZAxis(yaw);
    EXPECT_NEAR(orientation.x, 0.0, 1e-9);
    EXPECT_NEAR(orientation.y, 0.0, 1e-9);
    EXPECT_NEAR(nav2::getYaw(orientation), yaw, 1e-9);
  }
}

TEST(TransformUtils, MessageConversionsRoundTrip)
{
  const auto transform = makeTransform();

  tf2::Stamped<tf2::Transform> stamped;
  nav2::fromMsg(transform, stamped);
  EXPECT_EQ(stamped.frame_id_, transform.header.frame_id);

  tf2::Transform tf_transform;
  nav2::fromMsg(transform.transform, tf_transform);
  const auto msg = nav2::toMsg(tf_transform);
  EXPECT_NEAR(msg.translation.x, 1.0, 1e-9);
  expectYaw90(msg.rotation);

  geometry_msgs::msg::Pose pose;
  nav2::toMsg(tf_transform, pose);
  expectPoint(pose.position, 1.0, 2.0, 3.0);

  tf2::Quaternion quaternion;
  nav2::fromMsg(transform.transform.rotation, quaternion);
  expectYaw90(nav2::toMsg(quaternion));

  EXPECT_EQ(nav2::toMsg(nav2::fromMsg(transform.header.stamp)), transform.header.stamp);
}

TEST(TransformUtils, Tf2Helpers)
{
  const auto transform = makeTransform();

  tf2::Quaternion quaternion;
  nav2::fromMsg(transform.transform.rotation, quaternion);
  EXPECT_NEAR(nav2::getYaw(quaternion), M_PI_2, 1e-9);

  EXPECT_EQ(nav2::getIdentityTransform(), tf2::Transform::getIdentity());
  EXPECT_EQ(nav2::durationFromSec(1.5), std::chrono::milliseconds(1500));

  geometry_msgs::msg::Pose pose;
  pose.position.x = 4.0;
  pose.orientation.w = 1.0;
  tf2::Transform tf_pose;
  nav2::fromMsg(pose, tf_pose);
  EXPECT_NEAR(tf_pose.getOrigin().x(), 4.0, 1e-9);
}
