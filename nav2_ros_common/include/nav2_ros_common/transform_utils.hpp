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

#ifndef NAV2_ROS_COMMON__TRANSFORM_UTILS_HPP_
#define NAV2_ROS_COMMON__TRANSFORM_UTILS_HPP_

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/quaternion_stamped.hpp"
#include "geometry_msgs/msg/transform.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "tf2/time.hpp"
#include "tf2/transform_datatypes.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer_interface.hpp"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

namespace nav2
{

/**
 * @brief Apply a transform to a message. data_in and data_out may be the same object.
 *
 * For stamped types and point clouds, the output header is taken from the transform.
 * Each supported type has its own overload, so this lists what the implementation must provide.
 *
 * @param data_in Data to transform
 * @param data_out Transformed data
 * @param transform Transform to apply
 */
inline void doTransform(
  const geometry_msgs::msg::Point & data_in, geometry_msgs::msg::Point & data_out,
  const geometry_msgs::msg::TransformStamped & transform)
{
  tf2::doTransform(data_in, data_out, transform);
}

inline void doTransform(
  const geometry_msgs::msg::PointStamped & data_in, geometry_msgs::msg::PointStamped & data_out,
  const geometry_msgs::msg::TransformStamped & transform)
{
  tf2::doTransform(data_in, data_out, transform);
}

inline void doTransform(
  const geometry_msgs::msg::Pose & data_in, geometry_msgs::msg::Pose & data_out,
  const geometry_msgs::msg::TransformStamped & transform)
{
  tf2::doTransform(data_in, data_out, transform);
}

inline void doTransform(
  const geometry_msgs::msg::PoseStamped & data_in, geometry_msgs::msg::PoseStamped & data_out,
  const geometry_msgs::msg::TransformStamped & transform)
{
  tf2::doTransform(data_in, data_out, transform);
}

inline void doTransform(
  const geometry_msgs::msg::QuaternionStamped & data_in,
  geometry_msgs::msg::QuaternionStamped & data_out,
  const geometry_msgs::msg::TransformStamped & transform)
{
  tf2::doTransform(data_in, data_out, transform);
}

inline void doTransform(
  const geometry_msgs::msg::PolygonStamped & data_in,
  geometry_msgs::msg::PolygonStamped & data_out,
  const geometry_msgs::msg::TransformStamped & transform)
{
  tf2::doTransform(data_in, data_out, transform);
}

inline void doTransform(
  const sensor_msgs::msg::PointCloud2 & data_in, sensor_msgs::msg::PointCloud2 & data_out,
  const geometry_msgs::msg::TransformStamped & transform)
{
  tf2::doTransform(data_in, data_out, transform);
}

/**
 * @brief Get the yaw (rotation about z) of an orientation
 * @param orientation Orientation to read
 * @return Yaw in radians
 */
inline double getYaw(const geometry_msgs::msg::Quaternion & orientation)
{
  return tf2::getYaw(orientation);
}

/**
 * @brief Get a geometry_msgs Quaternion from a yaw angle
 * @param angle Yaw angle in radians
 * @return Orientation rotated by the angle about the z axis
 */
inline geometry_msgs::msg::Quaternion orientationAroundZAxis(double angle)
{
  tf2::Quaternion q;
  q.setRPY(0, 0, angle);  // void returning function
  return tf2::toMsg(q);
}

inline double getYaw(const tf2::Quaternion & orientation)
{
  return tf2::getYaw(orientation);
}

inline tf2::Transform getIdentityTransform()
{
  return tf2::Transform::getIdentity();
}

inline tf2::Duration durationFromSec(double seconds)
{
  return tf2::durationFromSec(seconds);
}

// Conversions between messages and tf2 types. These still expose tf2 types to callers.

inline geometry_msgs::msg::Quaternion toMsg(const tf2::Quaternion & quaternion)
{
  return tf2::toMsg(quaternion);
}

inline geometry_msgs::msg::Transform toMsg(const tf2::Transform & transform)
{
  return tf2::toMsg(transform);
}

inline void toMsg(const tf2::Transform & transform, geometry_msgs::msg::Pose & pose)
{
  tf2::toMsg(transform, pose);
}

inline builtin_interfaces::msg::Time toMsg(const tf2::TimePoint & time)
{
  return tf2_ros::toMsg(time);
}

inline void fromMsg(const geometry_msgs::msg::Quaternion & msg, tf2::Quaternion & quaternion)
{
  tf2::fromMsg(msg, quaternion);
}

inline void fromMsg(const geometry_msgs::msg::Transform & msg, tf2::Transform & transform)
{
  tf2::fromMsg(msg, transform);
}

inline void fromMsg(const geometry_msgs::msg::Pose & msg, tf2::Transform & transform)
{
  tf2::fromMsg(msg, transform);
}

inline void fromMsg(
  const geometry_msgs::msg::TransformStamped & msg, tf2::Stamped<tf2::Transform> & transform)
{
  tf2::fromMsg(msg, transform);
}

inline tf2::TimePoint fromMsg(const builtin_interfaces::msg::Time & time)
{
  return tf2_ros::fromMsg(time);
}

}  // namespace nav2

#endif  // NAV2_ROS_COMMON__TRANSFORM_UTILS_HPP_
