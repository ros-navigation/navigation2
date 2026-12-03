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

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/quaternion_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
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

}  // namespace nav2

#endif  // NAV2_ROS_COMMON__TRANSFORM_UTILS_HPP_
