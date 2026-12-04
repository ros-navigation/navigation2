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
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/transform.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "tf2/time.hpp"
#include "tf2/transform_datatypes.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer_interface.hpp"

namespace nav2
{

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
