// Copyright (c) 2019 Intel Corporation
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

#include <string>
#include <vector>
#include <memory>

#include "nav2_ros_common/tf_manager.hpp"
#include "nav2_costmap_2d/footprint_subscriber.hpp"
#include "nav2_ros_common/validate_messages.hpp"
#include "tf2/utils.hpp"

namespace nav2_costmap_2d
{

bool
FootprintSubscriber::getFootprintRaw(
  std::vector<geometry_msgs::msg::Point> & footprint,
  std_msgs::msg::Header & footprint_header)
{
  if (!footprint_received_.load()) {
    return false;
  }

#ifdef __cpp_lib_atomic_shared_ptr
  auto current_footprint = footprint_.load();
#else
  auto current_footprint = std::atomic_load(&footprint_);
#endif
  if (!current_footprint) {
    return false;
  }

  footprint = toPointVector(current_footprint->polygon);
  footprint_header = current_footprint->header;

  return true;
}

bool
FootprintSubscriber::getFootprintInRobotFrame(
  std::vector<geometry_msgs::msg::Point> & footprint,
  std_msgs::msg::Header & footprint_header)
{
  if (!getFootprintRaw(footprint, footprint_header)) {
    return false;
  }

  geometry_msgs::msg::PoseStamped current_pose;
  std::string tf_error_details;
  const auto current_pose_transform = tf_manager_.getStampedTransform(
    footprint_header.frame_id, robot_base_frame_, rclcpp::Time(footprint_header.stamp),
    transform_tolerance_, &tf_error_details);
  if (!current_pose_transform) {
    RCLCPP_ERROR(logger_, "Failed to transform footprint into robot frame: %s",
      tf_error_details.c_str());
    return false;
  }
  current_pose = tf_manager_.transformToPoseStamped(*current_pose_transform);

  double x = current_pose.pose.position.x;
  double y = current_pose.pose.position.y;
  double theta = tf2::getYaw(current_pose.pose.orientation);

  std::vector<geometry_msgs::msg::Point> temp;
  transformFootprint(-x, -y, 0, footprint, temp);
  transformFootprint(0, 0, -theta, temp, footprint);

  footprint_header.frame_id = robot_base_frame_;
  footprint_header.stamp = current_pose.header.stamp;

  return true;
}

void
FootprintSubscriber::footprint_callback(
  const geometry_msgs::msg::PolygonStamped::ConstSharedPtr & msg)
{
  if (!nav2::validateMsg(*msg)) {
    RCLCPP_ERROR(logger_, "Received footprint message is malformed. Rejecting.");
    return;
  }

#ifdef __cpp_lib_atomic_shared_ptr
  footprint_.store(msg);
#else
  std::atomic_store(&footprint_, msg);
#endif
  if (!footprint_received_.load()) {
    footprint_received_.store(true);
  }
}

}  // namespace nav2_costmap_2d
