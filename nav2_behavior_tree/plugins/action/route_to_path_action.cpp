// Copyright (c) 2026 Hello Robot Inc. (Ola Ghattas)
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

#include <algorithm>
#include <cmath>
#include <string>

#include "nav2_util/geometry_utils.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"

#include "nav2_behavior_tree/plugins/action/route_to_path_action.hpp"

namespace nav2_behavior_tree
{

namespace
{
// Lines shorter than this have no heading and are skipped
constexpr double kMinSegmentLength = 1e-3;
}  // namespace

RouteToPath::RouteToPath(
  const std::string & name,
  const BT::NodeConfiguration & conf)
: BT::ActionNodeBase(name, conf)
{
}

BT::NodeStatus RouteToPath::tick()
{
  setStatus(BT::NodeStatus::RUNNING);

  auto node = config().blackboard->get<nav2::LifecycleNode::SharedPtr>("node");

  nav2_msgs::msg::Route route;
  if (!getInput("route", route) || route.nodes.empty()) {
    RCLCPP_ERROR(node->get_logger(), "RouteToPath: route is not set or has no nodes.");
    return BT::NodeStatus::FAILURE;
  }

  double density = 0.05;
  getInput("path_density", density);
  if (density <= 0.0) {
    RCLCPP_ERROR(
      node->get_logger(), "RouteToPath: path_density must be positive, got %f.", density);
    return BT::NodeStatus::FAILURE;
  }

  nav_msgs::msg::Path path;
  path.header.frame_id = route.header.frame_id;
  path.header.stamp = node->now();

  auto addPose = [&](double x, double y, const geometry_msgs::msg::Quaternion & orientation) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = x;
      pose.pose.position.y = y;
      pose.pose.orientation = orientation;
      path.poses.push_back(pose);
    };

  const auto * start = &route.nodes.front().position;
  for (size_t i = 1; i < route.nodes.size(); ++i) {
    const auto & end = route.nodes[i].position;
    const double dx = end.x - start->x;
    const double dy = end.y - start->y;
    const double length = std::hypot(dx, dy);
    if (length <= kMinSegmentLength) {
      continue;
    }
    const auto orientation =
      nav2_util::geometry_utils::orientationAroundZAxis(std::atan2(dy, dx));

    // Evenly spaced poses, including start and end
    const size_t num_steps = std::max<size_t>(
      1, static_cast<size_t>(std::ceil(length / density)));

    // Each line after the first starts on the previous line's last pose
    for (size_t step = (path.poses.empty() ? 0 : 1); step <= num_steps; ++step) {
      const double ratio = static_cast<double>(step) / static_cast<double>(num_steps);
      addPose(start->x + ratio * dx, start->y + ratio * dy, orientation);
    }
    start = &end;
  }

  // All nodes at the same position
  if (path.poses.empty()) {
    geometry_msgs::msg::Quaternion identity;
    identity.w = 1.0;
    addPose(start->x, start->y, identity);
  }

  setOutput("path", path);
  return BT::NodeStatus::SUCCESS;
}

}  // namespace nav2_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<nav2_behavior_tree::RouteToPath>("RouteToPath");
}
