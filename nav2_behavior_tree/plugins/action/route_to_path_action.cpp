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

#include <string>

#include "nav2_util/path_utils.hpp"

#include "nav2_behavior_tree/plugins/action/route_to_path_action.hpp"

namespace nav2_behavior_tree
{

RouteToPath::RouteToPath(
  const std::string & name,
  const BT::NodeConfiguration & conf)
: BT::ActionNodeBase(name, conf)
{
}

void RouteToPath::initialize()
{
  auto node = config().blackboard->get<nav2::LifecycleNode::SharedPtr>("node");
  logger_ = node->get_logger();
  clock_ = node->get_clock();
}

BT::NodeStatus RouteToPath::tick()
{
  if (!BT::isStatusActive(status())) {
    initialize();
  }

  nav2_msgs::msg::Route route;
  if (!getInput("route", route) || route.nodes.empty()) {
    RCLCPP_ERROR(logger_, "RouteToPath: route is not set or has no nodes.");
    return BT::NodeStatus::FAILURE;
  }

  double density = 0.05;
  getInput("path_density", density);
  if (density <= 0.0) {
    RCLCPP_ERROR(
      logger_, "RouteToPath: path_density must be positive, got %f.", density);
    return BT::NodeStatus::FAILURE;
  }

  nav_msgs::msg::Path path;
  path.header.frame_id = route.header.frame_id;
  path.header.stamp = clock_->now();

  geometry_msgs::msg::Pose start, end;
  for (size_t i = 0; i + 1 < route.nodes.size(); ++i) {
    start.position = route.nodes[i].position;
    end.position = route.nodes[i + 1].position;
    nav2_util::interpolateLine(start, end, density, path);
  }

  // Each line leaves out its end, so add the last node. It faces the same way as the pose
  // before it, or keeps the default orientation if all nodes are at the same position
  geometry_msgs::msg::PoseStamped last;
  last.pose.position = route.nodes.back().position;
  if (!path.poses.empty()) {
    last.pose.orientation = path.poses.back().pose.orientation;
  }
  path.poses.push_back(last);

  for (auto & pose : path.poses) {
    pose.header = path.header;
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
