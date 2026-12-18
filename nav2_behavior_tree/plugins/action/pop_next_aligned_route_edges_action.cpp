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

#include <cmath>
#include <string>

#include "angles/angles.h"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_behavior_tree/bt_utils.hpp"

#include "nav2_behavior_tree/plugins/action/pop_next_aligned_route_edges_action.hpp"

namespace nav2_behavior_tree
{

namespace
{
double segmentHeading(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b)
{
  return std::atan2(b.y - a.y, b.x - a.x);
}
}  // namespace

PopNextAlignedRouteEdges::PopNextAlignedRouteEdges(
  const std::string & name,
  const BT::NodeConfiguration & conf)
: BT::ActionNodeBase(name, conf)
{
}

void PopNextAlignedRouteEdges::halt()
{
  route_ = nav2_msgs::msg::Route();
  has_route_ = false;
  approach_checked_ = false;
  next_edge_idx_ = 0;
}

void PopNextAlignedRouteEdges::updateRoute(const nav2_msgs::msg::Route & route)
{
  // A route recomputed while driving, with the same edges ahead, is the stored route with
  // some edges removed from its start. Restarting from its first edge would send the robot
  // back to edges it already drove, so shift the index to keep the place in the route instead.
  // If the new route also removed edges not output yet, shifting would skip them, so restart.
  if (has_route_) {
    const auto removed = BT::countEdgesRemovedFromRouteStart(route_, route);
    if (removed && *removed <= next_edge_idx_) {
      route_ = route;
      next_edge_idx_ -= *removed;
      return;
    }
  }

  route_ = route;
  has_route_ = true;
  approach_checked_ = false;
  next_edge_idx_ = 0;
}

void PopNextAlignedRouteEdges::appendEdge(
  nav2_msgs::msg::Route & next_route_segment,
  size_t edge_idx) const
{
  // Routes have one more node than edges, so edge i ends on node i + 1
  next_route_segment.edges.push_back(route_.edges[edge_idx]);
  next_route_segment.nodes.push_back(route_.nodes[edge_idx + 1]);
}

void PopNextAlignedRouteEdges::appendAlignedEdges(
  nav2_msgs::msg::Route & next_route_segment,
  double edge_alignment_threshold)
{
  if (edge_alignment_threshold <= 0.0) {
    return;
  }

  while (next_edge_idx_ < route_.edges.size()) {
    const auto & edge = route_.edges[next_edge_idx_];
    const auto & last = next_route_segment.edges.back();
    const double turn = angles::shortest_angular_distance(
      segmentHeading(last.start, last.end), segmentHeading(edge.start, edge.end));
    if (std::fabs(turn) > edge_alignment_threshold) {
      return;
    }

    appendEdge(next_route_segment, next_edge_idx_);
    ++next_edge_idx_;
  }
}

void PopNextAlignedRouteEdges::initialize()
{
  auto node = config().blackboard->get<nav2::LifecycleNode::SharedPtr>("node");
  logger_ = node->get_logger();
}

BT::NodeStatus PopNextAlignedRouteEdges::tick()
{
  if (!BT::isStatusActive(status())) {
    initialize();
  }

  setOutput("route_complete", false);

  // Keep the last route if the input is empty
  nav2_msgs::msg::Route route;
  if (getInput("route", route) && !route.nodes.empty()) {
    updateRoute(route);
  }

  if (!has_route_) {
    return BT::NodeStatus::RUNNING;
  }

  double node_tolerance = 0.25;
  getInput("node_tolerance", node_tolerance);

  double edge_alignment_threshold = 0.26;
  getInput("edge_alignment_threshold", edge_alignment_threshold);

  nav2_msgs::msg::Route next_route_segment;
  next_route_segment.header = route_.header;

  // If the robot is not on its first node, append a route segment from the robot's start position
  // to the route start node.
  if (!approach_checked_) {
    geometry_msgs::msg::PoseStamped current_pose;
    if (!getInput("current_pose", current_pose)) {
      RCLCPP_ERROR(logger_, "PopNextAlignedRouteEdges: current_pose is not set.");
      return BT::NodeStatus::FAILURE;
    }
    if (current_pose.header.frame_id != route_.header.frame_id) {
      RCLCPP_ERROR(
        logger_,
        "PopNextAlignedRouteEdges: current_pose frame '%s' does not match route frame '%s'.",
        current_pose.header.frame_id.c_str(), route_.header.frame_id.c_str());
      return BT::NodeStatus::FAILURE;
    }
    approach_checked_ = true;

    const auto & robot = current_pose.pose.position;
    const auto & first_node = route_.nodes.front();
    const double dist = nav2_util::geometry_utils::euclidean_distance(robot, first_node.position);
    if (dist > node_tolerance) {
      nav2_msgs::msg::RouteEdge approach;
      approach.start = robot;
      approach.end = first_node.position;
      nav2_msgs::msg::RouteNode robot_node;
      robot_node.position = robot;
      next_route_segment.nodes = {robot_node, first_node};
      next_route_segment.edges = {approach};
    }
  }

  if (next_route_segment.edges.empty()) {
    if (next_edge_idx_ >= route_.edges.size()) {
      setOutput("route_complete", true);
      return BT::NodeStatus::FAILURE;
    }

    next_route_segment.nodes.push_back(route_.nodes[next_edge_idx_]);
    appendEdge(next_route_segment, next_edge_idx_);
    ++next_edge_idx_;
  }

  appendAlignedEdges(next_route_segment, edge_alignment_threshold);

  const auto & first_edge = next_route_segment.edges.front();
  setOutput("next_route_segment", next_route_segment);
  setOutput("heading", segmentHeading(first_edge.start, first_edge.end));
  setOutput("followed_route", route_);
  return BT::NodeStatus::SUCCESS;
}

}  // namespace nav2_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<nav2_behavior_tree::PopNextAlignedRouteEdges>(
    "PopNextAlignedRouteEdges");
}
