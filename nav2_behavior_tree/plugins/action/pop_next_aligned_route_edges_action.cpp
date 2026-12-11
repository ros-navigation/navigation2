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
#include "nav2_ros_common/lifecycle_node.hpp"

#include "nav2_behavior_tree/plugins/action/pop_next_aligned_route_edges_action.hpp"

namespace nav2_behavior_tree
{

namespace
{
// Edges shorter than this have no heading and are skipped
constexpr double kMinSegmentLength = 1e-3;

double segmentHeading(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b)
{
  return std::atan2(b.y - a.y, b.x - a.x);
}

nav2_msgs::msg::RouteNode makeNode(const geometry_msgs::msg::Point & position)
{
  nav2_msgs::msg::RouteNode node;
  node.position = position;
  return node;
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
  // A new or rerouted route has a new stamp
  if (has_route_ && route.header.stamp == route_.header.stamp) {
    return;
  }

  route_ = route;
  has_route_ = true;
  approach_checked_ = false;
  next_edge_idx_ = 0;
}

void PopNextAlignedRouteEdges::skipZeroLengthEdges()
{
  while (next_edge_idx_ < route_.edges.size()) {
    const auto & edge = route_.edges[next_edge_idx_];
    if (nav2_util::geometry_utils::euclidean_distance(edge.start, edge.end) > kMinSegmentLength) {
      return;
    }
    ++next_edge_idx_;
  }
}

void PopNextAlignedRouteEdges::appendEdge(
  nav2_msgs::msg::Route & next_edges,
  size_t edge_idx) const
{
  const auto & edge = route_.edges[edge_idx];
  next_edges.edges.push_back(edge);

  // Use the route's node if the route has one node per edge end
  if (route_.nodes.size() == route_.edges.size() + 1) {
    next_edges.nodes.push_back(route_.nodes[edge_idx + 1]);
  } else {
    next_edges.nodes.push_back(makeNode(edge.end));
  }
}

void PopNextAlignedRouteEdges::appendAlignedEdges(
  nav2_msgs::msg::Route & next_edges,
  double max_merge_angle)
{
  if (max_merge_angle <= 0.0) {
    return;
  }

  while (true) {
    skipZeroLengthEdges();
    if (next_edge_idx_ >= route_.edges.size()) {
      return;
    }

    const auto & edge = route_.edges[next_edge_idx_];
    const auto & last = next_edges.edges.back();
    if (nav2_util::geometry_utils::euclidean_distance(last.end, edge.start) > kMinSegmentLength) {
      return;
    }

    const double turn = angles::shortest_angular_distance(
      segmentHeading(last.start, last.end), segmentHeading(edge.start, edge.end));
    if (std::fabs(turn) > max_merge_angle) {
      return;
    }

    appendEdge(next_edges, next_edge_idx_);
    ++next_edge_idx_;
  }
}

BT::NodeStatus PopNextAlignedRouteEdges::tick()
{
  setStatus(BT::NodeStatus::RUNNING);
  setOutput("route_complete", false);

  auto node = config().blackboard->get<nav2::LifecycleNode::SharedPtr>("node");

  // Keep the last route if the input is empty
  nav2_msgs::msg::Route route;
  if (getInput("route", route) && !route.nodes.empty()) {
    updateRoute(route);
  }

  if (!has_route_) {
    return BT::NodeStatus::RUNNING;
  }

  double node_tolerance = 0.1;
  getInput("node_tolerance", node_tolerance);

  double max_merge_angle = 0.0;
  getInput("max_merge_angle", max_merge_angle);

  nav2_msgs::msg::Route next_edges;
  next_edges.header = route_.header;

  // Drive to the route's first node if the robot is not on it
  if (!approach_checked_) {
    geometry_msgs::msg::PoseStamped current_pose;
    if (!getInput("current_pose", current_pose)) {
      RCLCPP_ERROR(node->get_logger(), "PopNextAlignedRouteEdges: current_pose is not set.");
      return BT::NodeStatus::FAILURE;
    }
    if (current_pose.header.frame_id != route_.header.frame_id) {
      RCLCPP_ERROR(
        node->get_logger(),
        "PopNextAlignedRouteEdges: current_pose frame '%s' does not match route frame '%s'.",
        current_pose.header.frame_id.c_str(), route_.header.frame_id.c_str());
      return BT::NodeStatus::FAILURE;
    }
    approach_checked_ = true;

    const auto & robot = current_pose.pose.position;
    const auto & first_node = route_.nodes.front();
    const double dist = nav2_util::geometry_utils::euclidean_distance(robot, first_node.position);
    if (dist > node_tolerance && dist > kMinSegmentLength) {
      // The approach is off the route, so it is never merged with route edges
      nav2_msgs::msg::RouteEdge approach;
      approach.start = robot;
      approach.end = first_node.position;
      next_edges.nodes = {makeNode(robot), first_node};
      next_edges.edges = {approach};
    }
  }

  if (next_edges.edges.empty()) {
    skipZeroLengthEdges();
    if (next_edge_idx_ >= route_.edges.size()) {
      setOutput("route_complete", true);
      return BT::NodeStatus::FAILURE;
    }

    const auto & edge = route_.edges[next_edge_idx_];
    if (route_.nodes.size() == route_.edges.size() + 1) {
      next_edges.nodes.push_back(route_.nodes[next_edge_idx_]);
    } else {
      next_edges.nodes.push_back(makeNode(edge.start));
    }
    appendEdge(next_edges, next_edge_idx_);
    ++next_edge_idx_;

    appendAlignedEdges(next_edges, max_merge_angle);
  }

  const auto & first_edge = next_edges.edges.front();
  setOutput("next_edges", next_edges);
  setOutput("heading", segmentHeading(first_edge.start, first_edge.end));
  setOutput("route_stamp", route_.header.stamp);
  return BT::NodeStatus::SUCCESS;
}

}  // namespace nav2_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<nav2_behavior_tree::PopNextAlignedRouteEdges>(
    "PopNextAlignedRouteEdges");
}
