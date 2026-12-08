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
#include <vector>

#include "nav2_util/geometry_utils.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"

#include "nav2_behavior_tree/plugins/action/pop_next_route_edge_action.hpp"

namespace nav2_behavior_tree
{

namespace
{
// Edges shorter than this have no heading and are skipped
constexpr double kMinSegmentLength = 1e-3;

double segmentLength(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b)
{
  return std::hypot(b.x - a.x, b.y - a.y);
}

double segmentHeading(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b)
{
  return std::atan2(b.y - a.y, b.x - a.x);
}
}  // namespace

PopNextRouteEdge::PopNextRouteEdge(
  const std::string & name,
  const BT::NodeConfiguration & conf)
: BT::ActionNodeBase(name, conf)
{
}

void PopNextRouteEdge::halt()
{
  route_ = nav2_msgs::msg::Route();
  has_route_ = false;
  approach_checked_ = false;
  next_edge_idx_ = 0;
}

void PopNextRouteEdge::updateRoute(const nav2_msgs::msg::Route & route)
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

void PopNextRouteEdge::skipZeroLengthEdges()
{
  while (next_edge_idx_ < route_.edges.size()) {
    const auto & edge = route_.edges[next_edge_idx_];
    if (segmentLength(edge.start, edge.end) > kMinSegmentLength) {
      return;
    }
    ++next_edge_idx_;
  }
}

void PopNextRouteEdge::mergeAlignedEdges(
  std::vector<geometry_msgs::msg::Point> & points,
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
    const auto & last = points.back();
    if (segmentLength(last, edge.start) > kMinSegmentLength) {
      return;
    }

    const double turn = segmentHeading(edge.start, edge.end) -
      segmentHeading(points[points.size() - 2], last);
    if (std::fabs(std::atan2(std::sin(turn), std::cos(turn))) > max_merge_angle) {
      return;
    }

    points.push_back(edge.end);
    ++next_edge_idx_;
  }
}

nav_msgs::msg::Path PopNextRouteEdge::makePolylinePath(
  const std::vector<geometry_msgs::msg::Point> & points,
  double density) const
{
  nav_msgs::msg::Path path;
  path.header.frame_id = route_.header.frame_id;

  for (size_t seg = 0; seg + 1 < points.size(); ++seg) {
    const auto & start = points[seg];
    const auto & end = points[seg + 1];
    const double dx = end.x - start.x;
    const double dy = end.y - start.y;
    const auto orientation =
      nav2_util::geometry_utils::orientationAroundZAxis(std::atan2(dy, dx));

    // Evenly spaced poses, including start and end
    const size_t num_steps = std::max<size_t>(
      1, static_cast<size_t>(std::ceil(std::hypot(dx, dy) / density)));

    // Each segment after the first starts on the previous segment's last pose
    for (size_t i = (seg == 0 ? 0 : 1); i <= num_steps; ++i) {
      const double ratio = static_cast<double>(i) / static_cast<double>(num_steps);
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = route_.header.frame_id;
      pose.pose.position.x = start.x + ratio * dx;
      pose.pose.position.y = start.y + ratio * dy;
      pose.pose.position.z = 0.0;
      pose.pose.orientation = orientation;
      path.poses.push_back(pose);
    }
  }
  return path;
}

BT::NodeStatus PopNextRouteEdge::tick()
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

  double density = 0.05;
  getInput("path_density", density);
  if (density <= 0.0) {
    RCLCPP_ERROR(
      node->get_logger(), "PopNextRouteEdge: path_density must be positive, got %f.",
      density);
    return BT::NodeStatus::FAILURE;
  }

  double node_tolerance = 0.1;
  getInput("node_tolerance", node_tolerance);

  double max_merge_angle = 0.0;
  getInput("max_merge_angle", max_merge_angle);

  // Polyline to drive: the approach, or edges merged while aligned
  std::vector<geometry_msgs::msg::Point> points;
  bool is_approach = false;

  // Drive to the route's first node if the robot is not on it
  if (!approach_checked_) {
    geometry_msgs::msg::PoseStamped current_pose;
    if (!getInput("current_pose", current_pose)) {
      RCLCPP_ERROR(node->get_logger(), "PopNextRouteEdge: current_pose is not set.");
      return BT::NodeStatus::FAILURE;
    }
    if (current_pose.header.frame_id != route_.header.frame_id) {
      RCLCPP_ERROR(
        node->get_logger(),
        "PopNextRouteEdge: current_pose frame '%s' does not match route frame '%s'.",
        current_pose.header.frame_id.c_str(), route_.header.frame_id.c_str());
      return BT::NodeStatus::FAILURE;
    }
    approach_checked_ = true;

    const auto & robot = current_pose.pose.position;
    const auto & first_node = route_.nodes.front().position;
    const double dist = segmentLength(robot, first_node);
    if (dist > node_tolerance && dist > kMinSegmentLength) {
      points = {robot, first_node};
      is_approach = true;
    }
  }

  if (points.empty()) {
    skipZeroLengthEdges();
    if (next_edge_idx_ >= route_.edges.size()) {
      setOutput("route_complete", true);
      return BT::NodeStatus::FAILURE;
    }
    const auto & edge = route_.edges[next_edge_idx_];
    points = {edge.start, edge.end};
    ++next_edge_idx_;
  }

  // The approach is off the route, so it is never merged with route edges
  if (!is_approach) {
    mergeAlignedEdges(points, max_merge_angle);
  }

  auto edge_path = makePolylinePath(points, density);
  edge_path.header.stamp = node->now();
  for (auto & pose : edge_path.poses) {
    pose.header.stamp = edge_path.header.stamp;
  }
  setOutput("edge_path", edge_path);
  setOutput("edge_heading", segmentHeading(points[0], points[1]));
  setOutput("route_stamp", route_.header.stamp);
  return BT::NodeStatus::SUCCESS;
}

}  // namespace nav2_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<nav2_behavior_tree::PopNextRouteEdge>("PopNextRouteEdge");
}
