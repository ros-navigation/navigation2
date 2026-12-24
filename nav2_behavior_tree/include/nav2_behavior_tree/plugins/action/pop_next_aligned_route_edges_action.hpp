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

#ifndef NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__POP_NEXT_ALIGNED_ROUTE_EDGES_ACTION_HPP_
#define NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__POP_NEXT_ALIGNED_ROUTE_EDGES_ACTION_HPP_

#include <string>

#include "behaviortree_cpp/action_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/msg/route.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"

namespace nav2_behavior_tree
{

/**
 * @brief A BT::ActionNodeBase that outputs a route's edges one group at a time
 * @note It will reset its stored route when halted.
 *
 * Consecutive edges whose heading changes by at most edge_alignment_threshold are output
 * together in one group. If the robot is not on the route's first node, the first output
 * starts with a segment from the robot to that node.
 *
 * Returns FAILURE with route_complete set once all edges have been output.
 *
 * Usage in XML:
 * @code
 * <PopNextAlignedRouteEdges route="{route}" current_pose="{current_pose}"
 *                           edge_alignment_threshold="0.1"
 *                           next_route_segment="{next_route_segment}"
 *                           heading="{edge_heading}" route_complete="{route_complete}"
 *                           followed_route="{followed_route}"/>
 * @endcode
 */
class PopNextAlignedRouteEdges : public BT::ActionNodeBase
{
public:
  /**
   * @brief A nav2_behavior_tree::PopNextAlignedRouteEdges constructor
   * @param xml_tag_name Name for the XML tag for this node
   * @param conf BT node configuration
   */
  PopNextAlignedRouteEdges(
    const std::string & xml_tag_name,
    const BT::NodeConfiguration & conf);

  /**
   * @brief Creates list of BT ports
   * @return BT::PortsList Containing node-specific ports
   */
  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav2_msgs::msg::Route>("route", "Route to split into edges"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("current_pose", "Current robot pose"),
      BT::InputPort<double>(
        "node_tolerance", 0.25,
        "Maximum distance from the route's first node at which the robot counts as being on "
        "the route (m)"),
      BT::InputPort<double>(
        "edge_alignment_threshold", 0.26,
        "Edges are output together while the heading change between consecutive "
        "edges stays at or below this (rad). 0 outputs one edge at a time"),
      BT::OutputPort<nav2_msgs::msg::Route>(
        "next_route_segment", "One edge or consecutive edges that are aligned"),
      BT::OutputPort<double>("heading", "Heading of the first edge of next_route_segment (rad)"),
      BT::OutputPort<bool>(
        "route_complete", "True when all the edges of the route have been completed"),
      BT::OutputPort<nav2_msgs::msg::Route>(
        "followed_route", "The route that next_route_segment is computed from"),
    };
  }

  /**
   * @brief Resets the stored route
   */
  void halt() override;

protected:
  /**
   * @brief Function to read parameters and initialize class variables
   */
  void initialize();

  /**
   * @brief The main override required by a BT action
   * @return BT::NodeStatus Status of tick execution
   */
  BT::NodeStatus tick() override;

  /**
   * @brief Stores a new route. If the new route is a suffix of the stored route, and only
   * already output edges were removed from its start, output continues from the same edge.
   * Otherwise it restarts from the new route's first edge.
   */
  void updateRoute(const nav2_msgs::msg::Route & route);

  /**
   * @brief Appends edges while the angular delta between segments is below the
   * edge_alignment_threshold
   * @param next_route_segment Route to extend, with at least one edge
   * @param edge_alignment_threshold Largest heading change between consecutive edges (rad)
   */
  void appendAlignedEdges(
    nav2_msgs::msg::Route & next_route_segment,
    double edge_alignment_threshold);

  /**
   * @brief Appends an edge and its end node to next_route_segment
   * @param next_route_segment Route to extend
   * @param edge_idx Index of the edge in the stored route
   */
  void appendEdge(nav2_msgs::msg::Route & next_route_segment, size_t edge_idx) const;

  nav2_msgs::msg::Route route_;
  bool has_route_{false};
  bool approach_checked_{false};
  size_t next_edge_idx_{0};
  rclcpp::Logger logger_{rclcpp::get_logger("PopNextAlignedRouteEdges")};
};

}  // namespace nav2_behavior_tree

#endif  // NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__POP_NEXT_ALIGNED_ROUTE_EDGES_ACTION_HPP_
