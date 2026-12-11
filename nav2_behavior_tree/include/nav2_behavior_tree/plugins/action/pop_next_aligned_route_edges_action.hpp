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
#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/msg/route.hpp"

namespace nav2_behavior_tree
{

/**
 * @brief A BT::ActionNodeBase that outputs a route's edges one group at a time
 * @note It will reset its stored route when halted.
 *
 * Consecutive edges whose heading changes by at most max_merge_angle are output together,
 * so the robot can drive through their shared nodes without stopping. If the robot is not
 * on the route's first node, the first output goes from the robot to that node.
 *
 * Returns FAILURE with route_complete set once all edges have been output.
 *
 * Usage in XML:
 * @code
 * <PopNextAlignedRouteEdges route="{route}" current_pose="{current_pose}"
 *                           max_merge_angle="0.1" next_edges="{next_edges}"
 *                           heading="{edge_heading}" route_complete="{route_complete}"
 *                           route_stamp="{edge_route_stamp}"/>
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
        "node_tolerance", 0.1,
        "Distance from the route's first node within which the robot is considered on it (m)"),
      BT::InputPort<double>(
        "max_merge_angle", 0.0,
        "Output following edges together while the heading change between "
        "consecutive edges is at most this (rad). 0 outputs one edge at a time"),
      BT::OutputPort<nav2_msgs::msg::Route>(
        "next_edges", "Route made of the next edge, or the next aligned edges"),
      BT::OutputPort<double>("heading", "Heading of the first of next_edges (rad)"),
      BT::OutputPort<bool>(
        "route_complete", "Whether all edges of the route have been output"),
      BT::OutputPort<builtin_interfaces::msg::Time>(
        "route_stamp", "Stamp of the route next_edges comes from"),
    };
  }

  /**
   * @brief Resets the stored route
   */
  void halt() override;

private:
  /**
   * @brief The main override required by a BT action
   * @return BT::NodeStatus Status of tick execution
   */
  BT::NodeStatus tick() override;

  /**
   * @brief Stores the route, restarting from its first edge if it is new
   */
  void updateRoute(const nav2_msgs::msg::Route & route);

  /**
   * @brief Advances next_edge_idx_ past zero-length edges
   */
  void skipZeroLengthEdges();

  /**
   * @brief Appends the following edges that continue from the last edge of next_edges
   * and are within max_merge_angle of its heading
   * @param next_edges Route to extend, with at least one edge
   * @param max_merge_angle Largest heading change between consecutive edges (rad)
   */
  void appendAlignedEdges(nav2_msgs::msg::Route & next_edges, double max_merge_angle);

  /**
   * @brief Appends an edge and its end node to next_edges
   * @param next_edges Route to extend
   * @param edge_idx Index of the edge in the stored route
   */
  void appendEdge(nav2_msgs::msg::Route & next_edges, size_t edge_idx) const;

  nav2_msgs::msg::Route route_;
  bool has_route_{false};
  bool approach_checked_{false};
  size_t next_edge_idx_{0};
};

}  // namespace nav2_behavior_tree

#endif  // NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__POP_NEXT_ALIGNED_ROUTE_EDGES_ACTION_HPP_
