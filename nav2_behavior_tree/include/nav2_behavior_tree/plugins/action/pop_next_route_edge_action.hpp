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

#ifndef NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__POP_NEXT_ROUTE_EDGE_ACTION_HPP_
#define NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__POP_NEXT_ROUTE_EDGE_ACTION_HPP_

#include <string>

#include "behaviortree_cpp/action_node.h"
#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_msgs/msg/route.hpp"

namespace nav2_behavior_tree
{

/**
 * @brief A BT::ActionNodeBase that outputs a route's edges one at a time as straight paths
 * @note It will reset its stored route when halted.
 *
 * Returns FAILURE with route_complete set once all edges have been output.
 *
 * Usage in XML:
 * @code
 * <PopNextRouteEdge route="{route}" current_pose="{current_pose}" path_density="0.05"
 *                   edge_path="{edge_path}" edge_heading="{edge_heading}"
 *                   route_complete="{route_complete}"/>
 * @endcode
 */
class PopNextRouteEdge : public BT::ActionNodeBase
{
public:
  /**
   * @brief A nav2_behavior_tree::PopNextRouteEdge constructor
   * @param xml_tag_name Name for the XML tag for this node
   * @param conf BT node configuration
   */
  PopNextRouteEdge(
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
        "path_density", 0.05, "Distance between poses of the output path (m)"),
      BT::InputPort<double>(
        "node_tolerance", 0.1,
        "Distance from the route's first node within which the robot is considered on it (m)"),
      BT::OutputPort<nav_msgs::msg::Path>("edge_path", "Straight-line path along the next edge"),
      BT::OutputPort<double>("edge_heading", "Heading of the next edge (rad)"),
      BT::OutputPort<bool>(
        "route_complete", "Whether all edges of the route have been output"),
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
   * @brief Creates a straight path from start to end
   */
  nav_msgs::msg::Path makeStraightPath(
    const geometry_msgs::msg::Point & start,
    const geometry_msgs::msg::Point & end,
    double density) const;

  nav2_msgs::msg::Route route_;
  bool has_route_{false};
  bool approach_checked_{false};
  size_t next_edge_idx_{0};
};

}  // namespace nav2_behavior_tree

#endif  // NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__POP_NEXT_ROUTE_EDGE_ACTION_HPP_
