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

#ifndef NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__ROUTE_TO_PATH_ACTION_HPP_
#define NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__ROUTE_TO_PATH_ACTION_HPP_

#include <string>

#include "behaviortree_cpp/action_node.h"
#include "nav_msgs/msg/path.hpp"
#include "nav2_msgs/msg/route.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"

namespace nav2_behavior_tree
{

/**
 * @brief A BT::ActionNodeBase that creates a path along straight lines between a route's nodes
 *
 * Each pose faces along its line. Nodes at the same position are skipped.
 *
 * Usage in XML:
 * @code
 * <RouteToPath route="{next_route_segment}" path_density="0.05" path="{edge_path}"/>
 * @endcode
 */
class RouteToPath : public BT::ActionNodeBase
{
public:
  /**
   * @brief A nav2_behavior_tree::RouteToPath constructor
   * @param xml_tag_name Name for the XML tag for this node
   * @param conf BT node configuration
   */
  RouteToPath(
    const std::string & xml_tag_name,
    const BT::NodeConfiguration & conf);

  /**
   * @brief Creates list of BT ports
   * @return BT::PortsList Containing node-specific ports
   */
  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav2_msgs::msg::Route>("route", "Route to create the path from"),
      BT::InputPort<double>(
        "path_density", 0.05, "Distance between poses of the output path (m)"),
      BT::OutputPort<nav_msgs::msg::Path>(
        "path", "Path along straight lines between the route's nodes"),
    };
  }

protected:
  void halt() override {}

  /**
   * @brief Function to read parameters and initialize class variables
   */
  void initialize();

  /**
   * @brief The main override required by a BT action
   * @return BT::NodeStatus Status of tick execution
   */
  BT::NodeStatus tick() override;

  rclcpp::Logger logger_{rclcpp::get_logger("RouteToPath")};
  rclcpp::Clock::SharedPtr clock_;
};

}  // namespace nav2_behavior_tree

#endif  // NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__ROUTE_TO_PATH_ACTION_HPP_
