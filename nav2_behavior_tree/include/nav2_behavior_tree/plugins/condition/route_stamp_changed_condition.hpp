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

#ifndef NAV2_BEHAVIOR_TREE__PLUGINS__CONDITION__ROUTE_STAMP_CHANGED_CONDITION_HPP_
#define NAV2_BEHAVIOR_TREE__PLUGINS__CONDITION__ROUTE_STAMP_CHANGED_CONDITION_HPP_

#include <string>

#include "behaviortree_cpp/condition_node.h"
#include "builtin_interfaces/msg/time.hpp"
#include "nav2_msgs/msg/route.hpp"

namespace nav2_behavior_tree
{

/**
 * @brief A BT::ConditionNode that returns SUCCESS when the route's stamp differs from the
 * stamp of the route being followed and FAILURE otherwise
 *
 * Usage in XML:
 * @code
 * <RouteStampChanged route="{route}" route_stamp="{edge_route_stamp}"/>
 * @endcode
 */
class RouteStampChanged : public BT::ConditionNode
{
public:
  /**
   * @brief A nav2_behavior_tree::RouteStampChanged constructor
   * @param xml_tag_name Name for the XML tag for this node
   * @param conf BT node configuration
   */
  RouteStampChanged(
    const std::string & xml_tag_name,
    const BT::NodeConfiguration & conf);

  /**
   * @brief Creates list of BT ports
   * @return BT::PortsList Containing node-specific ports
   */
  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav2_msgs::msg::Route>("route", "Current route"),
      BT::InputPort<builtin_interfaces::msg::Time>(
        "route_stamp", "Stamp of the route being followed"),
    };
  }

protected:
  /**
   * @brief The main override required by a BT condition
   * @return BT::NodeStatus Status of tick execution
   */
  BT::NodeStatus tick() override;
};

}  // namespace nav2_behavior_tree

#endif  // NAV2_BEHAVIOR_TREE__PLUGINS__CONDITION__ROUTE_STAMP_CHANGED_CONDITION_HPP_
