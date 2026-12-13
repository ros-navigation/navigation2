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

#include "nav2_behavior_tree/bt_utils.hpp"
#include "nav2_behavior_tree/plugins/condition/is_route_changed_condition.hpp"

namespace nav2_behavior_tree
{

IsRouteChangedCondition::IsRouteChangedCondition(
  const std::string & condition_name,
  const BT::NodeConfiguration & conf)
: BT::ConditionNode(condition_name, conf)
{
}

BT::NodeStatus IsRouteChangedCondition::tick()
{
  nav2_msgs::msg::Route route;
  nav2_msgs::msg::Route followed_route;
  if (!getInput("route", route) || !getInput("followed_route", followed_route)) {
    return BT::NodeStatus::FAILURE;
  }

  // ComputeAndTrackRoute outputs an empty route when it finishes, so an empty route means
  // route tracking has ended, not that the route changed
  if (route.nodes.empty()) {
    return BT::NodeStatus::FAILURE;
  }

  if (!BT::countEdgesRemovedFromRouteStart(followed_route, route)) {
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::FAILURE;
}

}  // namespace nav2_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<nav2_behavior_tree::IsRouteChangedCondition>("IsRouteChanged");
}
