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

#include "nav2_behavior_tree/plugins/condition/route_stamp_changed_condition.hpp"

namespace nav2_behavior_tree
{

RouteStampChanged::RouteStampChanged(
  const std::string & name,
  const BT::NodeConfiguration & conf)
: BT::ConditionNode(name, conf)
{
}

BT::NodeStatus RouteStampChanged::tick()
{
  nav2_msgs::msg::Route route;
  builtin_interfaces::msg::Time route_stamp;
  if (!getInput("route", route) || !getInput("route_stamp", route_stamp)) {
    return BT::NodeStatus::FAILURE;
  }

  // A new or rerouted route has a new stamp
  if (route.header.stamp != route_stamp) {
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::FAILURE;
}

}  // namespace nav2_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<nav2_behavior_tree::RouteStampChanged>("RouteStampChanged");
}
