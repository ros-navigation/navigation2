// Copyright (c) 2026 Xinyi Ye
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

#ifndef NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__SET_PARAMETER_BOOL_HPP_
#define NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__SET_PARAMETER_BOOL_HPP_

#include <string>

#include "nav2_behavior_tree/bt_service_node.hpp"
#include "rcl_interfaces/srv/set_parameters.hpp"

namespace nav2_behavior_tree
{

/** @brief Set a Boolean parameter on a ROS node using its set_parameters service. */
class SetParameterBool : public BtServiceNode<rcl_interfaces::srv::SetParameters>
{
public:
  using BtServiceNode::BtServiceNode;

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({
        BT::InputPort<std::string>("parameter"),
        BT::InputPort<bool>("enabled")});
  }

  void on_tick() override;

  BT::NodeStatus on_completion(
    rcl_interfaces::srv::SetParameters::Response::SharedPtr response) override;
};

}  // namespace nav2_behavior_tree

#endif  // NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__SET_PARAMETER_BOOL_HPP_
