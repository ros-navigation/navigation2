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

#include "nav2_behavior_tree/plugins/action/set_parameter_bool.hpp"

#include <string>

#include "behaviortree_cpp/bt_factory.h"

namespace nav2_behavior_tree
{

void SetParameterBool::on_tick()
{
  std::string parameter;
  bool enabled;
  if (!getInput("parameter", parameter) || parameter.empty() || !getInput("enabled", enabled)) {
    RCLCPP_ERROR(node_->get_logger(), "SetParameterBool requires a parameter name and value");
    should_send_request_ = false;
    return;
  }
  request_->parameters.push_back(rclcpp::Parameter(parameter, enabled).to_parameter_msg());
}

BT::NodeStatus SetParameterBool::on_completion(
  rcl_interfaces::srv::SetParameters::Response::SharedPtr response)
{
  if (response->results.size() != 1 || !response->results.front().successful) {
    RCLCPP_ERROR(
      node_->get_logger(), "Failed to set %s via %s: %s",
      request_->parameters.front().name.c_str(), service_name_.c_str(),
      response->results.empty() ? "missing result" : response->results.front().reason.c_str());
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::SUCCESS;
}

}  // namespace nav2_behavior_tree

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<nav2_behavior_tree::SetParameterBool>("SetParameterBool");
}
