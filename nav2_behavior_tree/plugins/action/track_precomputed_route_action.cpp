// Copyright (c) 2025 Open Navigation LLC
// Copyright (c) 2026 Pranav Kolekar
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

#include <memory>
#include <string>

#include "nav2_behavior_tree/plugins/action/track_precomputed_route_action.hpp"

namespace nav2_behavior_tree
{

TrackPrecomputedRouteAction::TrackPrecomputedRouteAction(
  const std::string & xml_tag_name,
  const std::string & action_name,
  const BT::NodeConfiguration & conf)
: BtActionNode<Action>(xml_tag_name, action_name, conf)
{
}

void TrackPrecomputedRouteAction::on_tick()
{
  getInput("route", goal_.route);
}

BT::NodeStatus TrackPrecomputedRouteAction::on_success()
{
  setFeedbackPorts(Action::Feedback());
  setOutput("execution_duration", result_.result->execution_duration);
  setOutput("error_code_id", ActionResult::NONE);
  setOutput("error_msg", "");
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus TrackPrecomputedRouteAction::on_aborted()
{
  setFeedbackPorts(Action::Feedback());
  setOutput("execution_duration", builtin_interfaces::msg::Duration());
  setOutput("error_code_id", result_.result->error_code);
  setOutput("error_msg", result_.result->error_msg);
  return BT::NodeStatus::FAILURE;
}

BT::NodeStatus TrackPrecomputedRouteAction::on_cancelled()
{
  setFeedbackPorts(Action::Feedback());
  // Set empty error code, action was cancelled
  setOutput("execution_duration", builtin_interfaces::msg::Duration());
  setOutput("error_code_id", ActionResult::NONE);
  setOutput("error_msg", "");
  return BT::NodeStatus::SUCCESS;
}

void TrackPrecomputedRouteAction::on_wait_for_result(
  std::shared_ptr<const Action::Feedback> feedback)
{
  // Ignore the header and cost, so that only a different route preempts the current one
  nav2_msgs::msg::Route route;
  getInput("route", route);
  if (goal_.route.nodes != route.nodes || goal_.route.edges != route.edges) {
    goal_.route = route;
    goal_updated_ = true;
  }

  if (feedback) {
    setFeedbackPorts(*feedback);
  }
}

void TrackPrecomputedRouteAction::setFeedbackPorts(const Action::Feedback & feedback)
{
  setOutput("last_node_id", feedback.last_node_id);
  setOutput("next_node_id", feedback.next_node_id);
  setOutput("current_edge_id", feedback.current_edge_id);
  setOutput("path", feedback.path);
  setOutput("rerouted", feedback.rerouted);
  setOutput("operations_triggered", feedback.operations_triggered);
}

}  // namespace nav2_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  BT::NodeBuilder builder =
    [](const std::string & name, const BT::NodeConfiguration & config)
    {
      return std::make_unique<nav2_behavior_tree::TrackPrecomputedRouteAction>(
        name, "track_precomputed_route", config);
    };

  factory.registerBuilder<nav2_behavior_tree::TrackPrecomputedRouteAction>(
    "TrackPrecomputedRoute", builder);
}
