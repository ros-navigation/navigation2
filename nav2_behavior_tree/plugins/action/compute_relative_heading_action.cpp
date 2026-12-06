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

#include <cmath>
#include <string>

#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "nav2_behavior_tree/plugins/action/compute_relative_heading_action.hpp"

namespace nav2_behavior_tree
{

ComputeRelativeHeading::ComputeRelativeHeading(
  const std::string & name,
  const BT::NodeConfiguration & conf)
: BT::ActionNodeBase(name, conf)
{
}

BT::NodeStatus ComputeRelativeHeading::tick()
{
  setStatus(BT::NodeStatus::RUNNING);

  geometry_msgs::msg::PoseStamped current_pose;
  double target_heading = 0.0;
  if (!getInput("current_pose", current_pose) || !getInput("target_heading", target_heading)) {
    return BT::NodeStatus::FAILURE;
  }

  const double robot_yaw = tf2::getYaw(current_pose.pose.orientation);
  const double diff = target_heading - robot_yaw;
  // Wrap to [-pi, pi]
  setOutput("spin_dist", std::atan2(std::sin(diff), std::cos(diff)));
  return BT::NodeStatus::SUCCESS;
}

}  // namespace nav2_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<nav2_behavior_tree::ComputeRelativeHeading>("ComputeRelativeHeading");
}
