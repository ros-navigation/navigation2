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

#ifndef NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__COMPUTE_RELATIVE_HEADING_ACTION_HPP_
#define NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__COMPUTE_RELATIVE_HEADING_ACTION_HPP_

#include <string>

#include "behaviortree_cpp/action_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"

namespace nav2_behavior_tree
{

/**
 * @brief A BT::ActionNodeBase that computes the shortest signed angle to a target heading
 *
 * Usage in XML:
 * @code
 * <ComputeRelativeHeading current_pose="{current_pose}" target_heading="{edge_heading}"
 *                         spin_dist="{spin_dist}"/>
 * @endcode
 */
class ComputeRelativeHeading : public BT::ActionNodeBase
{
public:
  /**
   * @brief A nav2_behavior_tree::ComputeRelativeHeading constructor
   * @param xml_tag_name Name for the XML tag for this node
   * @param conf BT node configuration
   */
  ComputeRelativeHeading(
    const std::string & xml_tag_name,
    const BT::NodeConfiguration & conf);

  /**
   * @brief Creates list of BT ports
   * @return BT::PortsList Containing node-specific ports
   */
  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>(
        "current_pose", "Current robot pose, in the same frame as target_heading"),
      BT::InputPort<double>(
        "target_heading", "Heading to turn to, in the frame of current_pose (rad)"),
      BT::OutputPort<double>(
        "spin_dist", "Shortest signed angle from the robot's heading to the target heading (rad)"),
    };
  }

protected:
  void halt() override {}

  /**
   * @brief The main override required by a BT action
   * @return BT::NodeStatus Status of tick execution
   */
  BT::NodeStatus tick() override;
};

}  // namespace nav2_behavior_tree

#endif  // NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__COMPUTE_RELATIVE_HEADING_ACTION_HPP_
