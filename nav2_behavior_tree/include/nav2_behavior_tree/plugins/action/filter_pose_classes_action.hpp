// Copyright (c) 2026 Origin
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

#ifndef NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__FILTER_POSE_CLASSES_ACTION_HPP_
#define NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__FILTER_POSE_CLASSES_ACTION_HPP_

#include <string>
#include <vector>

#include "behaviortree_cpp_v3/action_node.h"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace nav2_behavior_tree
{

/**
 * @brief Suppresses runs of a pose class shorter than a hysteresis window
 */
class FilterPoseClasses : public BT::SyncActionNode
{
public:
  /**
   * @brief A constructor for nav2_behavior_tree::FilterPoseClasses
   * @param xml_tag_name Name for the XML tag for this node
   * @param conf BT node configuration
   */
  FilterPoseClasses(
    const std::string & xml_tag_name,
    const BT::NodeConfiguration & conf);

  /**
   * @brief Creates list of BT ports
   * @return BT::PortsList Containing node-specific ports
   */
  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("path", "Path the pose classes belong to"),
      BT::InputPort<std::vector<uint16_t>>("input_pose_classes", "Input pose classes"),
      BT::InputPort<int>("hysteresis_window", 4, "Poses needed to confirm a new class"),
      BT::InputPort<std::string>(
        "markers_topic", std::string("filtered_pose_classes_markers"), "Markers topic"),
      BT::OutputPort<std::vector<uint16_t>>("output_pose_classes", "Filtered pose classes"),
    };
  }

  /**
   * @brief Hysteresis filter over the class of each pose of a path
   * @param pose_classes Class of each pose in path order
   * @param hysteresis_window Poses of a new class needed to confirm it, below 1 is treated as 1
   * @return Copy of the pose classes with filtered classes
   */
  static std::vector<uint16_t> filterClasses(
    const std::vector<uint16_t> & pose_classes, int hysteresis_window);

protected:
  /**
   * @brief Function to perform some user-defined operation on tick
   * @return BT::NodeStatus Status of tick execution
   */
  BT::NodeStatus tick() override;

  rclcpp::Node::SharedPtr node_;
  int hysteresis_window_{4};
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
};

}  // namespace nav2_behavior_tree

#endif  // NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__FILTER_POSE_CLASSES_ACTION_HPP_
