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

#ifndef NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__CLASSIFY_LAST_MILE_ACTION_HPP_
#define NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__CLASSIFY_LAST_MILE_ACTION_HPP_

#include <string>
#include <vector>

#include "nav_msgs/msg/path.hpp"
#include "nav2_behavior_tree/path_classifier_node.hpp"

namespace nav2_behavior_tree
{

/**
 * @brief Marks the poses of a path within a distance of the goal along the path
 */
class ClassifyLastMile : public PathClassifierNode
{
public:
  /**
   * @brief A constructor for nav2_behavior_tree::ClassifyLastMile
   * @param xml_tag_name Name for the XML tag for this node
   * @param conf BT node configuration
   */
  ClassifyLastMile(
    const std::string & xml_tag_name,
    const BT::NodeConfiguration & conf);

  /**
   * @brief Creates list of BT ports
   * @return BT::PortsList Containing node-specific ports
   */
  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(
      {
        BT::InputPort<double>("last_mile_distance", 2.0, "Last mile distance to the goal"),
      });
  }

protected:
  /**
   * @brief Mark the poses within last_mile_distance of the goal as LAST_MILE
   * @param path Path to classify
   * @param pose_classes Class of each pose of the path, updated in place
   * @return Always true
   */
  bool classify(
    const nav_msgs::msg::Path & path, std::vector<uint16_t> & pose_classes) override;

  double last_mile_distance_{2.0};
};

}  // namespace nav2_behavior_tree

#endif  // NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__CLASSIFY_LAST_MILE_ACTION_HPP_
