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

#ifndef NAV2_BEHAVIOR_TREE__PATH_CLASSIFIER_NODE_HPP_
#define NAV2_BEHAVIOR_TREE__PATH_CLASSIFIER_NODE_HPP_

#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "behaviortree_cpp_v3/action_node.h"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "nav2_behavior_tree/utils/classified_path_markers.hpp"
#include "nav2_behavior_tree/utils/pose_class_values.hpp"

namespace nav2_behavior_tree
{

/**
 * @brief Base class for BT nodes that classify the poses of a path
 */
class PathClassifierNode : public BT::SyncActionNode
{
public:
  /**
   * @brief A constructor for nav2_behavior_tree::PathClassifierNode
   * @param xml_tag_name Name for the XML tag for this node
   * @param conf BT node configuration
   * @param default_markers_topic Markers topic used when the markers_topic port is unset
   */
  PathClassifierNode(
    const std::string & xml_tag_name,
    const BT::NodeConfiguration & conf,
    const std::string & default_markers_topic)
  : BT::SyncActionNode(xml_tag_name, conf)
  {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");

    int default_class = pose_class::UNKNOWN;
    getInput("default_class", default_class);
    if (default_class < 0 || default_class > std::numeric_limits<uint16_t>::max()) {
      throw std::runtime_error(name() + ": 'default_class' must be in [0, 65535]");
    }
    default_class_ = static_cast<uint16_t>(default_class);

    std::string markers_topic = default_markers_topic;
    getInput("markers_topic", markers_topic);
    markers_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
      markers_topic, 1);
  }

  /**
   * @brief Any subclass of PathClassifierNode must call this in its providedPorts
   * @param addition Additional ports to add to BT port list
   * @return BT::PortsList Containing basic ports along with node-specific ports
   */
  static BT::PortsList providedBasicPorts(BT::PortsList addition)
  {
    BT::PortsList basic = {
      BT::InputPort<nav_msgs::msg::Path>("path", "Path to classify"),
      BT::InputPort<std::vector<uint16_t>>("input_pose_classes", "Input pose classes"),
      BT::InputPort<int>(
        "default_class", static_cast<int>(pose_class::UNKNOWN),
        "Pose class when there is no input"),
      BT::InputPort<std::string>("markers_topic", "Markers topic"),
      BT::OutputPort<std::vector<uint16_t>>("output_pose_classes", "Output pose classes"),
    };
    basic.insert(addition.begin(), addition.end());
    return basic;
  }

protected:
  /**
   * @brief Classify the path on top of the input classes and output the result
   * @return BT::NodeStatus Status of tick execution
   */
  BT::NodeStatus tick() override
  {
    nav_msgs::msg::Path path;
    getInput("path", path);
    std::vector<uint16_t> pose_classes(path.poses.size(), default_class_);
    getInput("input_pose_classes", pose_classes);

    if (path.poses.empty() || pose_classes.size() != path.poses.size()) {
      RCLCPP_WARN(
        node_->get_logger(), "%s: can't classify a path of %zu poses with %zu pose classes",
        name().c_str(), path.poses.size(), pose_classes.size());
    } else if (classify(path, pose_classes)) {
      if (markers_pub_->get_subscription_count() > 0) {
        markers_pub_->publish(utils::createClassifiedPathMarkers(path, pose_classes, name()));
      }
      setOutput("output_pose_classes", pose_classes);
      return BT::NodeStatus::SUCCESS;
    }

    setOutput("output_pose_classes", std::vector<uint16_t>());
    return BT::NodeStatus::FAILURE;
  }

  /**
   * @brief Overwrite the class of the poses this classifier matches
   * @param path Path to classify
   * @param pose_classes Class of each pose of the path, updated in place
   * @return false if the path couldn't be classified
   */
  virtual bool classify(
    const nav_msgs::msg::Path & path, std::vector<uint16_t> & pose_classes) = 0;

  rclcpp::Node::SharedPtr node_;
  uint16_t default_class_{pose_class::UNKNOWN};
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
};

}  // namespace nav2_behavior_tree

#endif  // NAV2_BEHAVIOR_TREE__PATH_CLASSIFIER_NODE_HPP_
