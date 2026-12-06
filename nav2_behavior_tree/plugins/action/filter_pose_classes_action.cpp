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

#include <algorithm>
#include <string>
#include <vector>

#include "nav2_behavior_tree/plugins/action/filter_pose_classes_action.hpp"
#include "nav2_behavior_tree/utils/classified_path_markers.hpp"

namespace nav2_behavior_tree
{

FilterPoseClasses::FilterPoseClasses(
  const std::string & xml_tag_name,
  const BT::NodeConfiguration & conf)
: BT::SyncActionNode(xml_tag_name, conf)
{
  node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  getInput("hysteresis_window", hysteresis_window_);

  std::string markers_topic;
  getInput("markers_topic", markers_topic);
  markers_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
    markers_topic, 1);
}

BT::NodeStatus FilterPoseClasses::tick()
{
  nav_msgs::msg::Path path;
  std::vector<uint16_t> pose_classes;
  getInput("path", path);
  getInput("input_pose_classes", pose_classes);

  if (path.poses.empty() || pose_classes.size() != path.poses.size()) {
    RCLCPP_WARN(
      node_->get_logger(), "%s: can't filter a path of %zu poses with %zu pose classes",
      name().c_str(), path.poses.size(), pose_classes.size());
    setOutput("output_pose_classes", std::vector<uint16_t>());
    return BT::NodeStatus::FAILURE;
  }

  pose_classes = filterClasses(pose_classes, hysteresis_window_);
  if (markers_pub_->get_subscription_count() > 0) {
    markers_pub_->publish(utils::createClassifiedPathMarkers(path, pose_classes, name()));
  }
  setOutput("output_pose_classes", pose_classes);
  return BT::NodeStatus::SUCCESS;
}

std::vector<uint16_t> FilterPoseClasses::filterClasses(
  const std::vector<uint16_t> & pose_classes, int hysteresis_window)
{
  if (pose_classes.empty()) {
    return {};
  }
  hysteresis_window = std::max(hysteresis_window, 1);
  auto filtered = pose_classes;
  const uint16_t first_class = filtered[0];

  // No class is accepted until one is confirmed, so poses before it are treated as noise
  bool has_current = false;
  uint16_t current_class = 0;
  uint16_t pending_class = first_class;
  int run_count = 0;

  for (size_t i = 0; i < filtered.size(); ++i) {
    const uint16_t raw = filtered[i];
    if (has_current && raw == current_class) {
      // Matches the accepted class, so drop any pending transition
      run_count = 0;
      pending_class = current_class;
    } else if (raw == pending_class) {
      ++run_count;
    } else {
      // A different class appeared, so start a new pending run
      pending_class = raw;
      run_count = 1;
    }

    if (run_count >= hysteresis_window) {
      // Class confirmed, backfill the pending run, or every pose so far if it's the first
      const size_t backfill_start =
        has_current ? i + 1 - static_cast<size_t>(run_count) : 0;
      current_class = pending_class;
      has_current = true;
      for (size_t j = backfill_start; j < i; ++j) {
        filtered[j] = current_class;
      }
      run_count = 0;
    }

    // Until a class is confirmed, poses take the first pose's class
    filtered[i] = has_current ? current_class : first_class;
  }

  return filtered;
}

}  // namespace nav2_behavior_tree

#include "behaviortree_cpp_v3/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<nav2_behavior_tree::FilterPoseClasses>("FilterPoseClasses");
}
