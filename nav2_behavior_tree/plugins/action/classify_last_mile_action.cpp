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
#include <iterator>
#include <stdexcept>
#include <string>
#include <vector>

#include "nav2_util/geometry_utils.hpp"

#include "nav2_behavior_tree/plugins/action/classify_last_mile_action.hpp"

namespace nav2_behavior_tree
{

using nav2_util::geometry_utils::first_after_integrated_distance;

ClassifyLastMile::ClassifyLastMile(
  const std::string & xml_tag_name,
  const BT::NodeConfiguration & conf)
: PathClassifierNode(xml_tag_name, conf, "last_mile_markers")
{
  getInput("last_mile_distance", last_mile_distance_);
  if (last_mile_distance_ < 0.0) {
    throw std::runtime_error("ClassifyLastMile: 'last_mile_distance' must not be negative");
  }
}

bool ClassifyLastMile::classify(
  const nav_msgs::msg::Path & path, std::vector<uint16_t> & pose_classes)
{
  // Walking back from the goal, the first pose past last_mile_distance ends the last mile
  const auto last_mile_end = first_after_integrated_distance(
    path.poses.rbegin(), path.poses.rend(), last_mile_distance_);
  std::fill(
    pose_classes.rbegin(),
    pose_classes.rbegin() + std::distance(path.poses.rbegin(), last_mile_end),
    pose_class::LAST_MILE);
  return true;
}

}  // namespace nav2_behavior_tree

#include "behaviortree_cpp_v3/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<nav2_behavior_tree::ClassifyLastMile>("ClassifyLastMile");
}
