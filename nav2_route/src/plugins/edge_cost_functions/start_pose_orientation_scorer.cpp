// Copyright (c) 2025, Polymath Robotics Inc.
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

#include "nav2_route/plugins/edge_cost_functions/start_pose_orientation_scorer.hpp"
#include "nav2_ros_common/tf_manager.hpp"
#include "nav2_util/geometry_utils.hpp"

namespace nav2_route
{

void StartPoseOrientationScorer::configure(
  const nav2::LifecycleNode::SharedPtr node,
  const nav2::TransformManager::SharedPtr tf_manager,
  std::shared_ptr<nav2_costmap_2d::CostmapSubscriber>/* costmap_subscriber */,
  const std::string & name)
{
  RCLCPP_INFO(node->get_logger(), "Configuring start pose orientation scorer.");
  name_ = name;
  logger_ = node->get_logger();

  orientation_tolerance_ = node->declare_or_get_parameter(
    getName() + ".orientation_tolerance", M_PI / 2.0);
  orientation_weight_ = static_cast<float>(
    node->declare_or_get_parameter(getName() + ".orientation_weight", 1.0));
  use_orientation_threshold_ = node->declare_or_get_parameter(
    getName() + ".use_orientation_threshold", false);

  tf_manager_ = tf_manager;
}

bool StartPoseOrientationScorer::score(
  const EdgePtr edge,
  const RouteRequest & route_request,
  const EdgeType & edge_type, float & cost)
{
  if (!route_request.use_poses) {
    throw nav2_core::InvalidEdgeScorerUse(
            "Cannot use start pose orientation scorer without start pose specified!");
  }

  if (edge_type == EdgeType::START) {
    double edge_orientation = std::atan2(
      edge->end->coords.y - edge->start->coords.y,
      edge->end->coords.x - edge->start->coords.x);
    double start_orientation =
      nav2_util::geometry_utils::getYaw(route_request.start_pose.pose.orientation);
    double d_yaw = std::abs(angles::shortest_angular_distance(edge_orientation, start_orientation));

    if (use_orientation_threshold_) {
      if (d_yaw > orientation_tolerance_) {
        return false;
      }
    }

    cost = orientation_weight_ * static_cast<float>(d_yaw);
  }
  return true;
}

std::string StartPoseOrientationScorer::getName()
{
  return name_;
}

}  // namespace nav2_route

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nav2_route::StartPoseOrientationScorer, nav2_route::EdgeCostFunction)
