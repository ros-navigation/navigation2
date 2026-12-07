// Copyright (c) 2026 Nisarg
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

#include "nav2_mppi_controller/critics/route_deviation_critic.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "nav2_util/geometry_utils.hpp"
#include "nav2_util/path_utils.hpp"

namespace mppi::critics
{

namespace
{

nav2_util::PathSearchResult searchNear(
  const nav_msgs::msg::Path & path, const geometry_msgs::msg::Pose & pose,
  size_t segment, double margin, double step)
{
  using nav2_util::geometry_utils::euclidean_distance;
  size_t start = segment;
  double behind = 0.0;
  while (start > 0 && behind < margin) {
    behind += euclidean_distance(path.poses[start - 1], path.poses[start]);
    --start;
  }
  const double segment_length = segment + 1 < path.poses.size() ?
    euclidean_distance(path.poses[segment], path.poses[segment + 1]) : 0.0;
  return nav2_util::distance_from_path(
    path, pose, start, behind + segment_length + step + margin);
}

}  // namespace

void RouteDeviationCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  getParam(filter_dist_, "filter_dist", 0.3f);
  getParam(max_route_deviation_, "max_route_deviation", 1.0f);
  getParam(route_start_window_, "route_start_window", 1.0f);
  getParam(projection_margin_, "projection_margin", 0.3f);
  getParam(rejection_cost_, "rejection_cost", 1000.0f);
  getParam(power_, "cost_power", 1);
  getParam(weight_, "cost_weight", 5.0f);
  if (filter_dist_ <= 0.0f || max_route_deviation_ <= filter_dist_) {
    throw std::runtime_error{
            "RouteDeviationCritic: requires 0 < filter_dist < max_route_deviation"};
  }

  RCLCPP_INFO(
    logger_, "RouteDeviationCritic instantiated with %d power and %f weight.", power_, weight_);
}

void RouteDeviationCritic::score(CriticData & data)
{
  if (!enabled_ || data.path.x.size() == 0) {
    return;
  }

  path_.poses.resize(data.path.x.size());
  for (Eigen::Index i = 0; i < data.path.x.size(); ++i) {
    path_.poses[i].pose.position.x = data.path.x(i);
    path_.poses[i].pose.position.y = data.path.y(i);
  }

  const auto & robot = data.state.pose.pose;
  const size_t robot_segment = nav2_util::distance_from_path(
    path_, robot, 0, route_start_window_).closest_segment_index;

  const auto & traj_x = data.trajectories.x;
  const auto & traj_y = data.trajectories.y;
  geometry_msgs::msg::Pose previous, pose;
  for (Eigen::Index i = 0; i < traj_x.rows(); ++i) {
    size_t segment = robot_segment;
    previous = robot;
    float total = 0.0f;
    bool inside = true;
    for (Eigen::Index t = 0; t < traj_x.cols() && inside; ++t) {
      pose.position.x = traj_x(i, t);
      pose.position.y = traj_y(i, t);
      const double step = nav2_util::geometry_utils::euclidean_distance(previous, pose);
      const auto result = searchNear(path_, pose, segment, projection_margin_, step);
      const float distance = static_cast<float>(std::abs(result.distance));
      inside = distance <= max_route_deviation_;
      segment = result.closest_segment_index;
      previous = pose;
      total += cost(distance);
    }
    if (!inside) {
      data.costs(i) += rejection_cost_;
      continue;
    }
    data.costs(i) += std::pow(weight_ * total / static_cast<float>(traj_x.cols()), power_);
  }
}

float RouteDeviationCritic::cost(float distance) const
{
  if (distance <= filter_dist_) {
    const float ratio = distance / filter_dist_;
    return ratio * ratio;
  }
  return 1.0f + (distance - filter_dist_) / std::max(1e-3f, max_route_deviation_ - distance);
}

}  // namespace mppi::critics

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
  mppi::critics::RouteDeviationCritic,
  mppi::critics::CriticFunction)
