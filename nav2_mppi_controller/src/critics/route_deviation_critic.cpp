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

namespace mppi::critics
{

namespace
{

float squaredDistanceToSegment(const models::Path & path, int s, float x, float y)
{
  const int e = std::min<int>(s + 1, path.x.size() - 1);
  const float ax = path.x(s), ay = path.y(s);
  const float dx = path.x(e) - ax, dy = path.y(e) - ay;
  const float length_sq = dx * dx + dy * dy;
  float u = length_sq > 0.0f ? ((x - ax) * dx + (y - ay) * dy) / length_sq : 0.0f;
  u = std::clamp(u, 0.0f, 1.0f);
  const float ex = x - ax - u * dx, ey = y - ay - u * dy;
  return ex * ex + ey * ey;
}

}  // namespace

void RouteDeviationCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  getParam(filter_dist_, "filter_dist", 0.3f);
  getParam(max_route_deviation_, "max_route_deviation", 1.0f);
  getParam(rejection_cost_, "rejection_cost", 1000.0f);
  getParam(power_, "cost_power", 1);
  getParam(weight_, "cost_weight", 5.0f);
  getParam(trajectory_point_step_, "trajectory_point_step", 4);
  if (filter_dist_ <= 0.0f || max_route_deviation_ <= filter_dist_) {
    throw std::runtime_error{
            "RouteDeviationCritic: requires 0 < filter_dist < max_route_deviation"};
  }
  if (trajectory_point_step_ < 1) {
    throw std::runtime_error{"RouteDeviationCritic: trajectory_point_step must be at least 1"};
  }

  RCLCPP_INFO(
    logger_, "RouteDeviationCritic instantiated with %d power and %f weight.", power_, weight_);
}

void RouteDeviationCritic::score(CriticData & data)
{
  if (!enabled_ || data.path.x.size() == 0) {
    return;
  }

  const int segments = std::max<int>(1, data.path.x.size() - 1);

  // Checked poses run forward to the tip, so the tip is always checked.
  const int batch_size = data.trajectories.x.rows();
  const int time_steps = data.trajectories.x.cols();
  const int first_col = (time_steps - 1) % trajectory_point_step_;
  const int strided_cols = (time_steps - 1 - first_col) / trajectory_point_step_ + 1;
  const int outer_stride = batch_size * trajectory_point_step_;
  const auto T_x = Eigen::Map<const Eigen::ArrayXXf, 0, Eigen::Stride<-1, -1>>(
    data.trajectories.x.data() + first_col * batch_size,
    batch_size, strided_cols, Eigen::Stride<-1, -1>(outer_stride, 1));
  const auto T_y = Eigen::Map<const Eigen::ArrayXXf, 0, Eigen::Stride<-1, -1>>(
    data.trajectories.y.data() + first_col * batch_size,
    batch_size, strided_cols, Eigen::Stride<-1, -1>(outer_stride, 1));

  for (int i = 0; i < batch_size; i++) {
    // The path handler prunes the path to the robot, so every trajectory starts at segment 0.
    int segment = 0;
    float total_cost = 0.0f;
    bool left_the_band = false;

    for (int p = 0; p < strided_cols; p++) {
      const float x = T_x(i, p);
      const float y = T_y(i, p);

      // Search a few segments around the last match, then keep going while it gets closer.
      int first = std::max(0, segment - 2);
      int last = std::min(segments - 1, segment + 2);
      float distance = squaredDistanceToSegment(data.path, first, x, y);
      segment = first;
      for (int s = first + 1; s <= last; s++) {
        const float d = squaredDistanceToSegment(data.path, s, x, y);
        if (d < distance) {
          distance = d;
          segment = s;
        }
      }
      while (segment == last && last + 1 < segments) {
        const float d = squaredDistanceToSegment(data.path, ++last, x, y);
        if (d >= distance) {
          break;
        }
        distance = d;
        segment = last;
      }
      while (segment == first && first > 0) {
        const float d = squaredDistanceToSegment(data.path, --first, x, y);
        if (d >= distance) {
          break;
        }
        distance = d;
        segment = first;
      }

      distance = std::sqrt(distance);
      if (distance > max_route_deviation_) {
        left_the_band = true;
        break;
      }

      // Quadratic inside the inner band, then a barrier rising towards the outer band.
      if (distance <= filter_dist_) {
        const float ratio = distance / filter_dist_;
        total_cost += ratio * ratio;
      } else {
        const float room_left = std::max(1e-3f, max_route_deviation_ - distance);
        total_cost += 1.0f + (distance - filter_dist_) / room_left;
      }
    }

    if (left_the_band) {
      data.costs(i) += rejection_cost_;
    } else {
      data.costs(i) += std::pow(weight_ * total_cost / strided_cols, power_);
    }
  }
}

}  // namespace mppi::critics

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
  mppi::critics::RouteDeviationCritic,
  mppi::critics::CriticFunction)
