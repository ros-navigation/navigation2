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

namespace mppi::critics
{

void RouteDeviationCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  getParam(filter_dist_, "filter_dist", 0.3f);
  getParam(max_route_deviation_, "max_route_deviation", 1.0f);
  getParam(rejection_cost_, "rejection_cost", 1000.0f);
  getParam(power_, "cost_power", 1);
  getParam(weight_, "cost_weight", 5.0f);
  getParam(trajectory_point_step_, "trajectory_point_step", 4);
  getParam(grid_resolution_, "grid_resolution", 0.05f);
  getParam(publish_grid_, "publish_grid", false);
  if (filter_dist_ <= 0.0f || max_route_deviation_ <= filter_dist_) {
    throw std::runtime_error{
            "RouteDeviationCritic: requires 0 < filter_dist < max_route_deviation"};
  }
  if (trajectory_point_step_ < 1) {
    throw std::runtime_error{"RouteDeviationCritic: trajectory_point_step must be at least 1"};
  }
  if (grid_resolution_ <= 0.0f) {
    throw std::runtime_error{"RouteDeviationCritic: grid_resolution must be above 0"};
  }

  if (publish_grid_) {
    grid_pub_ = parent_.lock()->create_publisher<nav_msgs::msg::OccupancyGrid>(
      "~/route_deviation_grid");
    grid_pub_->on_activate();
  }

  RCLCPP_INFO(
    logger_, "RouteDeviationCritic instantiated with %d power and %f weight.", power_, weight_);
}

void RouteDeviationCritic::score(CriticData & data)
{
  if (!enabled_ || data.path.x.size() == 0) {
    return;
  }

  // Copy the path into a Path message for the nav2_util geometry functions.
  const int path_size = data.path.x.size();
  path_.poses.resize(path_size);
  for (int i = 0; i < path_size; i++) {
    path_.poses[i].pose.position.x = data.path.x(i);
    path_.poses[i].pose.position.y = data.path.y(i);
  }

  // Make a grid covering the path plus max_route_deviation on every side.
  const float resolution = grid_resolution_;
  float min_x = data.path.x.minCoeff();
  float max_x = data.path.x.maxCoeff();
  float min_y = data.path.y.minCoeff();
  float max_y = data.path.y.maxCoeff();
  const float margin = max_route_deviation_ + 2.0f * resolution;
  const float origin_x = min_x - margin;
  const float origin_y = min_y - margin;
  const int width = std::ceil((max_x + margin - origin_x) / resolution);
  const int height = std::ceil((max_y + margin - origin_y) / resolution);

  // Every cell starts far away, then each path segment updates only the cells near it.
  distance_grid_.assign(width * height, 2.0f * margin);
  geometry_msgs::msg::Point cell_center;
  for (int s = 0; s < std::max(1, path_size - 1); s++) {
    const auto & start = path_.poses[s].pose;
    const auto & end = path_.poses[std::min(s + 1, path_size - 1)].pose;

    // Cells whose centre is within margin of this segment's bounding box.
    float left = std::min(start.position.x, end.position.x) - margin;
    float right = std::max(start.position.x, end.position.x) + margin;
    float bottom = std::min(start.position.y, end.position.y) - margin;
    float top = std::max(start.position.y, end.position.y) + margin;
    int first_col = std::floor((left - origin_x) / resolution);
    int last_col = std::floor((right - origin_x) / resolution);
    int first_row = std::floor((bottom - origin_y) / resolution);
    int last_row = std::floor((top - origin_y) / resolution);
    first_col = std::max(first_col, 0);
    last_col = std::min(last_col, width - 1);
    first_row = std::max(first_row, 0);
    last_row = std::min(last_row, height - 1);

    for (int row = first_row; row <= last_row; row++) {
      cell_center.y = origin_y + (row + 0.5f) * resolution;
      for (int col = first_col; col <= last_col; col++) {
        cell_center.x = origin_x + (col + 0.5f) * resolution;
        float d = nav2_util::geometry_utils::distance_to_path_segment(cell_center, start, end);
        if (d < distance_grid_[row * width + col]) {
          distance_grid_[row * width + col] = d;
        }
      }
    }
  }

  // Publish the grid as 0 on the path up to 100 at max_route_deviation.
  if (grid_pub_ && grid_pub_->get_subscription_count() > 0) {
    nav_msgs::msg::OccupancyGrid grid;
    grid.header = data.state.pose.header;
    grid.info.resolution = resolution;
    grid.info.width = width;
    grid.info.height = height;
    grid.info.origin.position.x = origin_x;
    grid.info.origin.position.y = origin_y;
    grid.info.origin.orientation.w = 1.0;
    grid.data.resize(width * height);
    for (int k = 0; k < width * height; k++) {
      grid.data[k] = std::min(100.0f, 100.0f * distance_grid_[k] / max_route_deviation_);
    }
    grid_pub_->publish(grid);
  }

  // Check every trajectory_point_step-th pose, counting back from the tip so it is always checked.
  const auto & traj_x = data.trajectories.x;
  const auto & traj_y = data.trajectories.y;
  for (int i = 0; i < traj_x.rows(); i++) {
    float total_cost = 0.0f;
    int checked_poses = 0;
    bool left_the_band = false;

    for (int t = traj_x.cols() - 1; t >= 0; t -= trajectory_point_step_) {
      // Position of the pose in grid cells, measured from the first cell centre.
      float grid_x = (traj_x(i, t) - origin_x) / resolution - 0.5f;
      float grid_y = (traj_y(i, t) - origin_y) / resolution - 0.5f;
      int col = std::floor(grid_x);
      int row = std::floor(grid_y);
      if (col < 0 || row < 0 || col + 1 >= width || row + 1 >= height) {
        left_the_band = true;
        break;
      }

      // Blend the four surrounding cells for a smooth distance.
      float fx = grid_x - col;
      float fy = grid_y - row;
      float bottom_left = distance_grid_[row * width + col];
      float bottom_right = distance_grid_[row * width + col + 1];
      float top_left = distance_grid_[(row + 1) * width + col];
      float top_right = distance_grid_[(row + 1) * width + col + 1];
      float bottom = bottom_left + fx * (bottom_right - bottom_left);
      float top = top_left + fx * (top_right - top_left);
      float distance = bottom + fy * (top - bottom);

      if (distance > max_route_deviation_) {
        left_the_band = true;
        break;
      }

      // Quadratic inside the inner band, then a barrier rising towards the outer band.
      if (distance <= filter_dist_) {
        float ratio = distance / filter_dist_;
        total_cost += ratio * ratio;
      } else {
        float room_left = std::max(1e-3f, max_route_deviation_ - distance);
        total_cost += 1.0f + (distance - filter_dist_) / room_left;
      }
      checked_poses++;
    }

    if (left_the_band) {
      data.costs(i) += rejection_cost_;
    } else {
      data.costs(i) += std::pow(weight_ * total_cost / checked_poses, power_);
    }
  }
}

}  // namespace mppi::critics

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
  mppi::critics::RouteDeviationCritic,
  mppi::critics::CriticFunction)
