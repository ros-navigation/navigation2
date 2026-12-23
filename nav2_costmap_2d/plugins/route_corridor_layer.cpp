// Copyright (c) 2026 Xinyi Ye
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

#include "nav2_costmap_2d/route_corridor_layer.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include "pluginlib/class_list_macros.hpp"
#include "nav2_ros_common/transform_manager.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

PLUGINLIB_EXPORT_CLASS(nav2_costmap_2d::RouteCorridorLayer, nav2_costmap_2d::Layer)

using nav2_costmap_2d::FREE_SPACE;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;

namespace nav2_costmap_2d
{

void RouteCorridorLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("RouteCorridorLayer: failed to lock node");
  }

  // Declare parameters
  enabled_ = node->declare_or_get_parameter(name_ + "." + "enabled", true);
  max_deviation_ = node->declare_or_get_parameter(name_ + ".max_deviation", 1.0);
  const auto recovery_cost = node->declare_or_get_parameter(
    name_ + "." + "recovery_cost", 200);

  if (!std::isfinite(max_deviation_) || max_deviation_ <= 0.0) {
    throw std::invalid_argument("RouteCorridorLayer: max_deviation must be positive and finite");
  }
  if (recovery_cost < 1 || recovery_cost >= INSCRIBED_INFLATED_OBSTACLE) {
    throw std::invalid_argument(
            "RouteCorridorLayer: recovery_cost must be between 1 and " +
            std::to_string(INSCRIBED_INFLATED_OBSTACLE - 1));
  }
  recovery_cost_ = static_cast<unsigned char>(recovery_cost);
  current_ = true;

  default_value_ = FREE_SPACE;
  matchSize();

  // Path subscriber and pathCallback
  path_sub_ = node->create_subscription<nav_msgs::msg::Path>(
    joinWithParentNamespace("plan"),
    std::bind(&RouteCorridorLayer::pathCallback, this, std::placeholders::_1),
    rclcpp::QoS(1).reliable(), callback_group_);

  // Dynamic reconfigure
  post_set_params_handler_ = node->add_post_set_parameters_callback(
    std::bind(
      &RouteCorridorLayer::updateParametersCallback,
      this, std::placeholders::_1));
}

void RouteCorridorLayer::updateParametersCallback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  for (const auto & parameter : parameters) {
    if (parameter.get_name() != name_ + ".enabled" ||
      parameter.get_type() != rclcpp::ParameterType::PARAMETER_BOOL)
    {
      continue;
    }
    std::lock_guard<Costmap2D::mutex_t> guard(*layered_costmap_->getCostmap()->getMutex());
    if (enabled_ != parameter.as_bool()) {
      enabled_ = parameter.as_bool();
      setCurrent(false);
    }
    RCLCPP_INFO(logger_, "Set %s to %s", parameter.get_name().c_str(), enabled_ ? "true" : "false");
  }
}

void RouteCorridorLayer::matchSize()
{
  std::lock_guard<std::mutex> lock(mutex_);
  CostmapLayer::matchSize();
  built_ = false;
}

void RouteCorridorLayer::pathCallback(const nav_msgs::msg::Path::SharedPtr path)
{
  nav_msgs::msg::Path transformed_path;
  transformed_path.header = path->header;
  transformed_path.poses.reserve(path->poses.size());
  // RCLCPP_INFO(
  // logger_, "Corridor received path: %zu poses, frame='%s'",
  // path->poses.size(), path->header.frame_id.c_str());
  const auto & frame = path->header.frame_id.empty() && !path->poses.empty() ?
    path->poses.front().header.frame_id : path->header.frame_id;
  transformed_path.header.frame_id = frame;
  for (auto pose : path->poses) {
    if (pose.header.frame_id.empty()) {
      pose.header = transformed_path.header;
    }

    if (pose.header.frame_id != frame) {
      auto transformed = transform_manager_->transformStampedPose(frame, pose, 0.1);
      if (!transformed) {
        RCLCPP_WARN(logger_, "Unable to transform corridor path to %s", frame.c_str());
        return;
      }
      pose = std::move(*transformed);
    }
    transformed_path.poses.push_back(std::move(pose));
  }
  std::lock_guard<std::mutex> lock(mutex_);
  path_ = std::move(transformed_path);  // Incoming path replaces the previous path.
  built_ = false;
}

void RouteCorridorLayer::updateCosts(
  Costmap2D & master, int min_i, int min_j, int max_i, int max_j)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!enabled_) {
    return;
  }
  std::lock_guard<Costmap2D::mutex_t> grid_lock(*getMutex());
  if (!built_ || getSizeInCellsX() != master.getSizeInCellsX() ||
    getSizeInCellsY() != master.getSizeInCellsY() ||
    getResolution() != master.getResolution() ||
    getOriginX() != master.getOriginX() ||
    getOriginY() != master.getOriginY() ||
    (!path_.poses.empty() && path_.header.frame_id != layered_costmap_->getGlobalFrameID()))
  {
    buildMask(master);
    if (!built_) {
      setCurrent(false);
      return;
    }
  }
  // Assign high cost to the corridor boundary.
  const unsigned char outside_cost = pose_valid_ && !insideCorridor(robot_x_, robot_y_) ?
    recovery_cost_ : LETHAL_OBSTACLE;
  // The mask is rebuilt whenever the master geometry changes, so indices match.
  for (const size_t index : boundary_indices_) {
    const int x = static_cast<int>(index % getSizeInCellsX());
    const int y = static_cast<int>(index / getSizeInCellsX());
    costmap_[index] = outside_cost;
    if (x >= min_i && x < max_i && y >= min_j && y < max_j) {
      master.setCost(x, y, outside_cost == LETHAL_OBSTACLE ? LETHAL_OBSTACLE :
        std::max(master.getCost(x, y), outside_cost));  // Preserve the original cost.
    }
  }
  current_ = true;
}

void RouteCorridorLayer::buildMask(Costmap2D & master)
{
  std::optional<geometry_msgs::msg::TransformStamped> transform;
  const auto & frame = layered_costmap_->getGlobalFrameID();
  if (!path_.poses.empty() && path_.header.frame_id != frame) {
    transform = transform_manager_->getLatestTransform(frame, path_.header.frame_id);
    if (!transform) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 2000, "Unable to transform corridor from %s to %s",
        path_.header.frame_id.c_str(), frame.c_str());
      built_ = false;
      return;
    }
  }
  resizeMap(
    master.getSizeInCellsX(), master.getSizeInCellsY(), master.getResolution(),
    master.getOriginX(), master.getOriginY());
  const int width = static_cast<int>(getSizeInCellsX());
  const int height = static_cast<int>(getSizeInCellsY());
  const size_t cell_count = static_cast<size_t>(width) * height;
  corridor_cells_.assign(cell_count, false);  // A boolean mask of corridor cells.
  std::vector<size_t> corridor_indices;
  // Consecutive poses define each straight route segment.
  for (size_t i = 1; i < path_.poses.size(); ++i) {
    auto start = path_.poses[i - 1].pose.position;
    auto end = path_.poses[i].pose.position;
    if (transform) {
      tf2::doTransform(start, start, *transform);
      tf2::doTransform(end, end, *transform);
    }
    const double dx = end.x - start.x;
    const double dy = end.y - start.y;
    const double length_sq = dx * dx + dy * dy;
    int unused_x, min_y, max_y;
    master.worldToMapEnforceBounds(
      master.getOriginX(), std::min(start.y, end.y) - max_deviation_,
      unused_x, min_y);
    master.worldToMapEnforceBounds(
      master.getOriginX(), std::max(start.y, end.y) + max_deviation_,
      unused_x, max_y);

    // Iterate only the region near the segments to save compute.
    // Mark corridor cells and cache their indices for later boundary expansion.
    for (int y = min_y; y < height && y <= max_y; ++y) {
      double wx, wy;
      master.mapToWorld(0, y, wx, wy);  // Center of the cell in world coordinates.
      double t_min = 0.0;
      double t_max = 1.0;
      if (dy != 0.0) {
        const double t1 = (wy - max_deviation_ - start.y) / dy;
        const double t2 = (wy + max_deviation_ - start.y) / dy;
        t_min = std::clamp(std::min(t1, t2), 0.0, 1.0);
        t_max = std::clamp(std::max(t1, t2), 0.0, 1.0);
      }
      const double x1 = start.x + t_min * dx;
      const double x2 = start.x + t_max * dx;
      int min_x, max_x, unused_y;
      master.worldToMapEnforceBounds(
        std::min(x1, x2) - max_deviation_, wy, min_x, unused_y);
      master.worldToMapEnforceBounds(
        std::max(x1, x2) + max_deviation_, wy, max_x, unused_y);
      for (int x = min_x; x < width && x <= max_x; ++x) {
        const size_t index = static_cast<size_t>(y) * width + x;
        if (corridor_cells_[index]) {
          continue;
        }
        master.mapToWorld(x, y, wx, wy);
        const double t = length_sq > 0.0 ? std::clamp(
          ((wx - start.x) * dx + (wy - start.y) * dy) / length_sq,
          0.0, 1.0) : 0.0;
        if (std::hypot(wx - start.x - t * dx, wy - start.y - t * dy) <=
          max_deviation_)
        {
          corridor_cells_[index] = true;
          corridor_indices.push_back(index);
        }
      }
    }
  }
  // Expand from corridor cells for 3 pixels.
  constexpr int boundary_width = 3;
  boundary_indices_.clear();
  for (const size_t index : corridor_indices) {
    const int x = static_cast<int>(index % width);
    const int y = static_cast<int>(index / width);
    for (int dy = -boundary_width; dy <= boundary_width; ++dy) {
      for (int dx = -boundary_width; dx <= boundary_width; ++dx) {
        const int nx = x + dx;
        const int ny = y + dy;
        if (dx * dx + dy * dy > boundary_width * boundary_width ||
          nx < 0 || ny < 0 || nx >= width || ny >= height)
        {
          continue;
        }
        const size_t neighbor = static_cast<size_t>(ny) * width + nx;
        if (!corridor_cells_[neighbor] && costmap_[neighbor] == FREE_SPACE) {
          costmap_[neighbor] = LETHAL_OBSTACLE;
          boundary_indices_.push_back(neighbor);
        }
      }
    }
  }
  built_ = true;
//   // Measure construction time.
//   const double build_ms = std::chrono::duration<double, std::milli>(
//     std::chrono::steady_clock::now() - build_start).count();
//   RCLCPP_INFO(
//     logger_, "Built corridor mask in %.3f ms (%u x %u cells, "
//     "%zu corridor cells, %zu boundary cells; excludes publishing)",
//     build_ms, getSizeInCellsX(), getSizeInCellsY(),
//     corridor_indices.size(), boundary_indices_.size());
}

bool RouteCorridorLayer::insideCorridor(double wx, double wy) const
{
  unsigned int mx, my;
  const auto * costmap = layered_costmap_->getCostmap();
  if (!costmap->worldToMap(wx, wy, mx, my)) {
    return false;
  }
  const auto index = static_cast<std::size_t>(my) * getSizeInCellsX() + mx;
  return corridor_cells_[index];
}

// Update the bounds to include the entire master costmap
void RouteCorridorLayer::updateBounds(
  double robot_x, double robot_y, double /*robot_yaw*/,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  std::lock_guard<std::mutex> lock(mutex_);
  // Refresh the old boundary once before LayeredCostmap marks the disabled layer current.
  if (!enabled_ && current_) {
    return;
  }
  robot_x_ = robot_x;
  robot_y_ = robot_y;
  pose_valid_ = std::isfinite(robot_x) && std::isfinite(robot_y);
  const auto * map = layered_costmap_->getCostmap();
  *min_x = std::min(*min_x, map->getOriginX());
  *min_y = std::min(*min_y, map->getOriginY());
  *max_x = std::max(*max_x, map->getOriginX() + map->getSizeInMetersX());
  *max_y = std::max(*max_y, map->getOriginY() + map->getSizeInMetersY());
}

// Reset clears path segments, empty both masks
void RouteCorridorLayer::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  path_.poses.clear();
  built_ = false;
  boundary_indices_.clear();
  std::fill(corridor_cells_.begin(), corridor_cells_.end(), false);
  std::lock_guard<Costmap2D::mutex_t> grid_lock(*getMutex());
  resetMaps();
}
}  // namespace nav2_costmap_2d
