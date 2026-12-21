// Copyright (c) 2026 Sebastian Solarte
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

#include "nav2_collision_monitor/approach_visualizer.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <utility>

#include "geometry_msgs/msg/point.hpp"
#include "std_msgs/msg/color_rgba.hpp"

namespace nav2_collision_monitor
{

namespace
{

constexpr int STEPS_MARKER_ID = 0;
constexpr int COLLISION_MARKER_ID = 1;
constexpr double STEPS_LINE_WIDTH = 0.01;
constexpr double COLLISION_LINE_WIDTH = 0.04;

/**
 * @brief Color for the share of the commanded velocity kept by the robot:
 * red (0, stop) -> yellow -> green (1, full velocity)
 */
std_msgs::msg::ColorRGBA velocityShareColor(const double share)
{
  const double s = std::clamp(share, 0.0, 1.0);
  std_msgs::msg::ColorRGBA color;
  color.r = s < 0.5 ? 1.0f : static_cast<float>(2.0 * (1.0 - s));
  color.g = s < 0.5 ? static_cast<float>(2.0 * s) : 1.0f;
  color.b = 0.0f;
  color.a = 1.0f;
  return color;
}

/**
 * @brief Moves a shape vertex from the simulated robot frame to the base frame: p = R * p' + pose
 */
geometry_msgs::msg::Point toBaseFrame(const Pose & pose, const Point & vertex)
{
  const double cos_theta = std::cos(pose.theta);
  const double sin_theta = std::sin(pose.theta);
  geometry_msgs::msg::Point p;
  p.x = pose.x + vertex.x * cos_theta - vertex.y * sin_theta;
  p.y = pose.y + vertex.x * sin_theta + vertex.y * cos_theta;
  return p;
}

}  // namespace

ApproachVisualizer::ApproachVisualizer(
  const nav2::LifecycleNode::WeakPtr & node, const std::string & base_frame_id)
: base_frame_id_(base_frame_id)
{
  auto node_shared = node.lock();
  if (!node_shared) {
    throw std::runtime_error{"Failed to lock node"};
  }
  publisher_ = node_shared->create_publisher<visualization_msgs::msg::MarkerArray>(
    "~/approach_simulation");
}

void ApproachVisualizer::activate()
{
  publisher_->on_activate();
}

void ApproachVisualizer::deactivate()
{
  publisher_->on_deactivate();
  entries_.clear();
}

bool ApproachVisualizer::hasSubscribers() const
{
  return publisher_->get_subscription_count() > 0;
}

void ApproachVisualizer::add(
  const Polygon & polygon, ApproachSimulation && simulation, const double collision_time)
{
  Entry entry;
  entry.polygon_name = polygon.getName();
  polygon.getPolygon(entry.shape);
  entry.simulation = std::move(simulation);
  entry.collision_time = collision_time;
  entries_.push_back(std::move(entry));
}

void ApproachVisualizer::publish()
{
  if (!hasSubscribers()) {
    entries_.clear();
    return;
  }

  auto marker_array = std::make_unique<visualization_msgs::msg::MarkerArray>();

  // Clear markers from previous cycle
  visualization_msgs::msg::Marker clear;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  marker_array->markers.push_back(clear);

  for (const Entry & entry : entries_) {
    const std::vector<Pose> & poses = entry.simulation.poses;
    const std::vector<Point> & shape = entry.shape;
    if (poses.empty() || shape.empty() || entry.simulation.time_before_collision <= 0.0) {
      continue;
    }

    visualization_msgs::msg::Marker base;
    base.header.frame_id = base_frame_id_;
    base.header.stamp = rclcpp::Time(0, 0);
    base.ns = entry.polygon_name;
    base.action = visualization_msgs::msg::Marker::ADD;
    base.pose.orientation.w = 1.0;
    base.lifetime = rclcpp::Duration(0, 0);
    base.frame_locked = true;

    // Pose on step k corresponds to the k * simulation_time_step collision time
    auto stepColor = [&entry](const std::size_t step) {
        return velocityShareColor(
          static_cast<double>(step) * entry.simulation.simulation_time_step /
          entry.simulation.time_before_collision);
      };

    // All simulated footprints, colored per step
    visualization_msgs::msg::Marker steps = base;
    steps.id = STEPS_MARKER_ID;
    steps.type = visualization_msgs::msg::Marker::LINE_LIST;
    steps.scale.x = STEPS_LINE_WIDTH;
    steps.points.reserve(poses.size() * shape.size() * 2);
    steps.colors.reserve(poses.size() * shape.size() * 2);
    for (std::size_t step = 0; step < poses.size(); ++step) {
      const std_msgs::msg::ColorRGBA color = stepColor(step);
      for (std::size_t i = 0; i < shape.size(); ++i) {
        steps.points.push_back(toBaseFrame(poses[step], shape[i]));
        steps.points.push_back(toBaseFrame(poses[step], shape[(i + 1) % shape.size()]));
        steps.colors.push_back(color);
        steps.colors.push_back(color);
      }
    }
    marker_array->markers.push_back(std::move(steps));

    // The simulation stops on the step where the collision occurred: highlight it
    if (entry.collision_time >= 0.0) {
      visualization_msgs::msg::Marker collision = base;
      collision.id = COLLISION_MARKER_ID;
      collision.type = visualization_msgs::msg::Marker::LINE_STRIP;
      collision.scale.x = COLLISION_LINE_WIDTH;
      collision.color = stepColor(poses.size() - 1);
      for (const Point & vertex : shape) {
        collision.points.push_back(toBaseFrame(poses.back(), vertex));
      }
      collision.points.push_back(collision.points.front());  // Close the shape
      marker_array->markers.push_back(std::move(collision));
    }
  }

  publisher_->publish(std::move(marker_array));
  entries_.clear();
}

}  // namespace nav2_collision_monitor
