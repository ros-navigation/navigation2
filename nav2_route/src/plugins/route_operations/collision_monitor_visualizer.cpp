// Copyright (c) 2026 AnandOmmi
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

#include <string>

#include "nav2_route/plugins/route_operations/collision_monitor_visualizer.hpp"

namespace nav2_route
{

CollisionMonitorVisualizer::CollisionMonitorVisualizer(
  const nav2::LifecycleNode::SharedPtr & node, const std::string & topic)
{
  publisher_ = node->create_publisher<visualization_msgs::msg::Marker>(topic);
  publisher_->on_activate();

  cells_.ns = "checked_cells";
  cells_.type = visualization_msgs::msg::Marker::POINTS;
  cells_.pose.position.z = 0.1;  // Above the edges of the route graph visualization
  cells_.pose.orientation.w = 1.0;
}

void CollisionMonitorVisualizer::reset()
{
  cells_.points.clear();
  cells_.colors.clear();
}

void CollisionMonitorVisualizer::addCell(
  const nav2_costmap_2d::Costmap2D & costmap,
  const unsigned int mx, const unsigned int my, const bool in_collision)
{
  if (!hasSubscribers()) {
    return;
  }

  geometry_msgs::msg::Point point;
  costmap.mapToWorld(mx, my, point.x, point.y);
  cells_.points.push_back(point);

  // Yellow if free, red if in collision
  std_msgs::msg::ColorRGBA color;
  color.r = 1.0f;
  color.g = in_collision ? 0.0f : 1.0f;
  color.a = 1.0f;
  cells_.colors.push_back(color);
}

void CollisionMonitorVisualizer::publish(
  const nav2_costmap_2d::Costmap2D & costmap,
  const std::string & frame_id, const rclcpp::Time & stamp)
{
  if (!hasSubscribers()) {
    return;
  }

  cells_.header.frame_id = frame_id;
  cells_.header.stamp = stamp;
  // Remove the previous cells if none could be checked this time
  cells_.action = cells_.points.empty() ?
    visualization_msgs::msg::Marker::DELETE : visualization_msgs::msg::Marker::ADD;
  cells_.scale.x = costmap.getResolution();
  cells_.scale.y = costmap.getResolution();
  publisher_->publish(cells_);
}

bool CollisionMonitorVisualizer::hasSubscribers() const
{
  return publisher_->get_subscription_count() > 0;
}

}  // namespace nav2_route
