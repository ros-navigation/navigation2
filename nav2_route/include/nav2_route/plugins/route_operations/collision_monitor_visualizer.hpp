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

#ifndef NAV2_ROUTE__PLUGINS__ROUTE_OPERATIONS__COLLISION_MONITOR_VISUALIZER_HPP_
#define NAV2_ROUTE__PLUGINS__ROUTE_OPERATIONS__COLLISION_MONITOR_VISUALIZER_HPP_

#include <string>

#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "rclcpp/time.hpp"
#include "visualization_msgs/msg/marker.hpp"

namespace nav2_route
{

/**
 * @class CollisionMonitorVisualizer
 * @brief Visualizes the costmap cells evaluated by the CollisionMonitor route operation.
 * Cells are only collected and published while the topic has subscribers.
 */
class CollisionMonitorVisualizer
{
public:
  /**
   * @brief Constructor
   * @param node Node to create the publisher with
   * @param topic Topic to publish the checked cells to
   */
  CollisionMonitorVisualizer(
    const nav2::LifecycleNode::SharedPtr & node, const std::string & topic);

  /**
   * @brief Clears the cells to start a new collision check
   */
  void reset();

  /**
   * @brief Adds a checked cell
   * @param costmap Costmap the cell belongs to
   * @param mx Costmap cell X
   * @param my Costmap cell Y
   * @param in_collision Whether the cell is in collision
   */
  void addCell(
    const nav2_costmap_2d::Costmap2D & costmap,
    const unsigned int mx, const unsigned int my, const bool in_collision);

  /**
   * @brief Publishes the checked cells
   * @param costmap Costmap the cells belong to
   * @param frame_id Frame of the costmap, which may differ from the route's frame
   * @param stamp Time of the collision check
   */
  void publish(
    const nav2_costmap_2d::Costmap2D & costmap,
    const std::string & frame_id, const rclcpp::Time & stamp);

protected:
  /**
   * @brief Checks if anyone is listening to the topic
   * @return If there are any subscribers
   */
  bool hasSubscribers() const;

  nav2::Publisher<visualization_msgs::msg::Marker>::SharedPtr publisher_;
  visualization_msgs::msg::Marker cells_;
};

}  // namespace nav2_route

#endif  // NAV2_ROUTE__PLUGINS__ROUTE_OPERATIONS__COLLISION_MONITOR_VISUALIZER_HPP_
