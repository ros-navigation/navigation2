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

#ifndef NAV2_COLLISION_MONITOR__APPROACH_VISUALIZER_HPP_
#define NAV2_COLLISION_MONITOR__APPROACH_VISUALIZER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "visualization_msgs/msg/marker_array.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"

#include "nav2_collision_monitor/types.hpp"
#include "nav2_collision_monitor/polygon.hpp"

namespace nav2_collision_monitor
{

/// @brief Rollout of an APPROACH polygon, as passed to ApproachVisualizer::publish()
struct PolygonRollout
{
  /// @brief Polygon the rollout was made for
  std::shared_ptr<const Polygon> polygon;
  /// @brief Result of Polygon::getCollisionRollout()
  CollisionRolloutResult rollout;
};

/**
 * @brief Publishes the robot movement simulated by APPROACH polygons on ~/approach_simulation.
 * Each simulation step is drawn as the polygon shape placed at the simulated robot pose,
 * colored by the time of collision on that step over time_before_collision
 * (red = stop, green = no speed reduction). The step where the collision occurred
 * is highlighted.
 */
class ApproachVisualizer
{
public:
  /**
   * @brief Creates the ~/approach_simulation publisher on the given node
   * @param node Node to create the publisher on
   * @param base_frame_id Robot base frame, the frame of the simulated poses
   */
  ApproachVisualizer(
    const nav2::LifecycleNode::WeakPtr & node, const std::string & base_frame_id);

  /**
   * @brief Activates the publisher
   */
  void activate();

  /**
   * @brief Deactivates the publisher
   */
  void deactivate();

  /**
   * @brief Whether anyone listens to ~/approach_simulation
   * @return True if there is at least one subscriber
   */
  bool hasSubscribers() const;

  /**
   * @brief Publishes the given rollouts, replacing the previously published ones
   * @param rollouts Rollouts of the APPROACH polygons evaluated in the current cycle
   */
  void publish(const std::vector<PolygonRollout> & rollouts);

private:
  /// @brief Robot base frame
  std::string base_frame_id_;
  /// @brief Simulated footprints publisher
  nav2::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr publisher_;
};  // class ApproachVisualizer

}  // namespace nav2_collision_monitor

#endif  // NAV2_COLLISION_MONITOR__APPROACH_VISUALIZER_HPP_
