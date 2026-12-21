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

#include <string>
#include <vector>

#include "visualization_msgs/msg/marker_array.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"

#include "nav2_collision_monitor/types.hpp"
#include "nav2_collision_monitor/polygon.hpp"

namespace nav2_collision_monitor
{

/**
 * @brief Publishes the robot movement simulated by APPROACH polygons on ~/approach_simulation.
 * Each simulation step is drawn as the polygon shape placed at the simulated robot pose,
 * colored by the share of the commanded velocity the robot keeps if the collision occurs
 * on that step (red = stop, green = full velocity). The step where the collision occurred
 * is highlighted.
 * add() only stores data and is cheap, as it runs before the velocity command is published.
 * Markers are built in publish(), which is expected to be called after the velocity command.
 */
class ApproachVisualizer
{
public:
  /**
   * @brief Creates the ~/approach_simulation publisher on the given node
   * @param node Collision Monitor node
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
   * @brief Stores the simulation of one APPROACH polygon for the current cycle
   * @param polygon Polygon whose simulation it is
   * @param simulation Simulation filled by Polygon::getCollisionTime()
   * @param collision_time Time returned by Polygon::getCollisionTime(), negative if no collision
   */
  void add(const Polygon & polygon, ApproachSimulation && simulation, double collision_time);

  /**
   * @brief Publishes the simulations stored since the last call, replacing the
   * previously published ones, and clears the stored simulations
   */
  void publish();

private:
  /// @brief Simulation of one APPROACH polygon stored for the current cycle
  struct Entry
  {
    std::string polygon_name;
    std::vector<Point> shape;
    ApproachSimulation simulation;
    double collision_time;
  };

  /// @brief Robot base frame
  std::string base_frame_id_;
  /// @brief Simulated footprints publisher
  nav2::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr publisher_;
  /// @brief Simulations stored for the current cycle
  std::vector<Entry> entries_;
};  // class ApproachVisualizer

}  // namespace nav2_collision_monitor

#endif  // NAV2_COLLISION_MONITOR__APPROACH_VISUALIZER_HPP_
