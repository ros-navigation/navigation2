// Copyright (c) 2026, Aniruddh Yelluri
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

#ifndef NAV2_COSTMAP_2D__GEOFENCE_LAYER_HPP_
#define NAV2_COSTMAP_2D__GEOFENCE_LAYER_HPP_

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_msgs/srv/set_fence.hpp"
#include "nav2_ros_common/service_server.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "rclcpp/parameter.hpp"
#include "tf2/time.hpp"

namespace nav2_costmap_2d
{

/**
 * @brief Size a non-rolling costmap to the bounding box of a supplied polygon.
 * Load first so later layers see the new grid. A request resizes the map once,
 * without locking its size or marking obstacles. The upper grid edges are exclusive.
 * The read-only max_cells parameter limits each grid (default 16,777,216 cells).
 * An empty startup polygon leaves the map unchanged. Changes made while inactive
 * are checked on activation. Disabling the layer discards pending requests.
 */
class GeofenceLayer : public Layer
{
public:
  GeofenceLayer() = default;
  ~GeofenceLayer() override = default;

  void onInitialize() override;
  void activate() override;
  /// Discard unapplied requests without changing the current grid.
  void deactivate() override;

  void reset() override {}
  bool isClearable() override {return false;}

  /// Apply pending bounds before subsequent plugins calculate their updates.
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;

  void updateCosts(Costmap2D &, int, int, int, int) override {}

protected:
  /// Queue the polygon in the global frame for the next costmap update.
  void setFenceCallback(
    const std::shared_ptr<nav2_msgs::srv::SetFence::Request> request,
    std::shared_ptr<nav2_msgs::srv::SetFence::Response> response);

private:
  /// Check configured bounds before startup or after an inactive parameter change.
  void loadPolygon(const std::string & polygon, bool enabled);

  /// Validate the complete parameter transaction without changing the pending request.
  rcl_interfaces::msg::SetParametersResult validateParameterUpdatesCallback(
    const std::vector<rclcpp::Parameter> & parameters);

  /// Apply enabled and fence_polygon together after all validators accept the update.
  void updateParametersCallback(const std::vector<rclcpp::Parameter> & parameters);

  struct WorldBounds
  {
    double min_x;
    double min_y;
    double max_x;
    double max_y;
  };

  struct MapGeometry
  {
    double origin_x;
    double origin_y;
    unsigned int size_x;
    unsigned int size_y;
  };

  /// Parse global-frame vertices using the costmap footprint syntax.
  static bool parsePolygon(const std::string & polygon, WorldBounds & bounds, std::string & reason);

  /// Compute the axis-aligned bounds in the global frame.
  static bool computeBounds(
    const std::vector<geometry_msgs::msg::Point> & points, WorldBounds & bounds,
    std::string & reason);

  /// Snap outward and check size ownership and capacity under the master costmap mutex.
  bool computeMapGeometry(
    const WorldBounds & bounds, MapGeometry & geometry, std::string & reason) const;

  bool active_{false};
  std::optional<WorldBounds> pending_bounds_;
  uint64_t activation_{0};
  int64_t max_cells_{0};
  std::string configured_polygon_;
  std::string global_frame_;
  tf2::Duration transform_tolerance_;

  nav2::ServiceServer<nav2_msgs::srv::SetFence>::SharedPtr set_fence_service_;

  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr post_set_params_handler_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr on_set_params_handler_;
};

}  // namespace nav2_costmap_2d

#endif  // NAV2_COSTMAP_2D__GEOFENCE_LAYER_HPP_
