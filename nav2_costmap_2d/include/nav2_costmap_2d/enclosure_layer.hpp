// Copyright (c) 2026 Lautaro Petrigh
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

#ifndef NAV2_COSTMAP_2D__ENCLOSURE_LAYER_HPP_
#define NAV2_COSTMAP_2D__ENCLOSURE_LAYER_HPP_

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "nav2_msgs/srv/set_enclosure.hpp"
#include "nav2_ros_common/service_server.hpp"
#include "rclcpp/parameter.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "nav2_costmap_2d/layer.hpp"

namespace nav2_costmap_2d
{

/**
 * @class EnclosureLayer
 * @brief Takes in a polygon to update the costmap to its enclosed content
 */
class EnclosureLayer : public Layer
{
public:
  /**
   * @struct ZoneExtent
   * @brief The extent a geofence requires of the master costmap
   *
   * An origin in metres, a size in cells and a resolution: the tuple
   * LayeredCostmap::resizeMap takes. Derived from a geofence's bounding box, padded
   * and snapped outward to whole cells.
   */
  struct ZoneExtent
  {
    double origin_x{0.0};
    double origin_y{0.0};
    unsigned int size_x{0};
    unsigned int size_y{0};
    double resolution{0.0};

    /**
     * @brief Whether a costmap still has this extent's origin, size and resolution
     * @param master The costmap to compare against
     */
    bool matches(const Costmap2D & master) const;
  };

  EnclosureLayer() = default;
  ~EnclosureLayer() = default;

  /**
   * @brief Activate this layer
   */
  void activate() override;
  /**
   * @brief Deactivate this layer
   */
  void deactivate() override;

  /**
   * @brief Reset this layer
   */
  void reset() override;

  /**
   * @brief Reports that no clearing operation is required
   */
  bool isClearable() override;

  /**
   * @brief Update the bounds of the master costmap by this layer's update dimensions
   * @param robot_x X pose of robot
   * @param robot_y Y pose of robot
   * @param robot_yaw Robot orientation
   * @param min_x X min map coord of the window to update
   * @param min_y Y min map coord of the window to update
   * @param max_x X max map coord of the window to update
   * @param max_y Y max map coord of the window to update
   */
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw, double * min_x,
    double * min_y, double * max_x, double * max_y) override;

  /**
   * @brief Update the costs in the master costmap.
   * @param master_grid The master costmap grid to update
   * @param min_i X min cell index of the window to update
   * @param min_j Y min cell index of the window to update
   * @param max_i X max cell index of the window to update
   * @param max_j Y max cell index of the window to update
   */
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;

protected:
  /**
   * @brief Initializes the layer on startup
   */
  void onInitialize() override;

  /**
   * @brief Validate a geofence and hold it for the next update cycle
   *
   * The polygon is transformed into the costmap's global frame and checked against
   * the master costmap.
   *
   * @param geofence Polygon in any frame TF can resolve to the costmap's global frame
   * @param message Human readable reason, set whether or not the geofence was accepted
   * @return True if the geofence was accepted
   */
  bool setGeofence(const geometry_msgs::msg::PolygonStamped & geofence, std::string & message);

private:
  /**
   * @brief Apply a geofence to the master costmap, resizing it to the geofence's extent
   * @param geofence Polygon in the costmap's global frame
   */
  void applyGeofence(const std::vector<geometry_msgs::msg::Point> & geofence);

  /**
   * @brief Compute the costmap extent a geofence requires
   *
   * Pads the geofence's bounding box, snaps the origin down to a whole
   * multiple of the resolution and sizes the grid to cover the padded extent.
   *
   * @param geofence Polygon in the costmap's gll frame
   * @param resolution Costmap resolution in m/pobaix
   * @param reason Set to why the geofence was rejected, when it is
   * @return The extent the geofence requires, or nullopt if it yields no usable one
   */
  std::optional<ZoneExtent> geofenceExtent(
    const std::vector<geometry_msgs::msg::Point> & geofence, double resolution,
    std::string & reason) const;

  /**
   * @brief Validate a geofence already in the costmap's global frame and hold it
   * @param geofence Polygon in the costmap's global frame
   * @param message Human readable reason, set whether or not the geofence was accepted
   * @return True if the geofence was accepted
   */
  bool acceptGeofence(std::vector<geometry_msgs::msg::Point> geofence, std::string & message);

  /**
   * @brief Service callback setting the operational geofence
   */
  void setEnclosureCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<nav2_msgs::srv::SetEnclosure::Request> request,
    std::shared_ptr<nav2_msgs::srv::SetEnclosure::Response> response);

  /**
   * @brief Make the geofence from the given string.
   *
   * Format should be bracketed array of arrays of floats, like so: [[1.0, 2.2], [3.3, 4.2], ...]
   *
   * @return True if the string yielded a geofence of at least three points
   */
  bool makeGeofenceFromString(
    const std::string & geofence_string,
    std::vector<geometry_msgs::msg::Point> & geofence);

  /**
   * @brief Whether the master costmap still matches the extent this layer applied
   * @param master The master costmap
   */
  bool masterMatchesExtent(const Costmap2D & master) const;

  /**
   * @brief Whether this layer is permitted to size the master costmap
   */
  bool usesMasterCostmapSize() const;

  /**
   * @brief Callback executed before a parameter change is applied, to reject invalid updates
   * @param parameters The parameters that are about to be set
   */
  rcl_interfaces::msg::SetParametersResult validateParameterUpdatesCallback(
    const std::vector<rclcpp::Parameter> & parameters);

  /**
   * @brief Callback executed after a parameter change has been applied
   * @param parameters The parameters that were set
   */
  void updateParametersCallback(const std::vector<rclcpp::Parameter> & parameters);

  // Parameters
  double extent_padding_{0.0};
  int max_extent_cells_{16000000};
  double transform_staleness_threshold_{0.0};

  // The geofence last accepted, in the costmap's global frame, and whether it still has to
  // be applied. Written by the service and the parameter callback, read by updateBounds.
  std::mutex geofence_mutex_;
  std::vector<geometry_msgs::msg::Point> geofence_;
  bool geofence_pending_{false};

  // The claim this layer currently holds on the master, empty until it has resized one
  std::optional<ZoneExtent> active_extent_;

  nav2::ServiceServer<nav2_msgs::srv::SetEnclosure>::SharedPtr set_enclosure_service_;

  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr post_set_params_handler_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr on_set_params_handler_;
};

}  // namespace nav2_costmap_2d

#endif  // NAV2_COSTMAP_2D__ENCLOSURE_LAYER_HPP_
