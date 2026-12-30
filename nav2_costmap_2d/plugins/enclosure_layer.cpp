// Copyright (c) 2026, Lautaro Petrigh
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

#include "nav2_costmap_2d/enclosure_layer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "nav2_util/array_parser.hpp"
#include "tf2/convert.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#define EPSILON 1e-5

using rcl_interfaces::msg::ParameterType;

namespace nav2_costmap_2d
{

namespace
{

/**
 * @brief Compare two doubles within a tolerance
 */
bool isEqual(double a, double b, double epsilon)
{
  return std::abs(a - b) < epsilon;
}

}  // namespace

bool
EnclosureLayer::ZoneExtent::matches(const Costmap2D & master) const
{
  return master.getSizeInCellsX() == size_x &&
         master.getSizeInCellsY() == size_y &&
         isEqual(master.getOriginX(), origin_x, EPSILON) &&
         isEqual(master.getOriginY(), origin_y, EPSILON) &&
         isEqual(master.getResolution(), resolution, EPSILON);
}

void
EnclosureLayer::onInitialize()
{
  // Lock the node
  nav2::LifecycleNode::SharedPtr node = node_.lock();
  if (!node) {
    throw std::runtime_error{"EnclosureLayer: Failed to lock node"};
  }

  enabled_ = node->declare_or_get_parameter(name_ + "." + "enabled", true);
  extent_padding_ = node->declare_or_get_parameter(name_ + "." + "extent_padding", 0.0);
  max_extent_cells_ = node->declare_or_get_parameter(name_ + "." + "max_extent_cells", 16000000);
  transform_staleness_threshold_ = node->declare_or_get_parameter(
    name_ + "." + "transform_staleness_threshold", 0.0);
  const std::string geofence_string =
    node->declare_or_get_parameter(name_ + "." + "geofence", std::string(""));

  if (!usesMasterCostmapSize()) {
    RCLCPP_WARN(
      logger_,
      "EnclosureLayer: the costmap is rolling, so this layer may not size it. The layer "
      "will have no effect and geofences will be rejected.");
  }
  if (extent_padding_ < 0.0) {
    RCLCPP_FATAL(logger_, "EnclosureLayer: param extent_padding must be positive");
    throw std::runtime_error{"EnclosureLayer: param extent_padding must be positive"};
  }
  if (max_extent_cells_ <= 0) {
    RCLCPP_FATAL(logger_, "EnclosureLayer: param max_extent_cells must be greater than 0");
    throw std::runtime_error{"EnclosureLayer: param max_extent_cells must be greater than 0"};
  }

  if (!geofence_string.empty()) {
    std::vector<geometry_msgs::msg::Point> geofence;
    std::string message;
    if (makeGeofenceFromString(geofence_string, geofence) && !acceptGeofence(std::move(geofence),
        message))
    {
      RCLCPP_ERROR(logger_, "EnclosureLayer: %s", message.c_str());
    }
  }

  setCurrent(true);
}

void
EnclosureLayer::activate()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"EnclosureLayer: Failed to lock node"};
  }

  set_enclosure_service_ = node->create_service<nav2_msgs::srv::SetEnclosure>(
    name_ + "/set_enclosure",
    std::bind(
      &EnclosureLayer::setEnclosureCallback, this,
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3),
    callback_group_);

  // Add callbacks for dynamic parameters
  post_set_params_handler_ = node->add_post_set_parameters_callback(
    std::bind(
      &EnclosureLayer::updateParametersCallback,
      this, std::placeholders::_1));
  on_set_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(
      &EnclosureLayer::validateParameterUpdatesCallback,
      this, std::placeholders::_1));
}

void
EnclosureLayer::deactivate()
{
  set_enclosure_service_.reset();

  auto node = node_.lock();
  if (post_set_params_handler_ && node) {
    node->remove_post_set_parameters_callback(post_set_params_handler_.get());
  }
  post_set_params_handler_.reset();
  if (on_set_params_handler_ && node) {
    node->remove_on_set_parameters_callback(on_set_params_handler_.get());
  }
  on_set_params_handler_.reset();
}

void
EnclosureLayer::reset()
{
  // The geofence configuration is kept, the claim on the master is dropped and
  // re-applied on the next cycle.
  {
    std::lock_guard<std::mutex> guard(geofence_mutex_);
    geofence_pending_ = !geofence_.empty();
  }
  active_extent_.reset();
  setCurrent(false);
}

bool
EnclosureLayer::isClearable()
{
  return false;
}

void
EnclosureLayer::updateBounds(
  double /*robot_x*/, double /*robot_y*/, double /*robot_yaw*/,
  double * /*min_x*/, double * /*min_y*/,
  double * /*max_x*/, double * /*max_y*/)
{
  if (!enabled_) {
    return;
  }

  std::vector<geometry_msgs::msg::Point> geofence;
  {
    std::lock_guard<std::mutex> guard(geofence_mutex_);
    if (!geofence_pending_) {
      return;
    }
    geofence = geofence_;
    geofence_pending_ = false;
  }

  applyGeofence(geofence);

  // No bounds are contributed. This layer writes no cells, so widening the window
  // would only make every other layer repaint for nothing.
}

std::optional<EnclosureLayer::ZoneExtent>
EnclosureLayer::geofenceExtent(
  const std::vector<geometry_msgs::msg::Point> & geofence, double resolution,
  std::string & reason) const
{
  if (geofence.size() < 3) {
    reason = "a geofence needs at least three points";
    return std::nullopt;
  }

  double min_x = std::numeric_limits<double>::max();
  double min_y = std::numeric_limits<double>::max();
  double max_x = std::numeric_limits<double>::lowest();
  double max_y = std::numeric_limits<double>::lowest();
  for (const auto & point : geofence) {
    min_x = std::min(min_x, point.x);
    min_y = std::min(min_y, point.y);
    max_x = std::max(max_x, point.x);
    max_y = std::max(max_y, point.y);
  }

  min_x -= extent_padding_;
  min_y -= extent_padding_;
  max_x += extent_padding_;
  max_y += extent_padding_;

  // A master whose origin is not aligned to its own resolution aliases against rolling costmaps,
  // a derived origin can just be snapped outward instead.
  min_x = std::floor(min_x / resolution) * resolution;
  min_y = std::floor(min_y / resolution) * resolution;

  const double size_x_m = max_x - min_x;
  const double size_y_m = max_y - min_y;
  if (size_x_m < resolution || size_y_m < resolution) {
    reason = "geofence extent of " + std::to_string(size_x_m) + " X " +
      std::to_string(size_y_m) + " m is smaller than one cell at " +
      std::to_string(resolution) + " m/pix";
    return std::nullopt;
  }

  const unsigned int cells_x = static_cast<unsigned int>(std::ceil(size_x_m / resolution));
  const unsigned int cells_y = static_cast<unsigned int>(std::ceil(size_y_m / resolution));

  // Checked before resizing: resizeMap() allocates cells_x * cells_y cells twice, once
  // for the primary costmap and once for the combined one.
  if (static_cast<double>(cells_x) * static_cast<double>(cells_y) > max_extent_cells_) {
    reason = "geofence of " + std::to_string(cells_x) + " X " + std::to_string(cells_y) +
      " cells exceeds max_extent_cells (" + std::to_string(max_extent_cells_) + ")";
    return std::nullopt;
  }

  return ZoneExtent{min_x, min_y, cells_x, cells_y, resolution};
}

bool
EnclosureLayer::acceptGeofence(
  std::vector<geometry_msgs::msg::Point> geofence,
  std::string & message)
{
  if (!usesMasterCostmapSize()) {
    message = "the costmap is rolling, so it cannot be sized to a geofence";
    return false;
  }

  if (!geofenceExtent(geofence, layered_costmap_->getCostmap()->getResolution(), message)) {
    return false;
  }

  {
    std::lock_guard<std::mutex> guard(geofence_mutex_);
    geofence_ = std::move(geofence);
    geofence_pending_ = true;
  }

  message = "geofence accepted, applying on the next costmap update";
  return true;
}

bool
EnclosureLayer::setGeofence(
  const geometry_msgs::msg::PolygonStamped & geofence,
  std::string & message)
{
  const std::string & global_frame = layered_costmap_->getGlobalFrameID();

  std::string tf_error_details;
  const auto transform_result = transform_manager_->getLatestTransform(
    global_frame, geofence.header.frame_id, transform_staleness_threshold_, &tf_error_details);
  if (!transform_result) {
    message = "could not transform the geofence from '" + geofence.header.frame_id + "' to '" +
      global_frame + "': " + tf_error_details;
    return false;
  }

  tf2::Transform tf2_transform;
  tf2::fromMsg(transform_result->transform, tf2_transform);

  std::vector<geometry_msgs::msg::Point> transformed;
  transformed.reserve(geofence.polygon.points.size());
  for (const auto & point : geofence.polygon.points) {
    const tf2::Vector3 p = tf2_transform * tf2::Vector3(point.x, point.y, 0.0);
    geometry_msgs::msg::Point transformed_point;
    transformed_point.x = p.x();
    transformed_point.y = p.y();
    transformed.push_back(transformed_point);
  }

  return acceptGeofence(std::move(transformed), message);
}

void
EnclosureLayer::setEnclosureCallback(
  const std::shared_ptr<rmw_request_id_t>/*request_header*/,
  const std::shared_ptr<nav2_msgs::srv::SetEnclosure::Request> request,
  std::shared_ptr<nav2_msgs::srv::SetEnclosure::Response> response)
{
  response->success = setGeofence(request->geofence, response->message);
  if (!response->success) {
    RCLCPP_ERROR(logger_, "EnclosureLayer: %s", response->message.c_str());
  }
}

void
EnclosureLayer::applyGeofence(const std::vector<geometry_msgs::msg::Point> & geofence)
{
  Costmap2D * master = layered_costmap_->getCostmap();
  const double resolution = master->getResolution();

  std::string reason;
  const std::optional<ZoneExtent> extent = geofenceExtent(geofence, resolution, reason);
  if (!extent) {
    // The geofence was validated when it was accepted, so this only happens if the
    // master's resolution changed underneath it.
    RCLCPP_ERROR(logger_, "EnclosureLayer: %s; geofence rejected.", reason.c_str());
    return;
  }

  // Re-applying our own geofence re-takes a lock we already hold, which is not a contest.
  if (layered_costmap_->isSizeLocked() && !masterMatchesExtent(*master)) {
    RCLCPP_WARN(
      logger_,
      "EnclosureLayer: the costmap size was already claimed by another layer. "
      "That layer may resize the master again and discard this geofence.");
  }

  RCLCPP_INFO(
    logger_, "EnclosureLayer: Resizing costmap to %u X %u at %f m/pix",
    extent->size_x, extent->size_y, extent->resolution);

  layered_costmap_->resizeMap(
    extent->size_x, extent->size_y, extent->resolution,
    extent->origin_x, extent->origin_y, true);

  // Remember the claim, so updateCosts can tell whether it still holds.
  active_extent_ = extent;
}

void
EnclosureLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int /*min_i*/, int /*min_j*/, int /*max_i*/, int /*max_j*/)
{
  if (!enabled_) {
    return;
  }

  // A republish resizes the master if sizes differ, so this layer can lose its geofence.
  if (active_extent_ && !masterMatchesExtent(master_grid)) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000,
      "EnclosureLayer: the costmap no longer matches the active geofence. "
      "Another layer has resized the master; the geofence is not in effect.");
  }
  setCurrent(true);
}

bool
EnclosureLayer::masterMatchesExtent(const Costmap2D & master) const
{
  return active_extent_ && active_extent_->matches(master);
}

bool
EnclosureLayer::usesMasterCostmapSize() const
{
  return !layered_costmap_->isRolling();
}

rcl_interfaces::msg::SetParametersResult
EnclosureLayer::validateParameterUpdatesCallback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  for (const auto & parameter : parameters) {
    const auto & param_type = parameter.get_type();
    const auto & param_name = parameter.get_name();
    if (param_name.find(name_ + ".") != 0) {
      continue;
    }

    if (param_type == ParameterType::PARAMETER_STRING &&
      param_name == name_ + "." + "geofence")
    {
      std::vector<geometry_msgs::msg::Point> geofence;
      std::string reason;
      if (!parameter.as_string().empty() &&
        (!makeGeofenceFromString(parameter.as_string(), geofence) ||
        !geofenceExtent(
          geofence, layered_costmap_->getCostmap()->getResolution(), reason)))
      {
        RCLCPP_WARN(
          logger_, "EnclosureLayer: rejecting geofence parameter update: %s", reason.c_str());
        result.successful = false;
        result.reason = reason;
      }
    } else if (param_type == ParameterType::PARAMETER_INTEGER &&  // NOLINT
      param_name == name_ + "." + "max_extent_cells" && parameter.as_int() <= 0)
    {
      RCLCPP_WARN(
        logger_, "max_extent_cells must be greater than 0. Rejecting parameter update.");
      result.successful = false;
      result.reason = "max_extent_cells must be greater than 0";
    } else if (param_type == ParameterType::PARAMETER_DOUBLE &&  // NOLINT
      param_name == name_ + "." + "extent_padding" && parameter.as_double() < 0.0)
    {
      RCLCPP_WARN(
        logger_, "extent_padding must be positive. Rejecting parameter update.");
      result.successful = false;
      result.reason = "extent_padding must be positive";
    }
  }
  return result;
}

void
EnclosureLayer::updateParametersCallback(const std::vector<rclcpp::Parameter> & parameters)
{
  bool reapply_zone = false;

  for (const auto & parameter : parameters) {
    const auto & param_type = parameter.get_type();
    const auto & param_name = parameter.get_name();
    if (param_name.find(name_ + ".") != 0) {
      continue;
    }

    if (param_type == ParameterType::PARAMETER_BOOL) {
      if (param_name == name_ + "." + "enabled" && enabled_ != parameter.as_bool()) {
        enabled_ = parameter.as_bool();
        setCurrent(false);
      }
    } else if (param_type == ParameterType::PARAMETER_DOUBLE) {  // NOLINT
      if (param_name == name_ + "." + "transform_staleness_threshold") {
        transform_staleness_threshold_ = parameter.as_double();
      } else if (param_name == name_ + "." + "extent_padding" &&  // NOLINT
        extent_padding_ != parameter.as_double())
      {
        extent_padding_ = parameter.as_double();
        // Padding only enters the extent when a geofence is applied.
        reapply_zone = true;
      }
    } else if (param_type == ParameterType::PARAMETER_INTEGER &&  // NOLINT
      param_name == name_ + "." + "max_extent_cells")
    {
      max_extent_cells_ = parameter.as_int();
    } else if (param_type == ParameterType::PARAMETER_STRING &&  // NOLINT
      param_name == name_ + "." + "geofence" && !parameter.as_string().empty())
    {
      std::vector<geometry_msgs::msg::Point> geofence;
      std::string message;
      if (makeGeofenceFromString(parameter.as_string(), geofence)) {
        // The geofence parameter carries no frame, so it is taken to be in the costmap's
        // global frame. Use the set_enclosure service for a geofence in any other frame.
        if (!acceptGeofence(std::move(geofence), message)) {
          RCLCPP_ERROR(logger_, "EnclosureLayer: %s", message.c_str());
        }
        reapply_zone = false;
      }
    }
  }

  if (reapply_zone) {
    std::lock_guard<std::mutex> guard(geofence_mutex_);
    if (!geofence_.empty()) {
      geofence_pending_ = true;
    }
  }
}

bool
EnclosureLayer::makeGeofenceFromString(
  const std::string & geofence_string,
  std::vector<geometry_msgs::msg::Point> & geofence)
{
  std::string error;
  std::vector<std::vector<float>> vvf = nav2_util::parseVVF(geofence_string, error);

  if (error != "") {
    RCLCPP_ERROR(
      logger_, "EnclosureLayer: Error parsing geofence parameter: '%s'", error.c_str());
    RCLCPP_ERROR(
      logger_, "EnclosureLayer: geofence string was '%s'.", geofence_string.c_str());
    return false;
  }

  // convert vvf into points.
  if (vvf.size() < 3) {
    RCLCPP_ERROR(
      logger_,
      "EnclosureLayer: You must specify at least three points for the map geofence,"
      " reverting to previous geofence.");
    return false;
  }
  geofence.reserve(vvf.size());
  for (unsigned int i = 0; i < vvf.size(); i++) {
    if (vvf[i].size() == 2) {
      geometry_msgs::msg::Point point;
      point.x = vvf[i][0];
      point.y = vvf[i][1];
      point.z = 0;
      geofence.push_back(point);
    } else {
      RCLCPP_ERROR(
        logger_,
        "EnclosureLayer: Points in the geofence specification must be pairs of numbers."
        " Found a point with %d numbers.",
        static_cast<int>(vvf[i].size()));
      return false;
    }
  }

  return true;
}

}  // namespace nav2_costmap_2d

// This is the macro allowing a EnclosureLayer class
// to be registered in order to be dynamically loadable of base type nav2_costmap_2d::Layer.
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nav2_costmap_2d::EnclosureLayer, nav2_costmap_2d::Layer)
