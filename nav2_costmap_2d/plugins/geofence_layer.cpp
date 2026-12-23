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

#include "nav2_costmap_2d/geofence_layer.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

PLUGINLIB_EXPORT_CLASS(nav2_costmap_2d::GeofenceLayer, nav2_costmap_2d::Layer)

namespace nav2_costmap_2d
{

namespace
{
/// Return the last assignment to this parameter in an atomic update.
const rclcpp::Parameter * findParameter(
  const std::vector<rclcpp::Parameter> & parameters, const std::string & name)
{
  for (auto it = parameters.rbegin(); it != parameters.rend(); ++it) {
    if (it->get_name() == name) {
      return &*it;
    }
  }
  return nullptr;
}
}  // namespace

bool
GeofenceLayer::computeMapGeometry(
  const WorldBounds & bounds, MapGeometry & geometry, std::string & reason) const
{
  if (layered_costmap_->isSizeLocked()) {
    reason = "Costmap size is locked";
    return false;
  }
  const double resolution = layered_costmap_->getCostmap()->getResolution();
  if (!std::isfinite(resolution) || resolution <= 0.0) {
    reason = "Invalid costmap resolution";
    return false;
  }
  const double first_x = std::floor(bounds.min_x / resolution);
  const double first_y = std::floor(bounds.min_y / resolution);
  geometry.origin_x = first_x * resolution;
  geometry.origin_y = first_y * resolution;
  const double cells_x = std::ceil(bounds.max_x / resolution) - first_x;
  const double cells_y = std::ceil(bounds.max_y / resolution) - first_y;
  if (!std::isfinite(geometry.origin_x) || !std::isfinite(geometry.origin_y) ||
    !std::isfinite(cells_x) || !std::isfinite(cells_y) ||
    cells_x < 1 || cells_y < 1 || cells_x * cells_y > max_cells_)
  {
    reason = "Invalid grid dimensions or max_cells exceeded";
    return false;
  }
  geometry.size_x = static_cast<unsigned int>(cells_x);
  geometry.size_y = static_cast<unsigned int>(cells_y);
  return true;
}

void
GeofenceLayer::onInitialize()
{
  global_frame_ = layered_costmap_->getGlobalFrameID();
  const auto & plugins = *layered_costmap_->getPlugins();
  if (!plugins.empty() && plugins.front().get() != this) {
    throw std::runtime_error{"GeofenceLayer must be the first costmap plugin"};
  }
  if (layered_costmap_->isRolling()) {
    throw std::runtime_error{"GeofenceLayer only supports non-rolling global costmaps"};
  }

  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"GeofenceLayer: Failed to lock node"};
  }
  enabled_ = node->declare_or_get_parameter(name_ + ".enabled", true);
  double transform_tolerance = 0.0;
  node->get_parameter("transform_tolerance", transform_tolerance);
  transform_tolerance_ = tf2::durationFromSec(transform_tolerance);

  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  descriptor.description = "Maximum cells per grid. Each master grid uses one byte per cell.";
  max_cells_ = node->declare_or_get_parameter<int64_t>(
    name_ + ".max_cells", 4096 * 4096, descriptor);
  if (max_cells_ <= 0 || max_cells_ > std::numeric_limits<int>::max()) {
    throw std::runtime_error{"GeofenceLayer: max_cells must fit a positive signed grid index"};
  }

  const auto polygon = node->declare_or_get_parameter(name_ + ".fence_polygon", std::string(""));
  if (polygon.empty() || polygon == "[]") {
    configured_polygon_ = polygon;
  } else {
    loadPolygon(polygon, enabled_);
  }
  setCurrent(!pending_bounds_);

  // The costmap executor can dispatch requests until cleanup, even while inactive.
  set_fence_service_ = node->create_service<nav2_msgs::srv::SetFence>(
    name_ + "/set_fence",
    std::bind(&GeofenceLayer::setFenceCallback, this, std::placeholders::_2, std::placeholders::_3),
    callback_group_);
}

void
GeofenceLayer::loadPolygon(const std::string & polygon, bool enabled)
{
  WorldBounds bounds;
  std::string reason;
  if (!parsePolygon(polygon, bounds, reason)) {
    throw std::runtime_error{"Invalid fence_polygon: " + reason};
  }
  std::lock_guard<Costmap2D::mutex_t> lock(*layered_costmap_->getCostmap()->getMutex());
  MapGeometry geometry;
  if (!computeMapGeometry(bounds, geometry, reason)) {
    throw std::runtime_error{"Invalid fence_polygon: " + reason};
  }
  if (enabled) {
    pending_bounds_ = bounds;
  }
  configured_polygon_ = polygon;
}

void
GeofenceLayer::activate()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"GeofenceLayer: Failed to lock node"};
  }
  if (node->get_parameter(name_ + ".max_cells").as_int() != max_cells_) {
    throw std::runtime_error{"GeofenceLayer: max_cells cannot change after configuration"};
  }
  const bool enabled = node->get_parameter(name_ + ".enabled").as_bool();
  const auto polygon = node->get_parameter(name_ + ".fence_polygon").as_string();
  // Replaying an unchanged parameter would undo a later service request.
  if (polygon != configured_polygon_) {
    if (!enabled) {
      throw std::runtime_error{"Cannot update fence_polygon while GeofenceLayer is disabled"};
    }
    loadPolygon(polygon, enabled);
  }

  on_set_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(&GeofenceLayer::validateParameterUpdatesCallback, this, std::placeholders::_1));
  post_set_params_handler_ = node->add_post_set_parameters_callback(
    std::bind(&GeofenceLayer::updateParametersCallback, this, std::placeholders::_1));
  std::lock_guard<Costmap2D::mutex_t> lock(*layered_costmap_->getCostmap()->getMutex());
  enabled_ = enabled;
  if (!enabled_) {
    pending_bounds_.reset();
  }
  active_ = true;
  setCurrent(!pending_bounds_);
}

void
GeofenceLayer::deactivate()
{
  {
    std::lock_guard<Costmap2D::mutex_t> lock(*layered_costmap_->getCostmap()->getMutex());
    ++activation_;
    active_ = false;
    pending_bounds_.reset();
    setCurrent(true);
  }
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
GeofenceLayer::setFenceCallback(
  const std::shared_ptr<nav2_msgs::srv::SetFence::Request> request,
  std::shared_ptr<nav2_msgs::srv::SetFence::Response> response)
{
  response->success = false;
  std::unique_lock<Costmap2D::mutex_t> lock(*layered_costmap_->getCostmap()->getMutex());
  if (!active_ || !enabled_) {
    response->message = "GeofenceLayer is inactive or disabled";
    return;
  }
  const auto activation = activation_;
  lock.unlock();

  const auto & fence = request->fence;
  const auto & frame = fence.header.frame_id;
  geometry_msgs::msg::PolygonStamped transformed;
  const auto * polygon = &fence.polygon;
  if (!frame.empty() && frame != global_frame_) {
    try {
      const auto transform = tf_->lookupTransform(
        global_frame_, frame, tf2_ros::fromMsg(fence.header.stamp), transform_tolerance_);
      tf2::doTransform(fence, transformed, transform);
      polygon = &transformed.polygon;
    } catch (const tf2::TransformException & ex) {
      response->message = std::string("Unable to transform geofence: ") + ex.what();
      return;
    }
  }

  WorldBounds bounds;
  if (!computeBounds(toPointVector(*polygon), bounds, response->message)) {
    return;
  }
  // A TF lookup can span a stop and restart.
  lock.lock();
  if (activation != activation_ || !enabled_) {
    response->message = "GeofenceLayer was stopped or disabled during the request";
    return;
  }
  MapGeometry geometry;
  if (computeMapGeometry(bounds, geometry, response->message)) {
    pending_bounds_ = bounds;
    setCurrent(false);
    response->success = true;
    response->message = "Costmap bounds accepted";
  }
}

bool
GeofenceLayer::parsePolygon(
  const std::string & polygon, WorldBounds & bounds, std::string & reason)
{
  std::vector<geometry_msgs::msg::Point> points;
  if (!makeFootprintFromString(polygon, points)) {
    reason = "Invalid fence_polygon format";
    return false;
  }
  return computeBounds(points, bounds, reason);
}

bool
GeofenceLayer::computeBounds(
  const std::vector<geometry_msgs::msg::Point> & points, WorldBounds & bounds,
  std::string & reason)
{
  if (points.size() < 3) {
    reason = "A polygon requires at least three points";
    return false;
  }
  const auto & first = points.front();
  bounds = {first.x, first.y, first.x, first.y};
  for (const auto & point : points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      reason = "Polygon coordinates must be finite";
      return false;
    }
    bounds.min_x = std::min(bounds.min_x, point.x);
    bounds.min_y = std::min(bounds.min_y, point.y);
    bounds.max_x = std::max(bounds.max_x, point.x);
    bounds.max_y = std::max(bounds.max_y, point.y);
  }
  if (bounds.min_x == bounds.max_x || bounds.min_y == bounds.max_y) {
    reason = "Polygon bounds must have positive width and height";
    return false;
  }
  return true;
}

void
GeofenceLayer::updateBounds(
  double, double, double,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!active_ || !enabled_ || !pending_bounds_) {
    return;
  }
  // Resolution and size ownership can change while a request is pending.
  const auto bounds = *pending_bounds_;
  pending_bounds_.reset();
  MapGeometry geometry;
  std::string reason;
  if (!computeMapGeometry(bounds, geometry, reason)) {
    RCLCPP_WARN(logger_, "%s", reason.c_str());
    setCurrent(true);
    return;
  }

  auto * master = layered_costmap_->getCostmap();
  // Grid alignment can introduce a one-ULP rounding difference.
  const auto same_origin = [resolution = master->getResolution()](double a, double b) {
      return a == b || (std::nextafter(a, b) == b && std::abs(a - b) < resolution / 2);
    };
  if (master->getSizeInCellsX() != geometry.size_x ||
    master->getSizeInCellsY() != geometry.size_y ||
    !same_origin(master->getOriginX(), geometry.origin_x) ||
    !same_origin(master->getOriginY(), geometry.origin_y))
  {
    layered_costmap_->resizeMap(
      geometry.size_x, geometry.size_y, master->getResolution(),
      geometry.origin_x, geometry.origin_y, false);
    *min_x = std::min(*min_x, geometry.origin_x);
    *min_y = std::min(*min_y, geometry.origin_y);
    *max_x = std::max(*max_x, geometry.origin_x + master->getSizeInMetersX());
    *max_y = std::max(*max_y, geometry.origin_y + master->getSizeInMetersY());
  }
  setCurrent(true);
}

rcl_interfaces::msg::SetParametersResult
GeofenceLayer::validateParameterUpdatesCallback(const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  if (findParameter(parameters, name_ + ".max_cells")) {
    result.successful = false;
    result.reason = name_ + ".max_cells is read-only";
    return result;
  }
  const auto * enabled = findParameter(parameters, name_ + ".enabled");
  const auto * polygon = findParameter(parameters, name_ + ".fence_polygon");
  if (enabled && enabled->get_type() != rcl_interfaces::msg::ParameterType::PARAMETER_BOOL) {
    result.successful = false;
    result.reason = enabled->get_name() + " must be a boolean";
    return result;
  }
  if (!polygon) {
    return result;
  }
  if (polygon->get_type() != rcl_interfaces::msg::ParameterType::PARAMETER_STRING) {
    result.successful = false;
    result.reason = polygon->get_name() + " must be a string";
    return result;
  }
  WorldBounds bounds;
  if (!parsePolygon(polygon->as_string(), bounds, result.reason)) {
    result.successful = false;
    return result;
  }
  std::lock_guard<Costmap2D::mutex_t> lock(*layered_costmap_->getCostmap()->getMutex());
  const bool will_be_enabled = enabled ? enabled->as_bool() : enabled_;
  if (!will_be_enabled) {
    result.successful = false;
    result.reason = "GeofenceLayer is disabled";
    return result;
  }
  MapGeometry geometry;
  result.successful = computeMapGeometry(bounds, geometry, result.reason);
  return result;
}

void
GeofenceLayer::updateParametersCallback(const std::vector<rclcpp::Parameter> & parameters)
{
  const auto * enabled = findParameter(parameters, name_ + ".enabled");
  const auto * polygon = findParameter(parameters, name_ + ".fence_polygon");
  if (!enabled && !polygon) {
    return;
  }
  WorldBounds bounds;
  std::string reason;
  if (polygon && !parsePolygon(polygon->as_string(), bounds, reason)) {
    RCLCPP_ERROR(logger_, "%s", reason.c_str());
    return;
  }
  std::lock_guard<Costmap2D::mutex_t> lock(*layered_costmap_->getCostmap()->getMutex());
  if (!active_) {
    return;
  }
  if (enabled) {
    enabled_ = enabled->as_bool();
  }
  if (!enabled_) {
    pending_bounds_.reset();
  } else if (polygon) {
    configured_polygon_ = polygon->as_string();
    pending_bounds_ = bounds;
  }
  setCurrent(!pending_bounds_);
}

}  // namespace nav2_costmap_2d
