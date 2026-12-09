// Copyright (c) 2018 Intel Corporation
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

#include <vector>
#include <string>
#include <algorithm>
#include <memory>

#include "nav2_ros_common/tf_manager.hpp"
#include "nav2_ros_common/validate_messages.hpp"
#include "nav2_costmap_2d/clear_costmap_service.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"

namespace nav2_costmap_2d
{

using std::vector;
using std::string;
using std::shared_ptr;
using std::any_of;
using ClearExceptRegion = nav2_msgs::srv::ClearCostmapExceptRegion;
using ClearAroundRobot = nav2_msgs::srv::ClearCostmapAroundRobot;
using ClearAroundPose = nav2_msgs::srv::ClearCostmapAroundPose;
using ClearEntirely = nav2_msgs::srv::ClearEntireCostmap;

ClearCostmapService::ClearCostmapService(
  const nav2::LifecycleNode::WeakPtr & parent,
  Costmap2DROS & costmap)
: costmap_(costmap)
{
  auto node = parent.lock();
  logger_ = node->get_logger();
  reset_value_ = costmap_.getCostmap()->getDefaultValue();

  clear_except_service_ = node->create_service<ClearExceptRegion>(
    std::string("clear_except_") + costmap_.getName(),
    std::bind(
      &ClearCostmapService::clearExceptRegionCallback, this,
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));

  clear_around_service_ = node->create_service<ClearAroundRobot>(
    std::string("clear_around_") + costmap_.getName(),
    std::bind(
      &ClearCostmapService::clearAroundRobotCallback, this,
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));

  clear_around_pose_service_ = node->create_service<ClearAroundPose>(
    std::string("clear_around_pose_") + costmap_.getName(),
    std::bind(
      &ClearCostmapService::clearAroundPoseCallback, this,
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));

  clear_entire_service_ = node->create_service<ClearEntirely>(
    std::string("clear_entirely_") + costmap_.getName(),
    std::bind(
      &ClearCostmapService::clearEntireCallback, this,
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
}

ClearCostmapService::~ClearCostmapService()
{
  // make sure services shutdown.
  clear_except_service_.reset();
  clear_around_service_.reset();
  clear_around_pose_service_.reset();
  clear_entire_service_.reset();
}

void ClearCostmapService::clearExceptRegionCallback(
  const shared_ptr<rmw_request_id_t>/*request_header*/,
  const shared_ptr<ClearExceptRegion::Request> request,
  const shared_ptr<ClearExceptRegion::Response> response)
{
  if (!nav2::validateMsg(*request)) {
    RCLCPP_ERROR(logger_, "Received clear except region request is malformed. Rejecting.");
    response->success = false;
    return;
  }

  RCLCPP_INFO_STREAM(
    logger_,
      "Received request to clear except a region for " <<
      (request->plugins.empty() ? "all layers" : "specific layers") << " in " <<
      costmap_.getName());

  response->success = clearRegion(request->reset_distance, true, request->plugins);
}

void ClearCostmapService::clearAroundRobotCallback(
  const shared_ptr<rmw_request_id_t>/*request_header*/,
  const shared_ptr<ClearAroundRobot::Request> request,
  const shared_ptr<ClearAroundRobot::Response> response)
{
  if (!nav2::validateMsg(*request)) {
    RCLCPP_ERROR(logger_, "Received clear around robot request is malformed. Rejecting.");
    response->success = false;
    return;
  }

  RCLCPP_INFO_STREAM(
    logger_,
      "Received request to clear around robot for " <<
      (request->plugins.empty() ? "all layers" : "specific layers") << " in " <<
      costmap_.getName());

  response->success = clearRegion(request->reset_distance, false, request->plugins);
}

void ClearCostmapService::clearAroundPoseCallback(
  const shared_ptr<rmw_request_id_t>/*request_header*/,
  const shared_ptr<ClearAroundPose::Request> request,
  const shared_ptr<ClearAroundPose::Response> response)
{
  if (!nav2::validateMsg(*request)) {
    RCLCPP_ERROR(logger_, "Received clear around pose request is malformed. Rejecting.");
    response->success = false;
    return;
  }

  RCLCPP_INFO_STREAM(
    logger_,
      "Received request to clear around pose for " <<
      (request->plugins.empty() ? "all layers" : "specific layers") << " in " <<
      costmap_.getName());

  response->success = clearAroundPose(request->pose, request->reset_distance, request->plugins);
}

void ClearCostmapService::clearEntireCallback(
  const std::shared_ptr<rmw_request_id_t>/*request_header*/,
  const std::shared_ptr<ClearEntirely::Request> request,
  const std::shared_ptr<ClearEntirely::Response> response)
{
  RCLCPP_INFO_STREAM(
    logger_,
      "Received request to clear entirely for " <<
      (request->plugins.empty() ? "all layers" : "specific layers") << " in " <<
      costmap_.getName());

  response->success = clearEntirely(request->plugins);
}

bool ClearCostmapService::clearAroundPose(
  const geometry_msgs::msg::PoseStamped & pose,
  const double reset_distance,
  const std::vector<std::string> & plugins)
{
  std::string global_pose_error;
  const auto global_pose = costmap_.getTfManager()->transformStampedPose(
    costmap_.getGlobalFrameID(), pose, 0.0, &global_pose_error);
  if (!global_pose) {
    RCLCPP_ERROR(
      logger_,
        "Cannot clear map around pose because pose cannot be transformed to costmap frame: %s",
        global_pose_error.c_str());
    return false;
  }

  const double x = global_pose->pose.position.x;
  const double y = global_pose->pose.position.y;

  auto layers = costmap_.getLayeredCostmap()->getPlugins();

  if (!plugins.empty()) {
    return validateAndClearPlugins(
      plugins, layers,
      [this, x, y, reset_distance](std::shared_ptr<CostmapLayer> & layer) {
        clearLayerRegion(layer, x, y, reset_distance, false);
      },
      "clear costmap around pose");
  } else {
    // Clear all clearable layers (default behavior)
    for (auto & layer : *layers) {
      if (layer->isClearable()) {
        auto costmap_layer = std::static_pointer_cast<CostmapLayer>(layer);
        clearLayerRegion(costmap_layer, x, y, reset_distance, false);
      }
    }
    return true;
  }
}

bool ClearCostmapService::clearRegion(
  const double reset_distance, bool invert,
  const std::vector<std::string> & plugins)
{
  double x, y;

  if (!getPosition(x, y)) {
    RCLCPP_ERROR(
      logger_, "%s",
      "Cannot clear map because robot pose cannot be retrieved.");
    return false;
  }

  auto layers = costmap_.getLayeredCostmap()->getPlugins();

  if (!plugins.empty()) {
    return validateAndClearPlugins(
      plugins, layers,
      [this, x, y, reset_distance, invert](std::shared_ptr<CostmapLayer> & layer) {
        clearLayerRegion(layer, x, y, reset_distance, invert);
      },
      "clear costmap region");
  } else {
    // Clear all clearable layers (default behavior)
    for (auto & layer : *layers) {
      if (layer->isClearable()) {
        auto costmap_layer = std::static_pointer_cast<CostmapLayer>(layer);
        clearLayerRegion(costmap_layer, x, y, reset_distance, invert);
      }
    }
    return true;
  }
}

void ClearCostmapService::clearLayerRegion(
  shared_ptr<CostmapLayer> & costmap, double pose_x, double pose_y, double reset_distance,
  bool invert)
{
  std::unique_lock<Costmap2D::mutex_t> lock(*(costmap->getMutex()));

  double start_point_x = pose_x - reset_distance / 2;
  double start_point_y = pose_y - reset_distance / 2;
  double end_point_x = start_point_x + reset_distance;
  double end_point_y = start_point_y + reset_distance;

  int start_x, start_y, end_x, end_y;
  costmap->worldToMapNoBounds(start_point_x, start_point_y, start_x, start_y);
  costmap->worldToMapNoBounds(end_point_x, end_point_y, end_x, end_y);

  costmap->clearArea(start_x, start_y, end_x, end_y, invert);

  double ox = costmap->getOriginX(), oy = costmap->getOriginY();
  double width = costmap->getSizeInMetersX(), height = costmap->getSizeInMetersY();
  costmap->addExtraBounds(ox, oy, ox + width, oy + height);
}

bool ClearCostmapService::clearEntirely(const std::vector<std::string> & plugins)
{
  if (plugins.empty()) {
    // Default behavior: clear all layers
    std::unique_lock<Costmap2D::mutex_t> lock(*(costmap_.getCostmap()->getMutex()));
    RCLCPP_INFO(logger_, "Clearing all layers in costmap: %s", costmap_.getName().c_str());
    costmap_.resetLayers();
    return true;
  } else {
    // Clear only specified plugins
    std::unique_lock<Costmap2D::mutex_t> lock(*(costmap_.getCostmap()->getMutex()));
    auto layers = costmap_.getLayeredCostmap()->getPlugins();

    bool result = validateAndClearPlugins(
      plugins, layers,
      [](const std::shared_ptr<CostmapLayer> & layer) {
        layer->resetMap(0, 0, layer->getSizeInCellsX(), layer->getSizeInCellsY());
      },
      "clear costmap entirely");

    if (result) {
      RCLCPP_INFO(logger_, "Resetting master costmap after plugin clearing");
      costmap_.getCostmap()->resetMap(0, 0,
        costmap_.getCostmap()->getSizeInCellsX(),
        costmap_.getCostmap()->getSizeInCellsY());
    }

    return result;
  }
}

void ClearCostmapService::validatePlugins(
  const std::vector<std::string> & requested_plugins,
  const std::vector<std::shared_ptr<Layer>> * layers,
  std::vector<std::string> & invalid_plugins) const
{
  invalid_plugins.clear();

  for (const auto & requested_plugin : requested_plugins) {
    bool found = false;
    bool clearable = false;

    for (auto & layer : *layers) {
      if (layer->getName() == requested_plugin) {
        found = true;
        clearable = layer->isClearable();
        break;
      }
    }

    if (!found) {
      invalid_plugins.push_back(requested_plugin + " (not found)");
    } else if (!clearable) {
      invalid_plugins.push_back(requested_plugin + " (not clearable)");
    }
  }
}

bool ClearCostmapService::validateAndClearPlugins(
  const std::vector<std::string> & plugins,
  const std::vector<std::shared_ptr<Layer>> * layers,
  std::function<void(std::shared_ptr<CostmapLayer> &)> clear_callback,
  const std::string & operation_name) const
{
  std::vector<std::string> invalid_plugins;

  validatePlugins(plugins, layers, invalid_plugins);

  if (!invalid_plugins.empty()) {
    std::string error_msg = "Invalid plugin(s) requested for clearing: ";
    for (size_t i = 0; i < invalid_plugins.size(); ++i) {
      error_msg += invalid_plugins[i];
      if (i < invalid_plugins.size() - 1) {
        error_msg += ", ";
      }
    }
    RCLCPP_ERROR(logger_, "%s", error_msg.c_str());
    RCLCPP_ERROR(
      logger_,
      "Failed to %s: %zu invalid plugin(s) out of %zu requested. No layers were cleared.",
      operation_name.c_str(), invalid_plugins.size(), plugins.size());
    return false;
  }

  for (auto & layer : *layers) {
    if (std::find(plugins.begin(), plugins.end(),
        layer->getName()) != plugins.end())
    {
      auto costmap_layer = std::static_pointer_cast<CostmapLayer>(layer);
      clear_callback(costmap_layer);
      RCLCPP_INFO(logger_, "Performed action '%s' on layer: %s", operation_name.c_str(),
          layer->getName().c_str());
    }
  }

  return true;
}

bool ClearCostmapService::getPosition(double & x, double & y) const
{
  geometry_msgs::msg::PoseStamped pose;
  if (!costmap_.getRobotPose(pose)) {
    return false;
  }

  x = pose.pose.position.x;
  y = pose.pose.position.y;

  return true;
}

}  // namespace nav2_costmap_2d
