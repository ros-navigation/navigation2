// Copyright (c) 2022 Samsung R&D Institute Russia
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

#include "nav2_collision_monitor/source.hpp"

#include <algorithm>
#include <exception>
#include <iterator>
#include <string>

#include "nav2_ros_common/transform_manager.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"

#include "nav2_ros_common/node_utils.hpp"

namespace nav2_collision_monitor
{

Source::Source(
  const nav2::LifecycleNode::WeakPtr & node,
  const std::string & source_name,
  const nav2::TransformManager::SharedPtr transform_manager,
  const std::string & base_frame_id,
  const std::string & global_frame_id,
  double transform_tolerance,
  const rclcpp::Duration & source_timeout,
  const bool base_shift_correction)
: node_(node), source_name_(source_name), transform_manager_(transform_manager),
  base_frame_id_(base_frame_id), global_frame_id_(global_frame_id),
  transform_tolerance_(transform_tolerance), source_timeout_(source_timeout),
  base_shift_correction_(base_shift_correction)
{
}

Source::~Source()
{
  add_ez_service_.reset();
  remove_ez_service_.reset();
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

bool Source::configure()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }

  // Configure the exclusion zones (if any) declared for this source
  const std::vector<std::string> zone_names =
    node->declare_or_get_parameter<std::vector<std::string>>(
    source_name_ + ".exclusion_zones", std::vector<std::string>());

  for (const std::string & zone_name : zone_names) {
    auto zone = std::make_shared<ExclusionZone>(
      node, zone_name, transform_manager_, base_frame_id_, global_frame_id_,
      base_shift_correction_);
    if (!zone->configure()) {
      RCLCPP_ERROR(
        logger_, "[%s]: Failed to configure exclusion zone '%s'",
        source_name_.c_str(), zone_name.c_str());
      return false;
    }
    exclusion_zones_.push_back(zone);
  }

  // Add callback for dynamic parameters
  post_set_params_handler_ = node->add_post_set_parameters_callback(
    std::bind(
      &Source::updateParametersCallback,
      this, std::placeholders::_1));
  on_set_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(
      &Source::validateParameterUpdatesCallback,
      this, std::placeholders::_1));

  // Create services for runtime add/remove of exclusion zones
  add_ez_service_ = node->create_service<nav2_msgs::srv::AddExclusionZone>(
    "~/" + source_name_ + "/add_exclusion_zone",
    std::bind(
      &Source::addExclusionZoneCallback, this,
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
  remove_ez_service_ = node->create_service<nav2_msgs::srv::RemoveExclusionZone>(
    "~/" + source_name_ + "/remove_exclusion_zone",
    std::bind(
      &Source::removeExclusionZoneCallback, this,
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));

  return true;
}

bool Source::getData(
  const rclcpp::Time & curr_time,
  std::vector<Point> & data)
{
  // Collect this source's points into a private buffer so exclusion-zone
  // masking only ever considers data produced by this source.
  std::vector<Point> source_data;
  if (!getSourceData(curr_time, source_data)) {
    return false;
  }

  // Mask out points that fall inside any enabled exclusion zone.
  if (!exclusion_zones_.empty() && !source_data.empty()) {
    for (const auto & zone : exclusion_zones_) {
      zone->apply(curr_time, source_data);
    }
  }

  // Append the surviving points to the caller's array.
  data.insert(
    data.end(),
    std::make_move_iterator(source_data.begin()),
    std::make_move_iterator(source_data.end()));

  return true;
}

void Source::activate()
{
  resetTracking();
  for (const auto & zone : exclusion_zones_) {
    zone->activate();
  }
}

void Source::deactivate()
{
  resetTracking();
  for (const auto & zone : exclusion_zones_) {
    zone->deactivate();
  }
}

void Source::publishExclusionZones() const
{
  for (const auto & zone : exclusion_zones_) {
    zone->publish();
  }
}

void Source::getCommonParameters(std::string & source_topic)
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }

  source_topic = node->declare_or_get_parameter(
    source_name_ + ".topic", std::string("scan"));  // Set default topic for laser scanner

  enabled_ = node->declare_or_get_parameter(
    source_name_ + ".enabled", true);

  transform_staleness_threshold_ = node->declare_or_get_parameter("transform_staleness_threshold",
      1.0);

  source_timeout_ = rclcpp::Duration::from_seconds(
    node->declare_or_get_parameter(
      source_name_ + ".source_timeout",
      source_timeout_.seconds()));  // node source_timeout by default
}

bool Source::sourceValid(
  const rclcpp::Time & source_time,
  const rclcpp::Time & curr_time) const
{
  // Source is considered as not valid, if latest received data timestamp is earlier
  // than current time by source_timeout_ interval
  const rclcpp::Duration dt = curr_time - source_time;
  if (source_timeout_.seconds() != 0.0 && dt > source_timeout_) {
    RCLCPP_WARN(
      logger_,
      "[%s]: Latest source and current collision monitor node timestamps differ on %f seconds. "
      "Ignoring the source.",
      source_name_.c_str(), dt.seconds());
    return false;
  }

  return true;
}

bool Source::getEnabled() const
{
  std::lock_guard<std::mutex> lock_reinit(mutex_);
  return enabled_;
}

std::string Source::getSourceName() const
{
  return source_name_;
}

rclcpp::Duration Source::getSourceTimeout() const
{
  return source_timeout_;
}

rcl_interfaces::msg::SetParametersResult Source::validateParameterUpdatesCallback(
  const std::vector<rclcpp::Parameter> & /*parameters*/)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  return result;
}

void Source::updateParametersCallback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  std::lock_guard<std::mutex> lock_reinit(mutex_);

  for (auto parameter : parameters) {
    const auto & param_type = parameter.get_type();
    const auto & param_name = parameter.get_name();
    if (param_name.find(source_name_ + ".") != 0) {
      continue;
    }
    if (param_type == rcl_interfaces::msg::ParameterType::PARAMETER_BOOL) {
      if (param_name == source_name_ + "." + "enabled") {
        if (enabled_ != parameter.as_bool()) {
          resetTracking();
          enabled_ = parameter.as_bool();
        }
      }
    }
  }
}

void Source::addExclusionZoneCallback(
  const std::shared_ptr<rmw_request_id_t>/*request_header*/,
  const std::shared_ptr<nav2_msgs::srv::AddExclusionZone::Request> request,
  std::shared_ptr<nav2_msgs::srv::AddExclusionZone::Response> response)
{
  const auto & desc = request->zone;

  // Validate the description
  bool duplicate = std::any_of(
    exclusion_zones_.begin(), exclusion_zones_.end(),
    [&](const auto & z) {return z->getName() == desc.zone_name;});
  if (desc.zone_name.empty() || duplicate ||
    (desc.type != "polygon" && desc.type != "circle") ||
    (desc.type == "circle" && desc.radius <= 0.0) ||
    (desc.type == "polygon" && desc.points.size() < 3))
  {
    response->success = false;
    response->message = "Invalid exclusion zone description for '" + desc.zone_name +
      "' on source '" + source_name_ + "'";
    return;
  }

  auto node = node_.lock();
  auto zone = std::make_shared<ExclusionZone>(
    node, desc.zone_name, transform_manager_, base_frame_id_, global_frame_id_,
    base_shift_correction_);
  if (!zone->configure(desc)) {
    response->success = false;
    response->message = "Failed to configure zone '" + desc.zone_name + "'";
    return;
  }
  zone->activate();
  exclusion_zones_.push_back(zone);

  response->success = true;
  response->message = "Added zone '" + desc.zone_name + "' to source '" + source_name_ + "'";
  RCLCPP_INFO(logger_, "%s", response->message.c_str());
}

void Source::removeExclusionZoneCallback(
  const std::shared_ptr<rmw_request_id_t>/*request_header*/,
  const std::shared_ptr<nav2_msgs::srv::RemoveExclusionZone::Request> request,
  std::shared_ptr<nav2_msgs::srv::RemoveExclusionZone::Response> response)
{
  if (request->remove_all) {
    for (auto & zone : exclusion_zones_) {
      zone->deactivate();
    }
    exclusion_zones_.clear();
    response->success = true;
    response->message = std::string("Removed all zone(s) from source '") +
      source_name_ + "'";
    RCLCPP_INFO(logger_, "%s", response->message.c_str());
    return;
  }

  if (request->zone_name.empty()) {
    response->success = false;
    response->message = "Zone name must not be empty";
    return;
  }

  auto it = std::find_if(
    exclusion_zones_.begin(), exclusion_zones_.end(),
    [&](const std::shared_ptr<ExclusionZone> & z) {
      return z->getName() == request->zone_name;
    });

  if (it == exclusion_zones_.end()) {
    response->success = false;
    response->message = "Zone '" + request->zone_name +
      "' not found on source '" + source_name_ + "'";
    return;
  }

  (*it)->deactivate();
  exclusion_zones_.erase(it);

  response->success = true;
  response->message = "Removed zone '" + request->zone_name +
    "' from source '" + source_name_ + "'";
  RCLCPP_INFO(logger_, "%s", response->message.c_str());
}

bool Source::getTransform(
  const rclcpp::Time & curr_time,
  const std_msgs::msg::Header & data_header,
  tf2::Transform & tf_transform) const
{
  if (base_shift_correction_) {
    std::string transform_error;
    const auto transform = transform_manager_->getStampedTransform(
      base_frame_id_, rclcpp::Time(curr_time), data_header.frame_id,
      rclcpp::Time(data_header.stamp), global_frame_id_, transform_tolerance_, &transform_error);
    if (!transform) {
      RCLCPP_ERROR(logger_, "Failed to transform collision monitor source into base frame: %s",
        transform_error.c_str());
      return false;
    }
    tf2::fromMsg(transform->transform, tf_transform);
  } else {
    std::string transform_msg_error;
    const auto transform_msg = transform_manager_->getLatestTransform(
      base_frame_id_, data_header.frame_id, transform_staleness_threshold_, &transform_msg_error);
    if (!transform_msg) {
      RCLCPP_ERROR(logger_, "Failed to transform collision monitor source into base frame: %s",
        transform_msg_error.c_str());
      return false;
    }

    tf2::fromMsg(transform_msg->transform, tf_transform);
  }
  return true;
}

}  // namespace nav2_collision_monitor
