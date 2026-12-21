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

#include "nav2_collision_monitor/scan.hpp"

#include <cmath>
#include <exception>
#include <functional>
#include <utility>

#include "nav2_collision_monitor/static_feature_map.hpp"
#include "tf2/transform_datatypes.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "nav2_ros_common/validate_messages.hpp"
#include "nav2_ros_common/transform_manager.hpp"


namespace nav2_collision_monitor
{

Scan::Scan(
  const nav2::LifecycleNode::WeakPtr & node,
  const std::string & source_name,
  const nav2::TransformManager::SharedPtr transform_manager,
  const std::string & base_frame_id,
  const std::string & global_frame_id,
  double transform_tolerance,
  const rclcpp::Duration & source_timeout,
  const bool base_shift_correction)
: Source(
    node, source_name, transform_manager, base_frame_id, global_frame_id,
    transform_tolerance, source_timeout, base_shift_correction),
  data_(nullptr)
{
  RCLCPP_INFO(logger_, "[%s]: Creating Scan", source_name_.c_str());
}

Scan::~Scan()
{
  RCLCPP_INFO(logger_, "[%s]: Destroying Scan", source_name_.c_str());
  data_sub_.reset();
}

bool Scan::configure()
{
  if (!Source::configure()) {
    return false;
  }
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }

  std::string source_topic;

  getCommonParameters(source_topic);

  const auto prefix = source_name_ + ".static_features.";
  nav2::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  feature_frame_.clear();
  auto segments = node->declare_or_get_parameter(
    prefix + "segments", std::vector<double>{}, descriptor);
  auto poles = node->declare_or_get_parameter(
    prefix + "poles", std::vector<double>{}, descriptor);
  const auto file = node->declare_or_get_parameter(prefix + "file", std::string{}, descriptor);
  track_poles_ = false;
  static_features_ = StaticFeatures{};
  if (!file.empty() || !segments.empty() || !poles.empty()) {
    feature_frame_ = node->declare_or_get_parameter(
      prefix + "frame_id", std::string("map"), descriptor);
    if (!file.empty()) {
      if (!poles.empty() || !segments.empty()) {
        RCLCPP_ERROR(
          logger_, "[%s]: Choose either a static feature file or inline geometry",
          source_name_.c_str());
        return false;
      }
      try {
        auto map = StaticFeatureMap::load(file);
        if (map.frame_id != feature_frame_) {
          RCLCPP_ERROR(
            logger_, "[%s]: Feature file frame '%s' differs from configured frame '%s'",
            source_name_.c_str(), map.frame_id.c_str(), feature_frame_.c_str());
          return false;
        }
        poles = std::move(map.poles);
        segments = std::move(map.segments);
      } catch (const std::exception & error) {
        RCLCPP_ERROR(
          logger_, "[%s]: Failed to read %s: %s", source_name_.c_str(), file.c_str(),
          error.what());
        return false;
      }
    }
    track_poles_ = !poles.empty();
    const double tolerance = node->declare_or_get_parameter(
      prefix + "tolerance", 0.02, descriptor);
    const double duration = node->declare_or_get_parameter(
      prefix + "confirmation_time", 2.0, descriptor);
    const double gap = node->declare_or_get_parameter(
      prefix + "max_gap", 0.25, descriptor);
    const double acquire = node->declare_or_get_parameter(
      prefix + "pole_acquire_distance", 3.0, descriptor);
    const int min_scans = node->declare_or_get_parameter(
      prefix + "pole_min_scans", 10, descriptor);
    if (feature_frame_.empty() || feature_frame_ == base_frame_id_ ||
      !static_features_.configure(segments, tolerance, duration, gap) ||
      (track_poles_ && !poles_.configure(poles, tolerance, duration, gap, acquire, min_scans)))
    {
      RCLCPP_ERROR(logger_, "[%s]: Invalid static feature configuration", source_name_.c_str());
      return false;
    }
  }

  data_sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
    source_topic,
    std::bind(&Scan::dataCallback, this, std::placeholders::_1),
    nav2::qos::SensorDataQoS());

  return true;
}

void Scan::resetTracking()
{
  // Keep cached returns for collision checks, but do not reuse them as new evidence.
  track_current_scan_ = false;
  static_features_.reset();
  poles_.reset();
}

bool Scan::getSourceData(
  const rclcpp::Time & curr_time,
  std::vector<Point> & data)
{
  // Ignore data from the source if it is not being published yet or
  // not being published for a long time
  if (data_ == nullptr) {
    return false;
  }
  if (!sourceValid(data_->header.stamp, curr_time)) {
    resetTracking();
    return false;
  }

  tf2::Transform tf_transform;
  if (!getTransform(curr_time, data_->header, tf_transform)) {
    resetTracking();
    return false;
  }

  // Use the original beam in the fixed frame at acquisition time. The base
  // transform above may already compensate for motion since acquisition.
  tf2::Transform to_feature;
  bool track = false;
  if (track_current_scan_) {
    const rclcpp::Time stamp(data_->header.stamp);
    if (static_features_.beginScan(stamp.nanoseconds(), curr_time.nanoseconds())) {
      const auto transform = transform_manager_->getStampedTransform(
        feature_frame_, data_->header.frame_id, stamp, 0.0);
      if (transform && feature_frame_ != data_->header.frame_id) {
        tf2::fromMsg(transform->transform, to_feature);
        track = true;
        if (track_poles_) {
          const auto & origin = to_feature.getOrigin();
          poles_.beginScan(stamp.nanoseconds(), origin.x(), origin.y());
        }
      }
    }
    if (!track) {
      resetTracking();
    }
  }

  // Calculate poses and refill data array
  float angle = data_->angle_min;
  for (size_t i = 0; i < data_->ranges.size(); i++) {
    if (data_->ranges[i] >= data_->range_min && data_->ranges[i] <= data_->range_max) {
      // Transform point coordinates from source frame -> to base frame
      tf2::Vector3 p_v3_s(
        data_->ranges[i] * std::cos(angle),
        data_->ranges[i] * std::sin(angle),
        0.0);
      tf2::Vector3 p_v3_b = tf_transform * p_v3_s;

      data.push_back({p_v3_b.x(), p_v3_b.y(), p_v3_b.z(), source_name_});
      if (track) {
        const auto fixed = to_feature * p_v3_s;
        const bool pole = track_poles_ && poles_.observe(fixed.x(), fixed.y()) >= 1.0;
        data.back().confirmed_static = static_features_.observe(fixed.x(), fixed.y()) || pole;
      }
    }
    angle += data_->angle_increment;
  }
  return true;
}

void Scan::dataCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  if (!nav2::validateMsg(*msg)) {
    resetTracking();
    RCLCPP_ERROR(
      logger_,
      "[%s]: Malformed laser scan message. Rejecting...",
      source_name_.c_str());
    return;
  }

  if (!data_ || data_->header.stamp != msg->header.stamp) {
    track_current_scan_ = !feature_frame_.empty();
  }
  data_ = msg;
}

}  // namespace nav2_collision_monitor
