// Copyright (c) 2024 Open Navigation LLC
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

#include <cmath>
#include <chrono>

#include "nav2_ros_common/transform_manager.hpp"
#include "nav2_ros_common/node_utils.hpp"
#include "nav2_ros_common/validate_messages.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "opennav_docking/simple_charging_dock.hpp"
#include "opennav_docking/utils.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using namespace std::chrono_literals;

namespace opennav_docking
{

void SimpleChargingDock::configure(
  const nav2::LifecycleNode::WeakPtr & parent,
  const std::string & name, nav2::TransformManager::SharedPtr transform_manager)
{
  name_ = name;
  transform_manager_ = transform_manager;
  is_charging_ = false;
  node_ = parent.lock();
  if (!node_) {
    throw std::runtime_error{"Failed to lock node"};
  }

  // Optionally use battery info to check when charging, else say charging if docked
  use_battery_status_ = node_->declare_or_get_parameter(
    name + ".use_battery_status", true);

  // Parameters for optional detector control
  detector_service_name_ = node_->declare_or_get_parameter(
    name + ".detector_service_name", std::string(""));
  detector_service_timeout_ = node_->declare_or_get_parameter(
    name + ".detector_service_timeout", 5.0);
  subscribe_toggle_ = node_->declare_or_get_parameter(
    name + ".subscribe_toggle", false);

  // Parameters for optional external detection of dock pose
  use_external_detection_pose_ = node_->declare_or_get_parameter(
    name + ".use_external_detection_pose", false);
  external_detection_timeout_ = node_->declare_or_get_parameter(
    name + ".external_detection_timeout", 1.0);
  external_detection_translation_x_ = node_->declare_or_get_parameter(
    name + ".external_detection_translation_x", -0.20);
  external_detection_translation_y_ = node_->declare_or_get_parameter(
    name + ".external_detection_translation_y", 0.0);
  double yaw = node_->declare_or_get_parameter(
    name + ".external_detection_rotation_yaw", 0.0);
  double pitch = node_->declare_or_get_parameter(
    name + ".external_detection_rotation_pitch", 1.57);
  double roll = node_->declare_or_get_parameter(
    name + ".external_detection_rotation_roll", -1.57);
  double filter_coef = node_->declare_or_get_parameter(
    name + ".filter_coef", 0.1);

  // Charging threshold from BatteryState message
  charging_threshold_ = node_->declare_or_get_parameter(
    name + ".charging_threshold", 0.5);

  // Optionally determine if docked via stall detection using joint_states
  bool use_stall_detection = node_->declare_or_get_parameter(
    name + ".use_stall_detection", false);
  stall_joint_names_ = node_->declare_or_get_parameter(
    name + ".stall_joint_names", std::vector<std::string>());
  stall_velocity_threshold_ = node_->declare_or_get_parameter(
    name + ".stall_velocity_threshold", 1.0);
  stall_effort_threshold_ = node_->declare_or_get_parameter(
    name + ".stall_effort_threshold", 1.0);

  // If not using stall detection, this is how close robot should get to pose
  docking_threshold_ = node_->declare_or_get_parameter(
    name + ".docking_threshold", 0.05);

  // Staging pose configuration
  staging_x_offset_ = node_->declare_or_get_parameter(
    name + ".staging_x_offset", -0.7);
  staging_yaw_offset_ = node_->declare_or_get_parameter(
    name + ".staging_yaw_offset", 0.0);

  // Direction of docking and if we should rotate to dock
  std::string dock_direction = node_->declare_or_get_parameter(
    name + ".dock_direction", std::string("forward"));
  rotate_to_dock_ = node_->declare_or_get_parameter(
    name + ".rotate_to_dock", false);

  transform_staleness_threshold_ = node_->declare_or_get_parameter(
    name + ".transform_staleness_threshold", 0.0);

  node_->get_parameter("base_frame", base_frame_id_);  // Get server base frame ID

  // Initialize detection state
  detection_active_ = false;
  initial_pose_received_ = false;

  // Create persistent subscription if toggling is disabled. When toggling is enabled,
  // create and reset it here so QoS override parameters are declared before docking.
  if (use_external_detection_pose_ || subscribe_toggle_) {
    if (!subscribe_toggle_) {
      dock_pose_.header.stamp = rclcpp::Time(0);
    }
    dock_pose_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      "detected_dock_pose",
      [this](const geometry_msgs::msg::PoseStamped::ConstSharedPtr & pose) {
        if (!nav2::validateMsg(*pose)) {
          RCLCPP_ERROR(
            node_->get_logger(), "Received detected dock pose message is malformed. Rejecting.");
          return;
        }
        detected_dock_pose_ = *pose;
        initial_pose_received_ = true;
      },
      nav2::qos::StandardTopicQoS());
    if (subscribe_toggle_) {
      dock_pose_sub_.reset();
    }
  }

  dock_direction_ = utils::getDockDirectionFromString(dock_direction);
  if (dock_direction_ == opennav_docking_core::DockDirection::UNKNOWN) {
    throw std::runtime_error{"Dock direction is not valid. Valid options are: forward or backward"};
  }

  if (rotate_to_dock_ && dock_direction_ != opennav_docking_core::DockDirection::BACKWARD) {
    throw std::runtime_error{"Parameter rotate_to_dock is enabled but dock direction is not "
            "backward. Please set dock direction to backward."};
  }

  // Setup filter
  external_detection_rotation_ =
    nav2_util::geometry_utils::orientationFromRPY(roll, pitch, yaw);
  filter_ = std::make_unique<nav2_util::PoseFilter>(filter_coef, external_detection_timeout_);

  if (!detector_service_name_.empty()) {
    detector_client_ = node_->create_client<std_srvs::srv::Trigger>(
      detector_service_name_, false);
  }

  if (use_battery_status_) {
    battery_sub_ = node_->create_subscription<sensor_msgs::msg::BatteryState>(
      "battery_state",
      [this](const sensor_msgs::msg::BatteryState::ConstSharedPtr & state) {
        if (!nav2::validateMsg(*state)) {
          RCLCPP_ERROR(
            node_->get_logger(), "Received battery state message is malformed. Rejecting.");
          return;
        }
        is_charging_ = state->current > charging_threshold_;
      });
  }

  if (use_stall_detection) {
    is_stalled_ = false;
    if (stall_joint_names_.size() < 1) {
      RCLCPP_ERROR(node_->get_logger(), "stall_joint_names cannot be empty!");
    }
    joint_state_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      "joint_states",
      std::bind(&SimpleChargingDock::jointStateCallback, this, std::placeholders::_1),
      nav2::qos::StandardTopicQoS());
  }

  dock_pose_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
    "dock_pose", nav2::qos::LatchedPublisherQoS());
  filtered_dock_pose_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
    "filtered_dock_pose", nav2::qos::LatchedPublisherQoS());
  staging_pose_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
    "staging_pose", nav2::qos::LatchedPublisherQoS());
}

geometry_msgs::msg::PoseStamped SimpleChargingDock::getStagingPose(
  const geometry_msgs::msg::Pose & pose, const std::string & frame)
{
  // If not using detection, set the dock pose as the given dock pose estimate
  if (!use_external_detection_pose_) {
    // This gets called at the start of docking
    // Reset our internally tracked dock pose
    dock_pose_.header.frame_id = frame;
    dock_pose_.pose = pose;
  }

  // Compute the staging pose with given offsets
  const double yaw = tf2::getYaw(pose.orientation);
  geometry_msgs::msg::PoseStamped staging_pose;
  staging_pose.header.frame_id = frame;
  staging_pose.header.stamp = node_->now();
  staging_pose.pose = pose;
  staging_pose.pose.position.x += cos(yaw) * staging_x_offset_;
  staging_pose.pose.position.y += sin(yaw) * staging_x_offset_;
  staging_pose.pose.orientation =
    nav2_util::geometry_utils::orientationAroundZAxis(yaw + staging_yaw_offset_);

  // Publish staging pose for debugging purposes
  staging_pose_pub_->publish(std::make_unique<geometry_msgs::msg::PoseStamped>(staging_pose));
  return staging_pose;
}

bool SimpleChargingDock::getRefinedPose(geometry_msgs::msg::PoseStamped & pose, std::string /*id*/)
{
  // If using not detection, set the dock pose to the static fixed-frame version
  if (!use_external_detection_pose_) {
    dock_pose_pub_->publish(std::make_unique<geometry_msgs::msg::PoseStamped>(pose));
    dock_pose_ = pose;
    return true;
  }

  // Guard against using pose data before the first detection has arrived.
  if (!initial_pose_received_) {
    RCLCPP_WARN(node_->get_logger(), "Waiting for first detected_dock_pose; none received yet");
    return false;
  }

  // If using detections, get current detections, transform to frame, and apply offsets
  geometry_msgs::msg::PoseStamped detected = detected_dock_pose_;

  // Validate that external pose is new enough
  auto timeout = rclcpp::Duration::from_seconds(external_detection_timeout_);
  if (node_->now() - detected.header.stamp > timeout) {
    RCLCPP_WARN(
      node_->get_logger(), "Lost detection or did not detect: "
      "timeout exceeded (is %2.2f seconds old)",
      static_cast<float>((node_->now() - detected.header.stamp).seconds()));
    return false;
  }

  // Transform detected pose into fixed frame. Note that the argument pose
  // is the output of detection, but also acts as the initial estimate
  // and contains the frame_id of docking
  if (detected.header.frame_id != pose.header.frame_id) {
    if (rclcpp::Time(detected.header.stamp).nanoseconds() == 0) {
      RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 3000,
            "Provided a detection pose without a timestamp, unexpected");
    }
    std::string detected_pose_error;
    const auto detected_pose = transform_manager_->transformStampedPose(
      pose.header.frame_id, detected, 0.2, &detected_pose_error);
    if (!detected_pose) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
        "Failed to transform detected dock pose: %s", detected_pose_error.c_str());
      return false;
    }
    detected = *detected_pose;
  }

  // Filter the detected pose
  detected = filter_->update(detected);
  filtered_dock_pose_pub_->publish(std::make_unique<geometry_msgs::msg::PoseStamped>(detected));

  // Rotate the just the orientation, then remove roll/pitch
  geometry_msgs::msg::PoseStamped just_orientation;
  just_orientation.pose.orientation = external_detection_rotation_;
  geometry_msgs::msg::TransformStamped transform;
  transform.transform.rotation = detected.pose.orientation;
  tf2::doTransform(just_orientation, just_orientation, transform);

  dock_pose_.pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(
    tf2::getYaw(just_orientation.pose.orientation));

  // Construct dock_pose_ by applying translation/rotation
  dock_pose_.header = detected.header;
  dock_pose_.pose.position = detected.pose.position;
  const double yaw = tf2::getYaw(dock_pose_.pose.orientation);
  dock_pose_.pose.position.x += cos(yaw) * external_detection_translation_x_ -
    sin(yaw) * external_detection_translation_y_;
  dock_pose_.pose.position.y += sin(yaw) * external_detection_translation_x_ +
    cos(yaw) * external_detection_translation_y_;
  dock_pose_.pose.position.z = 0.0;

  // Publish & return dock pose for debugging purposes
  dock_pose_pub_->publish(std::make_unique<geometry_msgs::msg::PoseStamped>(dock_pose_));
  pose = dock_pose_;
  return true;
}

bool SimpleChargingDock::isDocked()
{
  if (joint_state_sub_) {
    // Using stall detection
    return is_stalled_;
  }

  if (dock_pose_.header.frame_id.empty()) {
    // Dock pose is not yet valid
    return false;
  }

  std::string base_pose_error;
  const auto base_pose = transform_manager_->getLatestPose(
    dock_pose_.header.frame_id, base_frame_id_, transform_staleness_threshold_, &base_pose_error);
  if (!base_pose) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to get robot pose while checking docking state: %s",
      base_pose_error.c_str());
    return false;
  }

  // If we are close enough, pretend we are charging
  double d = std::hypot(
    base_pose->pose.position.x - dock_pose_.pose.position.x,
    base_pose->pose.position.y - dock_pose_.pose.position.y);
  return d < docking_threshold_;
}

bool SimpleChargingDock::isCharging()
{
  return use_battery_status_ ? is_charging_ : isDocked();
}

bool SimpleChargingDock::disableCharging()
{
  return true;
}

bool SimpleChargingDock::hasStoppedCharging()
{
  return !isCharging();
}

void SimpleChargingDock::jointStateCallback(
  const sensor_msgs::msg::JointState::ConstSharedPtr & state)
{
  if (!nav2::validateMsg(*state)) {
    RCLCPP_ERROR(node_->get_logger(), "Received joint state message is malformed. Rejecting.");
    return;
  }

  double velocity = 0.0;
  double effort = 0.0;
  for (size_t i = 0; i < state->name.size(); ++i) {
    for (auto & name : stall_joint_names_) {
      if (state->name[i] == name) {
        // Tracking this joint
        velocity += abs(state->velocity[i]);
        effort += abs(state->effort[i]);
      }
    }
  }

  // Take average
  effort /= stall_joint_names_.size();
  velocity /= stall_joint_names_.size();

  is_stalled_ = (velocity < stall_velocity_threshold_) && (effort > stall_effort_threshold_);
}

bool SimpleChargingDock::startDetectionProcess()
{
  // Skip if already active
  if (detection_active_) {
    return true;
  }

  // 1. Service START request
  if (detector_client_) {
    auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
    try {
      auto future = detector_client_->invoke(
        req,
        std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::duration<double>(detector_service_timeout_)));

      if (!future || !future->success) {
        RCLCPP_ERROR(
          node_->get_logger(), "Detector service '%s' failed to start.",
          detector_service_name_.c_str());
        return false;
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        node_->get_logger(), "Calling detector service '%s' failed: %s",
        detector_service_name_.c_str(), e.what());
      return false;
    }
  }

  // 2. Subscription toggle
  //    Only subscribe once; will set state to ON on first message
  if (subscribe_toggle_ && !dock_pose_sub_) {
    dock_pose_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      "detected_dock_pose",
      [this](const geometry_msgs::msg::PoseStamped::ConstSharedPtr & pose) {
        if (!nav2::validateMsg(*pose)) {
          RCLCPP_ERROR(
            node_->get_logger(), "Received detected dock pose message is malformed. Rejecting.");
          return;
        }
        detected_dock_pose_ = *pose;
        initial_pose_received_ = true;
      },
      nav2::qos::StandardTopicQoS());
  }

  detection_active_ = true;
  RCLCPP_INFO(node_->get_logger(), "External detector activation requested.");
  return true;
}

bool SimpleChargingDock::stopDetectionProcess()
{
  // Skip if already OFF
  if (!detection_active_) {
    return true;
  }

  // 1. Service STOP request
  if (detector_client_) {
    auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
    try {
      auto future = detector_client_->invoke(
        req,
        std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::duration<double>(detector_service_timeout_)));

      if (!future || !future->success) {
        RCLCPP_ERROR(
          node_->get_logger(), "Detector service '%s' failed to stop.",
          detector_service_name_.c_str());
        return false;
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        node_->get_logger(), "Calling detector service '%s' failed: %s",
        detector_service_name_.c_str(), e.what());
      return false;
    }
  }

  // 2. Unsubscribe to release resources
  //    reset() will tear down the topic subscription immediately
  if (subscribe_toggle_ && dock_pose_sub_) {
    dock_pose_sub_.reset();
  }

  detection_active_ = false;
  initial_pose_received_ = false;
  RCLCPP_INFO(node_->get_logger(), "External detector deactivation requested.");
  return true;
}

void SimpleChargingDock::activate()
{
  dock_pose_pub_->on_activate();
  filtered_dock_pose_pub_->on_activate();
  staging_pose_pub_->on_activate();
}

void SimpleChargingDock::deactivate()
{
  stopDetectionProcess();
  dock_pose_pub_->on_deactivate();
  filtered_dock_pose_pub_->on_deactivate();
  staging_pose_pub_->on_deactivate();
  RCLCPP_DEBUG(node_->get_logger(), "SimpleChargingDock deactivated");
}

void SimpleChargingDock::cleanup()
{
  detector_client_.reset();
  dock_pose_sub_.reset();
  detection_active_ = false;
  initial_pose_received_ = false;
  RCLCPP_DEBUG(node_->get_logger(), "SimpleChargingDock cleaned up");
}

}  // namespace opennav_docking

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(opennav_docking::SimpleChargingDock, opennav_docking_core::ChargingDock)
