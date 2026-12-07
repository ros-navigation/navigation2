// Copyright (c) 2024 Open Navigation LLC
// Copyright (c) 2024 Alberto J. Tudela Roldán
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

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/logging.hpp"
#include "rclcpp/parameter.hpp"
#include "opennav_docking/plugins/graceful_controller.hpp"

using rcl_interfaces::msg::ParameterType;

namespace opennav_docking
{

void GracefulController::configure(
  const nav2::LifecycleNode::WeakPtr & parent, const std::string & name)
{
  node_ = parent;
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }
  name_ = name;
  logger_ = node->get_logger();

  k_phi_ = node->declare_or_get_parameter(name_ + ".k_phi", 3.0);
  k_delta_ = node->declare_or_get_parameter(name_ + ".k_delta", 2.0);
  beta_ = node->declare_or_get_parameter(name_ + ".beta", 0.4);
  lambda_ = node->declare_or_get_parameter(name_ + ".lambda", 2.0);
  v_linear_min_ = node->declare_or_get_parameter(name_ + ".v_linear_min", 0.1);
  v_linear_max_ = node->declare_or_get_parameter(name_ + ".v_linear_max", 0.25);
  v_angular_max_ = node->declare_or_get_parameter(name_ + ".v_angular_max", 0.75);
  slowdown_radius_ = node->declare_or_get_parameter(name_ + ".slowdown_radius", 0.25);
  deceleration_max_ = node->declare_or_get_parameter(name_ + ".deceleration_max", 2.5);
  rotate_to_heading_angular_vel_ = node->declare_or_get_parameter(
    name_ + ".rotate_to_heading_angular_vel", 1.0);
  rotate_to_heading_max_angular_accel_ = node->declare_or_get_parameter(
    name_ + ".rotate_to_heading_max_angular_accel", 3.2);

  control_law_ = std::make_unique<nav2_graceful_controller::SmoothControlLaw>(
    k_phi_, k_delta_, beta_, lambda_, slowdown_radius_, deceleration_max_,
    v_linear_min_, v_linear_max_, v_angular_max_);

  // Add callback for dynamic parameters
  post_set_params_handler_ = node->add_post_set_parameters_callback(
    std::bind(
      &GracefulController::updateParametersCallback,
      this, std::placeholders::_1));
  on_set_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(
      &GracefulController::validateParameterUpdatesCallback,
      this, std::placeholders::_1));
}

GracefulController::~GracefulController()
{
  cleanup();
}

void GracefulController::cleanup()
{
  post_set_params_handler_.reset();
  on_set_params_handler_.reset();
  control_law_.reset();
}

geometry_msgs::msg::Twist GracefulController::computeVelocityCommand(
  const geometry_msgs::msg::Pose & pose, bool backward)
{
  std::lock_guard<std::mutex> lock(dynamic_params_lock_);
  return control_law_->calculateRegularVelocity(pose, backward);
}

geometry_msgs::msg::Pose GracefulController::predictNextPose(
  const double dt, const geometry_msgs::msg::Pose & target,
  const geometry_msgs::msg::Pose & current, bool backward)
{
  std::lock_guard<std::mutex> lock(dynamic_params_lock_);
  return control_law_->calculateNextPose(dt, target, current, backward);
}

geometry_msgs::msg::Twist GracefulController::computeRotateToHeadingCommand(
  const double & angular_distance_to_heading,
  const geometry_msgs::msg::Twist & current_velocity,
  const double & dt)
{
  geometry_msgs::msg::Twist cmd_vel;
  const double sign = angular_distance_to_heading > 0.0 ? 1.0 : -1.0;
  const double angular_vel = sign * rotate_to_heading_angular_vel_;
  const double min_feasible_angular_speed =
    current_velocity.angular.z - rotate_to_heading_max_angular_accel_ * dt;
  const double max_feasible_angular_speed =
    current_velocity.angular.z + rotate_to_heading_max_angular_accel_ * dt;
  cmd_vel.angular.z =
    std::clamp(angular_vel, min_feasible_angular_speed, max_feasible_angular_speed);

  // Check if we need to slow down to avoid overshooting
  double max_vel_to_stop =
    std::sqrt(2 * rotate_to_heading_max_angular_accel_ * fabs(angular_distance_to_heading));
  if (fabs(cmd_vel.angular.z) > max_vel_to_stop) {
    cmd_vel.angular.z = sign * max_vel_to_stop;
  }

  return cmd_vel;
}

rcl_interfaces::msg::SetParametersResult GracefulController::validateParameterUpdatesCallback(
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
    if (param_type == ParameterType::PARAMETER_DOUBLE) {
      if (parameter.as_double() < 0.0) {
        RCLCPP_WARN(
        logger_, "The value of parameter '%s' is incorrectly set to %f, "
        "it should be >=0. Ignoring parameter update.",
        param_name.c_str(), parameter.as_double());
        result.successful = false;
      }
    }
  }
  return result;
}

void
GracefulController::updateParametersCallback(const std::vector<rclcpp::Parameter> & parameters)
{
  std::lock_guard<std::mutex> lock(dynamic_params_lock_);

  for (auto parameter : parameters) {
    const auto & param_type = parameter.get_type();
    const auto & param_name = parameter.get_name();
    if (param_name.find(name_ + ".") != 0) {
      continue;
    }
    if (param_type == rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE) {
      if (param_name == name_ + ".k_phi") {
        k_phi_ = parameter.as_double();
      } else if (param_name == name_ + ".k_delta") {
        k_delta_ = parameter.as_double();
      } else if (param_name == name_ + ".beta") {
        beta_ = parameter.as_double();
      } else if (param_name == name_ + ".lambda") {
        lambda_ = parameter.as_double();
      } else if (param_name == name_ + ".v_linear_min") {
        v_linear_min_ = parameter.as_double();
      } else if (param_name == name_ + ".v_linear_max") {
        v_linear_max_ = parameter.as_double();
      } else if (param_name == name_ + ".v_angular_max") {
        v_angular_max_ = parameter.as_double();
      } else if (param_name == name_ + ".slowdown_radius") {
        slowdown_radius_ = parameter.as_double();
      } else if (param_name == name_ + ".deceleration_max") {
        deceleration_max_ = parameter.as_double();
      } else if (param_name == name_ + ".rotate_to_heading_angular_vel") {
        rotate_to_heading_angular_vel_ = parameter.as_double();
      } else if (param_name == name_ + ".rotate_to_heading_max_angular_accel") {
        rotate_to_heading_max_angular_accel_ = parameter.as_double();
      }

      // Update the smooth control law with the new params
      control_law_->setCurvatureConstants(k_phi_, k_delta_, beta_, lambda_);
      control_law_->setSlowdownRadius(slowdown_radius_);
      control_law_->setMaxDeceleration(deceleration_max_);
      control_law_->setSpeedLimit(v_linear_min_, v_linear_max_, v_angular_max_);
    }
  }
}

}  // namespace opennav_docking

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(opennav_docking::GracefulController, opennav_docking_core::Controller)
