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

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/logging.hpp"
#include "rclcpp/parameter.hpp"
#include "opennav_docking/plugins/graceful_controller.hpp"
#include "nav2_core/docking_exceptions.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using rcl_interfaces::msg::ParameterType;

namespace opennav_docking
{

void GracefulController::configure(
  const nav2::LifecycleNode::WeakPtr & parent, const std::string & name,
  nav2::TransformManager::SharedPtr transform_manager,
  std::shared_ptr<nav2_costmap_2d::CostmapTopicCollisionChecker> collision_checker)
{
  node_ = parent;
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }
  name_ = name;
  logger_ = node->get_logger();
  transform_manager_ = transform_manager;
  base_frame_ = node->declare_or_get_parameter("base_frame", std::string("base_link"));
  fixed_frame_ = node->declare_or_get_parameter("fixed_frame", std::string("odom"));
  transform_staleness_threshold_ =
    node->declare_or_get_parameter("transform_staleness_threshold", 0.0);
  collision_checker_ = collision_checker;
  trajectory_pub_ = node->create_publisher<nav_msgs::msg::Path>("docking_trajectory");

  k_phi_ = node->declare_or_get_parameter(name_ + ".k_phi", 3.0);
  k_delta_ = node->declare_or_get_parameter(name_ + ".k_delta", 2.0);
  beta_ = node->declare_or_get_parameter(name_ + ".beta", 0.4);
  lambda_ = node->declare_or_get_parameter(name_ + ".lambda", 2.0);
  v_linear_min_ = node->declare_or_get_parameter(name_ + ".v_linear_min", 0.1);
  v_linear_max_ = node->declare_or_get_parameter(name_ + ".v_linear_max", 0.25);
  v_angular_max_ = node->declare_or_get_parameter(name_ + ".v_angular_max", 0.75);
  slowdown_radius_ = node->declare_or_get_parameter(name_ + ".slowdown_radius", 0.25);
  deceleration_max_ = node->declare_or_get_parameter(name_ + ".deceleration_max", 2.5);
  projection_time_ = node->declare_or_get_parameter(name_ + ".projection_time", 5.0);
  simulation_time_step_ = node->declare_or_get_parameter(name_ + ".simulation_time_step", 0.1);
  dock_collision_threshold_ =
    node->declare_or_get_parameter(name_ + ".dock_collision_threshold", 0.3);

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
  trajectory_pub_.reset();
  collision_checker_.reset();
  transform_manager_.reset();
}

geometry_msgs::msg::Twist GracefulController::computeVelocityCommand(
  const geometry_msgs::msg::Pose & pose, bool is_docking, bool backward)
{
  geometry_msgs::msg::Pose target_pose = pose;
  if (is_docking) {
    // The control law can get jittery when close to the end when atan2's can explode.
    // Thus, we backward project the controller's target pose a little bit after the
    // dock so that the robot never gets to the end of the spiral before its in contact
    // with the dock to stop the docking procedure.
    const double backward_projection = 0.25;
    const double yaw = tf2::getYaw(target_pose.orientation) + (backward ? M_PI : 0.0);
    target_pose.position.x += cos(yaw) * backward_projection;
    target_pose.position.y += sin(yaw) * backward_projection;
  }

  std::lock_guard<std::mutex> lock(dynamic_params_lock_);
  const auto cmd = control_law_->calculateRegularVelocity(target_pose, backward);
  if (!isTrajectoryCollisionFree(target_pose, pose, is_docking, backward)) {
    throw nav2_core::FailedToControl("Failed to get control");
  }
  return cmd;
}

bool GracefulController::isTrajectoryCollisionFree(
  const geometry_msgs::msg::Pose & target_pose, const geometry_msgs::msg::Pose & collision_pose,
  bool is_docking, bool backward)
{
  // Transform from the robot base to the fixed frame
  std::string transform_error;
  const auto transform = transform_manager_->getLatestTransform(
    fixed_frame_, base_frame_, transform_staleness_threshold_, &transform_error);
  if (!transform) {
    throw nav2_core::DockingTFError(
            "Transform error: failed to get a fresh transform from " + base_frame_ + " to " +
            fixed_frame_ + ": " + transform_error);
  }
  const auto & base_to_fixed_transform = *transform;

  // Visualization of the trajectory
  auto trajectory = std::make_unique<nav_msgs::msg::Path>();
  trajectory->header.frame_id = base_to_fixed_transform.child_frame_id;
  trajectory->header.stamp = base_to_fixed_transform.header.stamp;

  // First pose
  geometry_msgs::msg::PoseStamped next_pose;
  next_pose.header.frame_id = base_to_fixed_transform.child_frame_id;
  trajectory->poses.push_back(next_pose);

  // Generate path
  double distance = std::numeric_limits<double>::max();
  unsigned int max_iter =
    static_cast<unsigned int>(ceil(projection_time_ / simulation_time_step_));

  do{
    // Apply velocities to calculate next pose
    next_pose.pose = control_law_->calculateNextPose(
      simulation_time_step_, target_pose, next_pose.pose, backward);

    // Add the pose to the trajectory for visualization
    trajectory->poses.push_back(next_pose);

    // Transform pose from base_frame into fixed_frame
    geometry_msgs::msg::PoseStamped local_pose = next_pose;
    local_pose.header.stamp = trajectory->header.stamp;
    tf2::doTransform(local_pose, local_pose, base_to_fixed_transform);

    // Determine the distance at which to check for collisions
    // Skip the final segment of the trajectory for docking
    // and the initial segment for undocking
    // This avoids false positives when the robot is at the dock
    distance = nav2_util::geometry_utils::euclidean_distance(collision_pose, next_pose.pose);
    double dock_collision_distance = is_docking ? distance :
      std::hypot(next_pose.pose.position.x, next_pose.pose.position.y);

    // If this distance is greater than the dock_collision_threshold, check for collisions
    if (collision_checker_ &&
      dock_collision_distance > dock_collision_threshold_ &&
      !collision_checker_->isCollisionFree(local_pose.pose))
    {
      RCLCPP_WARN(
        logger_, "Collision detected at pose: (%.2f, %.2f, %.2f) in frame %s",
        local_pose.pose.position.x, local_pose.pose.position.y, local_pose.pose.position.z,
        local_pose.header.frame_id.c_str());
      trajectory_pub_->publish(std::move(trajectory));
      return false;
    }
  }while(distance > 1e-2 && trajectory->poses.size() < max_iter);

  trajectory_pub_->publish(std::move(trajectory));

  return true;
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
    // Docking server's base parameters which are also used by this plugin
    if (param_type == rcl_interfaces::msg::ParameterType::PARAMETER_STRING) {
      if (param_name == "base_frame") {
        base_frame_ = parameter.as_string();
      } else if (param_name == "fixed_frame") {
        fixed_frame_ = parameter.as_string();
      }
      continue;
    }
    if (param_type == rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE &&
      param_name == "transform_staleness_threshold")
    {
      transform_staleness_threshold_ = parameter.as_double();
      continue;
    }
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
      } else if (param_name == name_ + ".projection_time") {
        projection_time_ = parameter.as_double();
      } else if (param_name == name_ + ".simulation_time_step") {
        simulation_time_step_ = parameter.as_double();
      } else if (param_name == name_ + ".dock_collision_threshold") {
        dock_collision_threshold_ = parameter.as_double();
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
