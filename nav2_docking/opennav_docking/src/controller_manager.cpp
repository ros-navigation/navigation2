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
#include <memory>

#include "rclcpp/logging.hpp"
#include "rclcpp/parameter.hpp"
#include "opennav_docking/controller_manager.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_util/string_utils.hpp"
#include "nav2_ros_common/node_utils.hpp"
#include "tf2/utils.hpp"
#include "nav2_ros_common/transform_manager.hpp"

using rcl_interfaces::msg::ParameterType;

namespace opennav_docking
{

ControllerManager::ControllerManager(
  const nav2::LifecycleNode::SharedPtr & node, nav2::TransformManager::SharedPtr transform_manager,
  std::string base_frame)
: transform_manager_(transform_manager), base_frame_(base_frame)
{
  logger_ = node->get_logger();

  // Declare controller_manager.<name>, using the deprecated controller.<name> if it is set
  auto declare = [&](const std::string & name, auto default_value) {
      try {
        default_value =
          node->declare_or_get_parameter<decltype(default_value)>("controller." + name);
        RCLCPP_WARN(
          logger_, "Parameter 'controller.%s' is deprecated. Use 'controller_manager.%s' instead.",
          name.c_str(), name.c_str());
      } catch (const std::exception &) {
      }
      return node->declare_or_get_parameter("controller_manager." + name, default_value);
    };

  std::string costmap_topic, footprint_topic;
  use_collision_detection_ = declare("use_collision_detection", true);
  costmap_topic = declare("costmap_topic", std::string("local_costmap/costmap_raw"));
  footprint_topic = declare("footprint_topic",
    std::string("local_costmap/published_footprint"));
  transform_tolerance_ = declare("transform_tolerance", 0.1);
  rotate_to_heading_angular_vel_ = declare("rotate_to_heading_angular_vel", 1.0);
  rotate_to_heading_max_angular_accel_ = declare("rotate_to_heading_max_angular_accel", 3.2);

  // Add callback for dynamic parameters
  post_set_params_handler_ = node->add_post_set_parameters_callback(
    std::bind(
      &ControllerManager::updateParametersCallback,
      this, std::placeholders::_1));
  on_set_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(
      &ControllerManager::validateParameterUpdatesCallback,
      this, std::placeholders::_1));

  if (use_collision_detection_) {
    configureCollisionChecker(node, costmap_topic, footprint_topic, transform_tolerance_);
  }

  trajectory_pub_ =
    node->create_publisher<nav_msgs::msg::Path>("docking_trajectory");
}

void ControllerManager::activate()
{
  for (auto & controller : controllers_) {
    controller.second->activate();
  }
}

void ControllerManager::deactivate()
{
  for (auto & controller : controllers_) {
    controller.second->deactivate();
  }
}

ControllerManager::~ControllerManager()
{
  post_set_params_handler_.reset();
  on_set_params_handler_.reset();
  for (auto & controller : controllers_) {
    controller.second->cleanup();
  }
  controllers_.clear();
  trajectory_pub_.reset();
  collision_checker_.reset();
  costmap_sub_.reset();
  footprint_sub_.reset();
}

bool ControllerManager::initialize(
  const nav2::LifecycleNode::SharedPtr & node, const std::vector<std::string> & dock_types)
{
  const std::vector<std::string> default_controller_ids{"controller"};
  const std::vector<std::string> controller_ids =
    node->declare_or_get_parameter("controllers", default_controller_ids);
  if (controller_ids.empty()) {
    RCLCPP_ERROR(logger_, "Docking controller plugins empty.");
    return false;
  }
  if (controller_ids == default_controller_ids) {
    nav2::declare_parameter_if_not_declared(
      node, "controller.plugin",
      rclcpp::ParameterValue(std::string("opennav_docking::GracefulController")));
  }

  for (const auto & name : controller_ids) {
    try {
      if (controllers_.count(name)) {
        throw std::runtime_error("Controller " + name + " is listed more than once.");
      }
      const std::string plugin_type = nav2::get_plugin_type_param(node, name);
      auto controller = controller_loader_.createSharedInstance(plugin_type);
      RCLCPP_INFO(
        logger_, "Created docking controller plugin %s of type %s",
        name.c_str(), plugin_type.c_str());
      controller->configure(node, name);
      opennav_docking_core::CollisionParams params;
      params.projection_time = node->declare_or_get_parameter(
        name + ".projection_time", params.projection_time);
      params.simulation_time_step = node->declare_or_get_parameter(
        name + ".simulation_time_step", params.simulation_time_step);
      params.dock_collision_threshold = node->declare_or_get_parameter(
        name + ".dock_collision_threshold", params.dock_collision_threshold);
      controller->setCollisionParams(params);
      controller->reset();
      controllers_.insert({name, controller});
    } catch (const std::exception & ex) {
      RCLCPP_FATAL(logger_, "Failed to create docking controller. Exception: %s", ex.what());
      return false;
    }
  }

  selected_controller_name_ = controller_ids.front();

  for (const auto & dock_type : dock_types) {
    std::string name = node->declare_or_get_parameter(
      dock_type + ".controller", std::string(""));
    if (name.empty()) {
      if (controllers_.size() > 1) {
        RCLCPP_ERROR(
          logger_, "Dock type %s must set its controller when more than one controller is loaded.",
          dock_type.c_str());
        return false;
      }
      name = controller_ids.front();
    }
    if (!controllers_.count(name)) {
      RCLCPP_ERROR(
        logger_, "Controller %s of dock type %s is not loaded.",
        name.c_str(), dock_type.c_str());
      return false;
    }
    dock_type_controllers_[dock_type] = name;
  }
  return true;
}

void ControllerManager::selectController(const std::string & dock_type)
{
  if (dock_type.empty() && dock_type_controllers_.size() == 1) {
    // If only one dock type and type not set, use the default dock type
    selected_controller_name_ = dock_type_controllers_.begin()->second;
  } else {
    selected_controller_name_ = dock_type_controllers_.at(dock_type);
  }
  controllers_.at(selected_controller_name_)->reset();
}

bool ControllerManager::computeVelocityCommand(
  const geometry_msgs::msg::Pose & pose,
  const geometry_msgs::msg::Pose & collision_pose, geometry_msgs::msg::Twist & cmd,
  const geometry_msgs::msg::TransformStamped & base_to_fixed_transform,
  bool is_docking, bool backward)
{
  std::lock_guard<std::mutex> lock(dynamic_params_lock_);
  cmd = controllers_.at(selected_controller_name_)->computeVelocityCommand(pose, backward);
  return isTrajectoryCollisionFree(pose, collision_pose, base_to_fixed_transform, is_docking,
    backward);
}

geometry_msgs::msg::Twist ControllerManager::computeRotateToHeadingCommand(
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

bool ControllerManager::isTrajectoryCollisionFree(
  const geometry_msgs::msg::Pose & target_pose, const geometry_msgs::msg::Pose & collision_pose,
  const geometry_msgs::msg::TransformStamped & base_to_fixed_transform,
  bool is_docking, bool backward)
{
  // Visualization of the trajectory
  auto trajectory = std::make_unique<nav_msgs::msg::Path>();
  trajectory->header.frame_id = base_frame_;
  trajectory->header.stamp = base_to_fixed_transform.header.stamp;

  // First pose
  geometry_msgs::msg::PoseStamped next_pose;
  next_pose.header.frame_id = base_frame_;
  trajectory->poses.push_back(next_pose);

  const auto & controller = controllers_.at(selected_controller_name_);
  const auto & params = controller->getCollisionParams();

  // Generate path
  double distance = std::numeric_limits<double>::max();
  unsigned int max_iter =
    static_cast<unsigned int>(ceil(params.projection_time / params.simulation_time_step));

  do{
    // Apply velocities to calculate next pose
    next_pose.pose = controller->predictNextPose(
      params.simulation_time_step, target_pose, next_pose.pose, backward);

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
    if (use_collision_detection_ &&
      dock_collision_distance > params.dock_collision_threshold &&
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

void ControllerManager::configureCollisionChecker(
  const nav2::LifecycleNode::SharedPtr & node,
  std::string costmap_topic, std::string footprint_topic, double transform_tolerance)
{
  costmap_sub_ = std::make_unique<nav2_costmap_2d::CostmapSubscriber>(node, costmap_topic);
  footprint_sub_ = std::make_unique<nav2_costmap_2d::FootprintSubscriber>(
    node, footprint_topic, *transform_manager_, base_frame_, transform_tolerance);
  collision_checker_ = std::make_shared<nav2_costmap_2d::CostmapTopicCollisionChecker>(
    *costmap_sub_, *footprint_sub_, node->get_name());
}

rcl_interfaces::msg::SetParametersResult ControllerManager::validateParameterUpdatesCallback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  static const std::vector<std::string> params_to_validate{
    ".rotate_to_heading_angular_vel", ".rotate_to_heading_max_angular_accel",
    ".projection_time", ".simulation_time_step", ".dock_collision_threshold"};
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  for (const auto & parameter : parameters) {
    const auto & param_type = parameter.get_type();
    const auto & param_name = parameter.get_name();
    const bool is_validated = std::any_of(
      params_to_validate.begin(), params_to_validate.end(),
      [&](const std::string & suffix) {return param_name.ends_with(suffix);});
    if (!is_validated) {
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
ControllerManager::updateParametersCallback(const std::vector<rclcpp::Parameter> & parameters)
{
  std::lock_guard<std::mutex> lock(dynamic_params_lock_);

  for (const auto & parameter : parameters) {
    if (parameter.get_type() != ParameterType::PARAMETER_DOUBLE) {
      continue;
    }
    const auto tokens = nav2_util::split(parameter.get_name(), '.');
    if (tokens.size() != 2) {
      continue;
    }
    const std::string & ns = tokens[0];
    const std::string & name = tokens[1];
    const double value = parameter.as_double();

    if (ns == "controller_manager" || ns == "controller") {
      if (name == "rotate_to_heading_angular_vel") {
        rotate_to_heading_angular_vel_ = value;
      } else if (name == "rotate_to_heading_max_angular_accel") {
        rotate_to_heading_max_angular_accel_ = value;
      }
    }
    const auto it = controllers_.find(ns);
    if (it != controllers_.end()) {
      auto params = it->second->getCollisionParams();
      if (name == "projection_time") {
        params.projection_time = value;
      } else if (name == "simulation_time_step") {
        params.simulation_time_step = value;
      } else if (name == "dock_collision_threshold") {
        params.dock_collision_threshold = value;
      }
      it->second->setCollisionParams(params);
    }
  }
}

}  // namespace opennav_docking
