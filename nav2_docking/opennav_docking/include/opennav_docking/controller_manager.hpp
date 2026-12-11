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

#ifndef OPENNAV_DOCKING__CONTROLLER_MANAGER_HPP_
#define OPENNAV_DOCKING__CONTROLLER_MANAGER_HPP_

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_costmap_2d/costmap_subscriber.hpp"
#include "nav2_costmap_2d/footprint_subscriber.hpp"
#include "nav2_costmap_2d/costmap_topic_collision_checker.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav2_ros_common/transform_manager.hpp"
#include "opennav_docking_core/controller.hpp"
#include "pluginlib/class_loader.hpp"

namespace opennav_docking
{
/**
 * @class opennav_docking::ControllerManager
 * @brief Default control law for approaching a dock target
 */
class ControllerManager
{
public:
  /**
   * @brief Configure ROS 2 parameters and the collision checker.
   *
   * @param node Lifecycle node
   * @param transform_manager Transform manager
   * @param base_frame Robot base frame
   */
  ControllerManager(
    const nav2::LifecycleNode::SharedPtr & node,
    nav2::TransformManager::SharedPtr transform_manager,
    std::string base_frame);

  /**
   * @brief A destructor for opennav_docking::ControllerManager
   */
  ~ControllerManager();

  /**
   * @brief An activation method
   */
  void activate();

  /**
   * @brief An deactivation method
   */
  void deactivate();

  /**
   * @brief Compute a velocity command using control law.
   * @param pose Target pose, in robot centric coordinates.
   * @param collision_pose The pose to use for collision checking, if different than target pose.
   * @param cmd Command velocity.
   * @param base_to_fixed_transform Transform from the robot base to the fixed frame.
   * @param is_docking If true, robot is docking. If false, robot is undocking.
   * @param backward If true, robot will drive backwards to goal.
   * @returns True if command is valid, false otherwise.
   */
  bool computeVelocityCommand(
    const geometry_msgs::msg::Pose & pose,
    const geometry_msgs::msg::Pose & collision_pose, geometry_msgs::msg::Twist & cmd,
    const geometry_msgs::msg::TransformStamped & base_to_fixed_transform,
    bool is_docking, bool backward = false);

  /**
   * @brief Perform a command for in-place rotation.
   * @param angular_distance_to_heading Angular distance to goal.
   * @param current_velocity Current angular velocity.
   * @param dt Control loop duration [s].
   * @returns TwistStamped command for in-place rotation.
   */
  geometry_msgs::msg::Twist computeRotateToHeadingCommand(
    const double & angular_distance_to_heading,
    const geometry_msgs::msg::Twist & current_velocity,
    const double & dt);

  /**
   * @brief Load the controller plugins and assign a controller to each dock type
   * @param node Lifecycle node
   * @param dock_types Dock types to assign a controller to
   * @return True if the controllers are loaded and every dock type has a loaded controller
   */
  bool initialize(
    const nav2::LifecycleNode::SharedPtr & node, const std::vector<std::string> & dock_types);

  /**
   * @brief Select the controller of a dock type for the following control calls
   * @param dock_type Dock type
   */
  void selectController(const std::string & dock_type);

protected:
  /**
   * @brief Check if a trajectory is collision free.
   *
   * @param target_pose Target pose, in robot centric coordinates.
   * @param collision_pose The pose to use for collision checking, if different than target pose.
   * @param base_to_fixed_transform Transform from the robot base to the fixed frame.
   * @param is_docking If true, robot is docking. If false, robot is undocking.
   * @param backward If true, robot will drive backwards to goal.
   * @return True if trajectory is collision free.
   */
  bool isTrajectoryCollisionFree(
    const geometry_msgs::msg::Pose & target_pose, const geometry_msgs::msg::Pose & collision_pose,
    const geometry_msgs::msg::TransformStamped & base_to_fixed_transform,
    bool is_docking, bool backward = false);

  /**
   * @brief Validate incoming parameter updates before applying them.
   * This callback is triggered when one or more parameters are about to be updated.
   * It checks the validity of parameter values and rejects updates that would lead
   * to invalid or inconsistent configurations
   * @param parameters List of parameters that are being updated.
   * @return rcl_interfaces::msg::SetParametersResult Result indicating whether the update is accepted.
   */
  rcl_interfaces::msg::SetParametersResult validateParameterUpdatesCallback(
    const std::vector<rclcpp::Parameter> & parameters);

  /**
   * @brief Apply parameter updates after validation
   * This callback is executed when parameters have been successfully updated.
   * It updates the internal configuration of the node with the new parameter values.
   * @param parameters List of parameters that have been updated.
   */
  void updateParametersCallback(const std::vector<rclcpp::Parameter> & parameters);

  /**
   * @brief Configure the collision checker.
   *
   * @param node Lifecycle node
   * @param costmap_topic Costmap topic
   * @param footprint_topic Footprint topic
   * @param transform_tolerance Transform tolerance
   */
  void configureCollisionChecker(
    const nav2::LifecycleNode::SharedPtr & node,
    std::string costmap_topic, std::string footprint_topic, double transform_tolerance);

  // Dynamic parameters handler
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr post_set_params_handler_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr on_set_params_handler_;
  std::mutex dynamic_params_lock_;

  rclcpp::Logger logger_{rclcpp::get_logger("Controller")};
  pluginlib::ClassLoader<opennav_docking_core::Controller> controller_loader_{
    "opennav_docking_core", "opennav_docking_core::Controller"};
  // Loaded controllers by name and destroyed before their pluginlib class loader
  std::unordered_map<std::string, opennav_docking_core::Controller::Ptr> controllers_;
  // Name of the selected controller
  std::string selected_controller_name_;
  // Controller name of each dock type
  std::unordered_map<std::string, std::string> dock_type_controllers_;

  // The trajectory of the robot while dock / undock for visualization / debug purposes
  nav2::Publisher<nav_msgs::msg::Path>::SharedPtr trajectory_pub_;

  // Used for collision checking
  bool use_collision_detection_;
  double projection_time_;
  double simulation_time_step_;
  double dock_collision_threshold_;
  double transform_tolerance_;
  nav2::TransformManager::SharedPtr transform_manager_;
  std::unique_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub_;
  std::unique_ptr<nav2_costmap_2d::FootprintSubscriber> footprint_sub_;
  std::shared_ptr<nav2_costmap_2d::CostmapTopicCollisionChecker> collision_checker_;
  std::string base_frame_;
  double rotate_to_heading_angular_vel_, rotate_to_heading_max_angular_accel_;
};

}  // namespace opennav_docking

#endif  // OPENNAV_DOCKING__CONTROLLER_MANAGER_HPP_
