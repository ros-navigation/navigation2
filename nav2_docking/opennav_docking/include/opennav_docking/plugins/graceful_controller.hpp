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

#ifndef OPENNAV_DOCKING__PLUGINS__GRACEFUL_CONTROLLER_HPP_
#define OPENNAV_DOCKING__PLUGINS__GRACEFUL_CONTROLLER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_costmap_2d/costmap_topic_collision_checker.hpp"
#include "nav2_graceful_controller/smooth_control_law.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav2_ros_common/transform_manager.hpp"
#include "opennav_docking_core/controller.hpp"

namespace opennav_docking
{
/**
 * @class opennav_docking::GracefulController
 * @brief Default control law for approaching a dock target
 */
class GracefulController : public opennav_docking_core::Controller
{
public:
  /**
   * @brief A constructor for opennav_docking::GracefulController
   */
  GracefulController() = default;

  /**
   * @brief A destructor for opennav_docking::GracefulController
   */
  ~GracefulController() override;

  /**
   * @copydoc opennav_docking_core::Controller::configure
   */
  void configure(
    const nav2::LifecycleNode::WeakPtr & parent, const std::string & name,
    nav2::TransformManager::SharedPtr transform_manager,
    std::shared_ptr<nav2_costmap_2d::CostmapTopicCollisionChecker> collision_checker) override;

  /**
   * @brief Method to cleanup resources used on shutdown.
   */
  void cleanup() override;

  /**
   * @brief Method to activate behavior.
   */
  void activate() override {}

  /**
   * @brief Method to deactivate behavior.
   */
  void deactivate() override {}

  /**
   * @copydoc opennav_docking_core::Controller::computeVelocityCommand
   */
  geometry_msgs::msg::Twist computeVelocityCommand(
    const geometry_msgs::msg::Pose & pose,
    const geometry_msgs::msg::TransformStamped & base_to_fixed_transform,
    bool is_docking, bool backward) override;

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
    bool is_docking, bool backward);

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

  // Dynamic parameters handler
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr post_set_params_handler_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr on_set_params_handler_;
  std::mutex dynamic_params_lock_;

  rclcpp::Logger logger_{rclcpp::get_logger("Controller")};
  std::string name_;
  nav2::LifecycleNode::WeakPtr node_;
  nav2::TransformManager::SharedPtr transform_manager_;
  std::shared_ptr<nav2_costmap_2d::CostmapTopicCollisionChecker> collision_checker_;
  // The trajectory of the robot while dock / undock for visualization / debug purposes
  nav2::Publisher<nav_msgs::msg::Path>::SharedPtr trajectory_pub_;
  // Smooth control law
  std::unique_ptr<nav2_graceful_controller::SmoothControlLaw> control_law_;
  double k_phi_, k_delta_, beta_, lambda_;
  double slowdown_radius_, deceleration_max_, v_linear_min_, v_linear_max_, v_angular_max_;
  // Time window to look ahead for collisions [s]
  double projection_time_;
  // Time step for projection time window [s]
  double simulation_time_step_;
  // Distance from the dock pose to ignore collisions [m]
  double dock_collision_threshold_;
};

}  // namespace opennav_docking

#endif  // OPENNAV_DOCKING__PLUGINS__GRACEFUL_CONTROLLER_HPP_
