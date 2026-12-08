// Copyright (c) 2024 Open Navigation LLC
// Copyright (c) 2026 Karinca Robotics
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

#ifndef OPENNAV_DOCKING_CORE__CONTROLLER_HPP_
#define OPENNAV_DOCKING_CORE__CONTROLLER_HPP_

#include <memory>
#include <string>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"

namespace opennav_docking_core
{

/**
 * @class Controller
 * @brief Abstract interface for a docking controller for the docking server
 */
class Controller
{
public:
  using Ptr = std::shared_ptr<Controller>;

  /**
   * @brief Virtual destructor
   */
  virtual ~Controller() {}

  /**
   * @param  parent pointer to user's node
   * @param  name The name of this controller
   */
  virtual void configure(
    const nav2::LifecycleNode::WeakPtr & parent, const std::string & name) = 0;

  /**
   * @brief Method to cleanup resources used.
   */
  virtual void cleanup() = 0;

  /**
   * @brief Method to activate behavior.
   */
  virtual void activate() = 0;

  /**
   * @brief Method to deactivate behavior.
   */
  virtual void deactivate() = 0;

  /**
   * @brief Reset the state of the controller if necessary before a docking or undocking action
   */
  virtual void reset() {}

  /**
   * @brief Compute a velocity command using control law.
   * @param pose Target pose, in robot centric coordinates.
   * @param backward If true, robot will drive backwards to goal.
   * @returns Command velocity.
   */
  virtual geometry_msgs::msg::Twist computeVelocityCommand(
    const geometry_msgs::msg::Pose & pose, bool backward) = 0;

  /**
   * @brief Predict the robot pose after applying the control law for one time step.
   * @param dt Time step [s].
   * @param target Target pose, in robot centric coordinates.
   * @param current Current pose, in robot centric coordinates.
   * @param backward If true, robot will drive backwards to goal.
   * @returns Next pose, in robot centric coordinates.
   */
  virtual geometry_msgs::msg::Pose predictNextPose(
    const double dt, const geometry_msgs::msg::Pose & target,
    const geometry_msgs::msg::Pose & current, bool backward) = 0;

  /**
   * @brief Perform a command for in-place rotation.
   * @param angular_distance_to_heading Angular distance to goal.
   * @param current_velocity Current angular velocity.
   * @param dt Control loop duration [s].
   * @returns TwistStamped command for in-place rotation.
   */
  virtual geometry_msgs::msg::Twist computeRotateToHeadingCommand(
    const double & angular_distance_to_heading,
    const geometry_msgs::msg::Twist & current_velocity,
    const double & dt) = 0;
};

}  // namespace opennav_docking_core

#endif  // OPENNAV_DOCKING_CORE__CONTROLLER_HPP_
