// Copyright (c) 2026 Dexory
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

#ifndef NAV2_CONTROLLER__PLUGINS__COMPOSITE_PROGRESS_CHECKER_HPP_
#define NAV2_CONTROLLER__PLUGINS__COMPOSITE_PROGRESS_CHECKER_HPP_

#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/progress_checker.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/logger.hpp"

namespace nav2_controller
{
/**
* @class CompositeProgressChecker
* @brief This plugin runs several progress checker plugins at once: the robot
* is progressing only if every one of them reports progress. Each nested plugin
* is loaded by name and has its own parameters. It allows, for instance, to pair
* a short-term check, which catches a robot that stopped moving, with a
* long-term check (a larger distance over a longer time), which catches a robot
* that keeps moving without going anywhere.
*/

class CompositeProgressChecker : public nav2_core::ProgressChecker
{
public:
  /**
   * @brief Construct a new Composite Progress Checker object
   */
  CompositeProgressChecker();

  /**
   * @brief Destroy the Composite Progress Checker object
   */
  ~CompositeProgressChecker() override = default;

  /**
   * @brief Load and initialize the nested progress checkers
   * @param parent Weak pointer to the lifecycle node
   * @param plugin_name Name of the plugin
   * @throw std::runtime_error if no nested progress checker is configured
   * @throw pluginlib::PluginlibException if a nested progress checker cannot be loaded
   */
  void initialize(
    const nav2::LifecycleNode::WeakPtr & parent,
    const std::string & plugin_name) override;

  /**
   * @brief Checks if the robot is progressing according to every nested progress checker
   * @param current_pose Current pose of the robot
   * @return true, if all the nested progress checkers report progress, false otherwise
   */
  bool check(const geometry_msgs::msg::PoseStamped & current_pose) override;

  /**
   * @brief Reset the state of every nested progress checker
   */
  void reset() override;

protected:
  struct NestedChecker
  {
    std::string name;
    std::string type;
    nav2_core::ProgressChecker::Ptr checker;
    // Outcome of its last check, to warn only once per failure
    bool progress{true};
  };

  // Declared before the nested progress checkers, which it has to outlive
  pluginlib::ClassLoader<nav2_core::ProgressChecker> loader_;
  std::vector<NestedChecker> checkers_;

  rclcpp::Logger logger_{rclcpp::get_logger("composite_progress_checker")};
  std::string plugin_name_;
};
}  // namespace nav2_controller

#endif  // NAV2_CONTROLLER__PLUGINS__COMPOSITE_PROGRESS_CHECKER_HPP_
