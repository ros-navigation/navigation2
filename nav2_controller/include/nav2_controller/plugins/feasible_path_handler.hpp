// Copyright (c) 2022 Samsung Research America, @artofnothingness Alexey Budyakov
// Copyright (c) 2023 Dexory
// Copyright (c) 2023 Open Navigation LLC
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

#ifndef NAV2_CONTROLLER__PLUGINS__FEASIBLE_PATH_HANDLER_HPP_
#define NAV2_CONTROLLER__PLUGINS__FEASIBLE_PATH_HANDLER_HPP_

#include <string>
#include <vector>
#include <memory>
#include <utility>
#include "nav2_core/path_handler.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav2_ros_common/transform_manager.hpp"
#include "nav2_util/geometry_utils.hpp"

namespace nav2_controller
{
/**
 * @struct PrunablePath
 * @brief A path pruned by moving its start index rather than by erasing the passed
 * poses, so pruning does not move every remaining pose in memory. The passed poses
 * stay allocated until the path is replaced. The remaining length from each pose is
 * computed once when the path is set, so it always follows the start index.
 */
struct PrunablePath
{
  nav_msgs::msg::Path path;
  size_t start_index{0u};
  /**
   * Path length from each pose to the end of the path given to set(). Poses cut from
   * the end of the path afterwards are still counted, so it can be longer than the path.
   */
  std::vector<double> remaining_lengths;

  /**
   * @brief Set a new, unpruned path and compute the remaining length from each pose
   * @param new_path Path to set
   */
  void set(const nav_msgs::msg::Path & new_path)
  {
    path = new_path;
    start_index = 0u;
    remaining_lengths.assign(path.poses.size(), 0.0);
    for (size_t i = path.poses.size(); i > 1; --i) {
      remaining_lengths[i - 2] = remaining_lengths[i - 1] +
        nav2_util::geometry_utils::euclidean_distance(
        path.poses[i - 2].pose, path.poses[i - 1].pose);
    }
  }

  /**
   * @brief Get the first pose that has not been pruned
   * @return Iterator to the first pose that has not been pruned
   */
  nav2_core::PathIterator begin() {return path.poses.begin() + start_index;}

  /**
   * @brief Get the end of the path
   * @return Iterator past the last pose of the path
   */
  nav2_core::PathIterator end() {return path.poses.end();}

  /**
   * @brief Get the number of poses that have not been pruned
   * @return Number of poses that have not been pruned
   */
  size_t size() const {return path.poses.size() - start_index;}

  /**
   * @brief Check whether all poses have been pruned
   * @return True if no poses are left
   */
  bool empty() const {return size() == 0u;}

  /**
   * @brief Get the path length from the first pose that has not been pruned to the end
   * of the path given to set()
   * @return Remaining path length, 0 if no path was set
   */
  double remainingLength() const
  {
    return start_index < remaining_lengths.size() ? remaining_lengths[start_index] : 0.0;
  }

  /**
   * @brief Prune the poses before new_begin
   * @param new_begin Iterator to the new first pose of the path
   */
  void prune(const nav2_core::PathIterator & new_begin)
  {
    start_index = new_begin - path.poses.begin();
  }
};

/**
* @class FeasiblePathHandler
* @brief This plugin manages the global plan by clipping it to the local
* segment, typically bounded by the local costmap size
* and transforming the resulting path into the odom frame.
*/

class FeasiblePathHandler : public nav2_core::PathHandler
{
public:
  /**
   * @brief Construct a new Feasible Path Handler object
   */
  FeasiblePathHandler() = default;

  /**
   * @brief Destroy the Feasible Path Handler object
   */
  ~FeasiblePathHandler();

  /**
   * @brief Initialize parameters
   * @param parent Lifecycle node pointer
   * @param logger Node logging interface
   * @param plugin_name Name of the plugin
   * @param costmap_ros Costmap2DROS object
   * @param transform_manager Shared pointer to the transform manager
   */
  void initialize(
    const nav2::LifecycleNode::WeakPtr & parent,
    const rclcpp::Logger & logger,
    const std::string & plugin_name,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros,
    nav2::TransformManager::SharedPtr transform_manager) override;

  /**
   * @brief Set new reference plan
   * @param Path Path to use
   */
  void setPlan(const nav_msgs::msg::Path & path) override;

  /**
   * @brief Determines the portion of the global plan to be used for local control.
   * This function locates the start and end iterators of the global plan segment
   * that is relevant for controller computation based on the robot's current pose and local costmap.
   * @param pose Robot pose in odom frame
   * @return PathSegment A pair of iterators defining the start and end of the
   *         selected plan segment.
   */
  nav2_core::PathSegment findPlanSegment(
    const geometry_msgs::msg::PoseStamped & pose) override;

  /**
    * @brief Transforms a predefined segment of the global plan into the costmap global frame.
    * @param closest_point Iterator to the starting pose of the path segment.
    * @param pruned_plan_end Iterator to the ending pose of the path segment.
    * @return nav_msgs::msg::Path The transformed local plan segment in the costmap global frame.
    */
  nav_msgs::msg::Path transformLocalPlan(
    const nav2_core::PathIterator & closest_point,
    const nav2_core::PathIterator & pruned_plan_end) override;

  /**
   * @brief Get the global goal pose transformed to the costmap global frame
   * @param stamp Time to get the goal pose at
   * @return Transformed goal pose
   */
  geometry_msgs::msg::PoseStamped getTransformedGoal(
    const builtin_interfaces::msg::Time & stamp) override;

  /**
   * @brief Get the path length from the pose the plan was last pruned to until the end
   * of the plan, including the poses after a constraint that are not followed yet
   * @return Remaining path length
   */
  double getRemainingPathLength() override;

  /**
   * @brief Gets the global plan
   * @return The global plan
   */
  nav_msgs::msg::Path getPlan() {return global_plan_;}

protected:
  /**
    * @brief Transform a pose to the global reference frame
    * @param pose Current pose
    * @return output poose in global reference frame
    */
  geometry_msgs::msg::PoseStamped transformToGlobalPlanFrame(
    const geometry_msgs::msg::PoseStamped & pose);

  /**
   * Get the greatest extent of the costmap in meters from the center.
   * @return max of distance from center in meters to edge of costmap
   */
  double getCostmapMaxExtent() const;

  /**
    * @brief Check if the robot pose is within the set inversion tolerances
    * @param robot_pose Robot's current pose to check
    * @return bool If the robot pose is within the set inversion tolerances
    */
  bool isWithinInversionTolerances(const geometry_msgs::msg::PoseStamped & robot_pose);

  /**
    * @brief Prune a path to only interesting portions
    * @param plan Plan to prune
    * @param end Final path iterator
    */
  void prunePlan(nav_msgs::msg::Path & plan, const nav2_core::PathIterator end);

  // Dynamic parameters handler
  std::mutex mutex_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr post_set_params_handler_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr on_set_params_handler_;
  nav2::LifecycleNode::WeakPtr node_;
  rclcpp::Logger logger_ {rclcpp::get_logger("FeasiblePathHandler")};
  std::string plugin_name_;
  nav2::TransformManager::SharedPtr transform_manager_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav_msgs::msg::Path global_plan_;
  PrunablePath global_plan_up_to_constraint_;
  geometry_msgs::msg::PoseStamped global_pose_;
  unsigned int constraint_locale_{0u};
  bool reject_unit_path_, enforce_path_inversion_, enforce_path_rotation_;
  double max_robot_pose_search_dist_, transform_tolerance_, prune_distance_;
  float inversion_xy_tolerance_, inversion_yaw_tolerance_, minimum_rotation_angle_;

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
};
}  // namespace nav2_controller

#endif  // NAV2_CONTROLLER__PLUGINS__FEASIBLE_PATH_HANDLER_HPP_
