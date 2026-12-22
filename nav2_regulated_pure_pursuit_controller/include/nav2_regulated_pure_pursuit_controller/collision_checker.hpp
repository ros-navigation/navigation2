// Copyright (c) 2022 Samsung Research America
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

#ifndef NAV2_REGULATED_PURE_PURSUIT_CONTROLLER__COLLISION_CHECKER_HPP_
#define NAV2_REGULATED_PURE_PURSUIT_CONTROLLER__COLLISION_CHECKER_HPP_

#include <string>
#include <vector>
#include <memory>
#include <algorithm>
#include <mutex>
#include <optional>

#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_util/odometry_utils.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "nav2_regulated_pure_pursuit_controller/parameter_handler.hpp"

#include "nav2_core/controller_exceptions.hpp"
#include "nav2_ros_common/node_utils.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_costmap_2d/costmap_filters/filter_values.hpp"

namespace nav2_regulated_pure_pursuit_controller
{

/**
 * @class nav2_regulated_pure_pursuit_controller::CollisionChecker
 * @brief Checks for collision based on a RPP control command
 */
class CollisionChecker
{
public:
  /**
   * @brief Constructor for nav2_regulated_pure_pursuit_controller::CollisionChecker
   */
  CollisionChecker(
    nav2::LifecycleNode::SharedPtr node,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros, Parameters * params);

  /**
   * @brief Destrructor for nav2_regulated_pure_pursuit_controller::CollisionChecker
   */
  ~CollisionChecker() = default;

  /**
   * @brief Whether collision is imminent
   * @param robot_pose Pose of robot
   * @param carrot_pose Pose of carrot
   * @param linear_vel linear velocity to forward project
   * @param angular_vel angular velocity to forward project
   * @param carrot_dist Distance to the carrot for PP
   * @param dist_to_path_end Distance remaining to the end of the path
   * @param angle_target Angle left to rotate when rotating to heading
   * @return Whether collision is imminent
   */
  bool isCollisionImminent(
    const geometry_msgs::msg::PoseStamped & robot_pose,
    const double & linear_vel, const double & angular_vel,
    const double & carrot_dist, const double & dist_to_path_end,
    const std::optional<double> & angle_target = std::nullopt);

  /**
   * @brief checks for collision at projected pose
   * @param x Pose of pose x
   * @param y Pose of pose y
   * @param theta orientation of Yaw
   * @return Whether in collision
   */
  bool inCollision(
    const double & x,
    const double & y,
    const double & theta);

  /**
   * @brief Cost at a point
   * @param x Pose of pose x
   * @param y Pose of pose y
   * @return Cost of pose in costmap
   */
  double costAtPose(const double & x, const double & y);

protected:
  /**
   * @brief Whether collision is imminent for rotation in place
   * @param robot_pose Pose of robot
   * @param angular_vel angular velocity to forward project
   * @param angle_target Angle left to rotate when rotating to heading
   * @param arc_pts_msg Projected poses for visualization
   * @return Whether collision is imminent
   */
  bool isRotationCollisionImminent(
    const geometry_msgs::msg::PoseStamped & robot_pose,
    const double & angular_vel,
    const std::optional<double> & angle_target,
    nav_msgs::msg::Path & arc_pts_msg);

  /**
   * @brief Whether collision is imminent for path tracking
   * @param robot_pose Pose of robot
   * @param linear_vel linear velocity to forward project
   * @param angular_vel angular velocity to forward project
   * @param carrot_dist Distance to the carrot for PP
   * @param dist_to_path_end Distance remaining to the end of the path
   * @param arc_pts_msg Projected poses for visualization
   * @return Whether collision is imminent
   */
  bool isPathCollisionImminent(
    const geometry_msgs::msg::PoseStamped & robot_pose,
    const double & linear_vel, const double & angular_vel,
    const double & carrot_dist, const double & dist_to_path_end,
    nav_msgs::msg::Path & arc_pts_msg);

  /**
   * @brief Add projected pose to the visualization
   * @param pose Projected pose
   * @param arc_pts_msg Projected poses for visualization
   */
  void addProjectedPose(
    const geometry_msgs::msg::Pose & pose,
    nav_msgs::msg::Path & arc_pts_msg);

  rclcpp::Logger logger_ {rclcpp::get_logger("RPPCollisionChecker")};
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_;
  std::unique_ptr<nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>>
  footprint_collision_checker_;
  Parameters * params_;
  nav2::Publisher<nav_msgs::msg::Path>::SharedPtr carrot_arc_pub_;
  rclcpp::Clock::SharedPtr clock_;
};

}  // namespace nav2_regulated_pure_pursuit_controller

#endif  // NAV2_REGULATED_PURE_PURSUIT_CONTROLLER__COLLISION_CHECKER_HPP_
