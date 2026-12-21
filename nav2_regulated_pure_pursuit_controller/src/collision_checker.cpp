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

#include <algorithm>
#include <string>
#include <limits>
#include <memory>
#include <vector>
#include <utility>

#include "nav2_regulated_pure_pursuit_controller/collision_checker.hpp"

namespace nav2_regulated_pure_pursuit_controller
{

using namespace nav2_costmap_2d;  // NOLINT

CollisionChecker::CollisionChecker(
  nav2::LifecycleNode::SharedPtr node,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros,
  Parameters * params)
{
  clock_ = node->get_clock();
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros_->getCostmap();
  params_ = params;

  // initialize collision checker and set costmap
  footprint_collision_checker_ = std::make_unique<nav2_costmap_2d::
      FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>>(costmap_);
  footprint_collision_checker_->setCostmap(costmap_);

  carrot_arc_pub_ = node->create_publisher<nav_msgs::msg::Path>("lookahead_collision_arc");
  carrot_arc_pub_->on_activate();
}

bool CollisionChecker::isCollisionImminent(
  const geometry_msgs::msg::PoseStamped & robot_pose,
  const double & linear_vel, const double & angular_vel,
  const double & carrot_dist, const double & dist_to_path_end,
  const std::optional<double> & angle_target)
{
  // Note(stevemacenski): This may be a bit unusual, but the robot_pose is in
  // odom frame and the carrot_pose is in robot base frame. Just how the data comes to us

  // visualization messages
  auto arc_pts_msg = std::make_unique<nav_msgs::msg::Path>();
  arc_pts_msg->header.frame_id = costmap_ros_->getGlobalFrameID();
  arc_pts_msg->header.stamp = robot_pose.header.stamp;
  geometry_msgs::msg::PoseStamped pose_msg;
  pose_msg.header.frame_id = arc_pts_msg->header.frame_id;
  pose_msg.header.stamp = arc_pts_msg->header.stamp;

  // check current point is OK
  if (inCollision(
      robot_pose.pose.position.x, robot_pose.pose.position.y,
      tf2::getYaw(robot_pose.pose.orientation)))
  {
    pose_msg.pose = robot_pose.pose;
    pose_msg.pose.position.z = 0.01;
    arc_pts_msg->poses.push_back(pose_msg);
    carrot_arc_pub_->publish(std::move(arc_pts_msg));
    return true;
  }

  if (fabs(linear_vel) < 0.01 && fabs(angular_vel) > 0.01) {
    // rotating to heading at goal or toward path
    return isRotationCollisionImminent(
      robot_pose, angular_vel, angle_target, std::move(arc_pts_msg));
  }

  // Normal path tracking
  return isPathCollisionImminent(
    robot_pose, linear_vel, angular_vel, carrot_dist, dist_to_path_end, std::move(arc_pts_msg));
}

bool CollisionChecker::isRotationCollisionImminent(
  const geometry_msgs::msg::PoseStamped & robot_pose,
  const double & angular_vel,
  const std::optional<double> & angle_target,
  std::unique_ptr<nav_msgs::msg::Path> arc_pts_msg)
{
  geometry_msgs::msg::PoseStamped pose_msg;
  pose_msg.header.frame_id = arc_pts_msg->header.frame_id;
  pose_msg.header.stamp = arc_pts_msg->header.stamp;

  // Equation finds the angular distance required for the largest
  // part of the robot radius to move to another costmap cell:
  // theta_min = 2.0 * sin ((res/2) / r_max)
  // via isosceles triangle r_max-r_max-resolution,
  // dividing by angular_velocity gives us a timestep.
  double max_radius = costmap_ros_->getLayeredCostmap()->getCircumscribedRadius();
  double projection_time =
    2.0 * sin((costmap_->getResolution() / 2) / max_radius) / fabs(angular_vel);

  geometry_msgs::msg::Pose curr_pose;
  curr_pose = robot_pose.pose;

  // only forward simulate within time requested
  double max_allowed_time_to_collision_check = params_->max_allowed_time_to_collision_up_to_carrot;
  int i = 1;
  while (i * projection_time < max_allowed_time_to_collision_check) {
    i++;

    double theta = tf2::getYaw(curr_pose.orientation);

    // apply velocity at curr_pose over distance
    theta += projection_time * angular_vel;
    curr_pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(theta);

    // check if past target heading, where the rotation is already done
    if (angle_target && (i - 1) * projection_time * fabs(angular_vel) > fabs(*angle_target)) {
      break;
    }

    // store it for visualization
    pose_msg.pose.position.x = curr_pose.position.x;
    pose_msg.pose.position.y = curr_pose.position.y;
    pose_msg.pose.position.z = 0.01;
    pose_msg.pose.orientation = curr_pose.orientation;
    arc_pts_msg->poses.push_back(pose_msg);

    // check for collision at the projected pose
    if (inCollision(curr_pose.position.x, curr_pose.position.y, theta)) {
      carrot_arc_pub_->publish(std::move(arc_pts_msg));
      return true;
    }
  }

  carrot_arc_pub_->publish(std::move(arc_pts_msg));

  return false;
}

bool CollisionChecker::isPathCollisionImminent(
  const geometry_msgs::msg::PoseStamped & robot_pose,
  const double & linear_vel, const double & angular_vel,
  const double & carrot_dist, const double & dist_to_path_end,
  std::unique_ptr<nav_msgs::msg::Path> arc_pts_msg)
{
  geometry_msgs::msg::PoseStamped pose_msg;
  pose_msg.header.frame_id = arc_pts_msg->header.frame_id;
  pose_msg.header.stamp = arc_pts_msg->header.stamp;

  double projection_time = costmap_->getResolution() / fabs(linear_vel);

  const geometry_msgs::msg::Point & robot_xy = robot_pose.pose.position;
  geometry_msgs::msg::Pose curr_pose;
  curr_pose = robot_pose.pose;

  // only forward simulate within time requested
  double max_allowed_time_to_collision_check = params_->max_allowed_time_to_collision_up_to_carrot;
  double simulation_distance_limit = carrot_dist;
  if (params_->min_distance_to_obstacle > 0.0) {
    max_allowed_time_to_collision_check = std::max(
      params_->max_allowed_time_to_collision_up_to_carrot,
      params_->min_distance_to_obstacle / std::max(
        std::abs(linear_vel),
        params_->min_approach_linear_velocity)
    );
    if (params_->use_velocity_scaled_lookahead_dist) {
      double base_simulation_dist;
      if (params_->allow_obstacle_checking_beyond_goal) {
        // consider the safe distance without considering the remaining path
        base_simulation_dist = std::max(carrot_dist, params_->min_distance_to_obstacle);
      } else {
        const double effective_min_dist = std::min(params_->min_distance_to_obstacle,
            dist_to_path_end);
        base_simulation_dist = std::max(carrot_dist, effective_min_dist);
      }
      simulation_distance_limit = std::min(base_simulation_dist, params_->max_lookahead_dist);
    }
  }
  int i = 1;
  while (i * projection_time < max_allowed_time_to_collision_check) {
    i++;

    double theta = tf2::getYaw(curr_pose.orientation);

    // apply velocity at curr_pose over distance
    curr_pose.position.x += projection_time * (linear_vel * cos(theta));
    curr_pose.position.y += projection_time * (linear_vel * sin(theta));
    theta += projection_time * angular_vel;
    curr_pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(theta);

    // check if past carrot pose, where no longer a thoughtfully valid command
    if (hypot(curr_pose.position.x - robot_xy.x,
        curr_pose.position.y - robot_xy.y) > simulation_distance_limit)
    {
      break;
    }

    // store it for visualization
    pose_msg.pose.position.x = curr_pose.position.x;
    pose_msg.pose.position.y = curr_pose.position.y;
    pose_msg.pose.position.z = 0.01;
    pose_msg.pose.orientation = curr_pose.orientation;
    arc_pts_msg->poses.push_back(pose_msg);

    // check for collision at the projected pose
    if (inCollision(curr_pose.position.x, curr_pose.position.y, theta)) {
      carrot_arc_pub_->publish(std::move(arc_pts_msg));
      return true;
    }
  }

  carrot_arc_pub_->publish(std::move(arc_pts_msg));

  return false;
}

bool CollisionChecker::inCollision(
  const double & x,
  const double & y,
  const double & theta)
{
  unsigned int mx, my;

  if (!costmap_->worldToMap(x, y, mx, my)) {
    RCLCPP_WARN_THROTTLE(
      logger_, *(clock_), 30000,
      "The dimensions of the costmap is too small to successfully check for "
      "collisions as far ahead as requested. Proceed at your own risk, slow the robot, or "
      "increase your costmap size.");
    return false;
  }

  double footprint_cost = footprint_collision_checker_->footprintCostAtPose(
    x, y, theta, costmap_ros_->getRobotFootprint());
  if (footprint_cost == static_cast<double>(NO_INFORMATION) &&
    costmap_ros_->getLayeredCostmap()->isTrackingUnknown())
  {
    return false;
  }

  // if occupied or unknown and not to traverse unknown space
  return footprint_cost >= static_cast<double>(LETHAL_OBSTACLE);
}


double CollisionChecker::costAtPose(const double & x, const double & y)
{
  unsigned int mx, my;

  if (!costmap_->worldToMap(x, y, mx, my)) {
    RCLCPP_FATAL(
      logger_,
      "The dimensions of the costmap is too small to fully include your robot's footprint, "
      "thusly the robot cannot proceed further");
    throw nav2_core::ControllerException(
            "RegulatedPurePursuitController: Dimensions of the costmap are too small "
            "to encapsulate the robot footprint at current speeds!");
  }

  unsigned char cost = costmap_->getCost(mx, my);
  return static_cast<double>(cost);
}

}  // namespace nav2_regulated_pure_pursuit_controller
