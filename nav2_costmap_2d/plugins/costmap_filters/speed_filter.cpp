/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2020 Samsung Research Russia
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the <ORGANIZATION> nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * Author: Alexey Merzlyakov
 *********************************************************************/

#include "nav2_costmap_2d/costmap_filters/speed_filter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <memory>
#include <string>


#include "nav2_ros_common/validate_messages.hpp"
#include "nav2_ros_common/transform_manager.hpp"
#include "nav2_costmap_2d/costmap_filters/filter_values.hpp"
#include "nav2_util/occ_grid_utils.hpp"

namespace nav2_costmap_2d
{

SpeedFilter::SpeedFilter()
: filter_info_sub_(nullptr), mask_sub_(nullptr),
  speed_limit_pub_(nullptr), filter_mask_(nullptr), global_frame_(""),
  speed_limit_(NO_SPEED_LIMIT), speed_limit_prev_(NO_SPEED_LIMIT),
  lookahead_ref_dist_(std::numeric_limits<double>::infinity()),
  clear_path_on_reset_(false)
{
}

void SpeedFilter::initializeFilter(
  const std::string & filter_info_topic)
{
  std::lock_guard<CostmapFilter::mutex_t> guard(*getMutex());

  nav2::LifecycleNode::SharedPtr node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }

  // Declare "speed_limit_topic" parameter specific to SpeedFilter only
  std::string speed_limit_topic = node->declare_or_get_parameter(name_ + "." + "speed_limit_topic",
    std::string("speed_limit"));
  speed_limit_topic = joinWithParentNamespace(speed_limit_topic);

  // Path lookahead parameters
  enable_path_lookahead_ = node->declare_or_get_parameter(
    name_ + "." + "enable_path_lookahead", false);
  max_decel_ = node->declare_or_get_parameter(
    name_ + "." + "max_decel", -0.5);
  min_lookahead_ = node->declare_or_get_parameter(
    name_ + "." + "min_lookahead", 0.3);
  max_lookahead_ = node->declare_or_get_parameter(
    name_ + "." + "max_lookahead", 5.0);
  clear_path_on_reset_ = node->declare_or_get_parameter(
    name_ + "." + "clear_path_on_reset", false);
  std::string path_topic = node->declare_or_get_parameter(
    name_ + "." + "path_topic", std::string("plan"));
  std::string odom_topic = node->declare_or_get_parameter(
    name_ + "." + "odom_topic", std::string("odom"));

  // Check params
  if (enable_path_lookahead_) {
    if (max_decel_ >= 0.0) {
      RCLCPP_WARN(
        logger_,
        "SpeedFilter: max_decel should be negative,"
        "lookahead distance will be set to max_lookahead instead");
    }
    if (min_lookahead_ < 0.0) {
      RCLCPP_WARN(
        logger_,
        "SpeedFilter: min_lookahead = %f is negative,"
        "clamping to 0.0m", min_lookahead_);
      min_lookahead_ = 0.0;
    }
    if (max_lookahead_ < min_lookahead_) {
      RCLCPP_WARN(
        logger_,
        "SpeedFilter: max_lookahead = %f is less than min_lookahead = %f,"
        "clamping to min_lookahead.",
        max_lookahead_, min_lookahead_);
      max_lookahead_ = min_lookahead_;
    }
  }

  filter_info_topic_ = joinWithParentNamespace(filter_info_topic);
  // Setting new costmap filter info subscriber
  RCLCPP_INFO(
    logger_,
    "SpeedFilter: Subscribing to \"%s\" topic for filter info...",
    filter_info_topic_.c_str());
  filter_info_sub_ = node->create_subscription<nav2_msgs::msg::CostmapFilterInfo>(
    filter_info_topic_,
    std::bind(&SpeedFilter::filterInfoCallback, this, std::placeholders::_1),
    nav2::qos::LatchedSubscriptionQoS());

  // Get global frame required for speed limit publisher
  global_frame_ = layered_costmap_->getGlobalFrameID();

  // Create new speed limit publisher
  speed_limit_pub_ = node->create_publisher<nav2_msgs::msg::SpeedLimit>(
    speed_limit_topic);
  speed_limit_pub_->on_activate();

  // Path subscriptions and odom smoother if lookahead enabled
  if (enable_path_lookahead_) {
    std::string resolved_path_topic = joinWithParentNamespace(path_topic);
    RCLCPP_INFO(
      logger_,
      "SpeedFilter: Path lookahead enabled. Subscribing to \"%s\" topic for path...",
      resolved_path_topic.c_str());
    path_sub_ = node->create_subscription<nav_msgs::msg::Path>(
      resolved_path_topic,
      std::bind(&SpeedFilter::pathCallback, this, std::placeholders::_1));

    odom_smoother_ = std::make_shared<nav2_util::OdomSmoother>(
      node, 0.3, odom_topic);

    lookahead_pub_ = node->create_publisher<geometry_msgs::msg::PointStamped>(
      name_ + "/lookahead_point");
    lookahead_pub_->on_activate();
  }

  // Reset speed conversion states
  base_ = BASE_DEFAULT;
  multiplier_ = MULTIPLIER_DEFAULT;
  percentage_ = false;

  // Reset path lookahead states
  held_lookahead_dist_ = 0.0;
  lookahead_start_idx_ = 0;
  lookahead_ref_dist_ = std::numeric_limits<double>::infinity();
}

void SpeedFilter::filterInfoCallback(
  const nav2_msgs::msg::CostmapFilterInfo::ConstSharedPtr & msg)
{
  if (!nav2::validateMsg(*msg)) {
    RCLCPP_ERROR(logger_, "Received filter info message is malformed. Rejecting.");
    return;
  }

  std::lock_guard<CostmapFilter::mutex_t> guard(*getMutex());

  nav2::LifecycleNode::SharedPtr node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }

  if (!mask_sub_) {
    RCLCPP_INFO(
      logger_,
      "SpeedFilter: Received filter info from %s topic.", filter_info_topic_.c_str());
  } else {
    RCLCPP_WARN(
      logger_,
      "SpeedFilter: New costmap filter info arrived from %s topic. Updating old filter info.",
      filter_info_topic_.c_str());
    // Resetting previous subscriber each time when new costmap filter information arrives
    mask_sub_.reset();
  }

  // Set base_/multiplier_ or use speed limit in % of maximum speed
  base_ = msg->base;
  multiplier_ = msg->multiplier;
  if (msg->type == SPEED_FILTER_PERCENT) {
    // Using speed limit in % of maximum speed
    percentage_ = true;
    RCLCPP_INFO(
      logger_,
      "SpeedFilter: Using expressed in a percent from maximum speed"
      "speed_limit = %f + filter_mask_data * %f",
      base_, multiplier_);
  } else if (msg->type == SPEED_FILTER_ABSOLUTE) {
    // Using speed limit in m/s
    percentage_ = false;
    RCLCPP_INFO(
      logger_,
      "SpeedFilter: Using absolute speed_limit = %f + filter_mask_data * %f",
      base_, multiplier_);
  } else {
    RCLCPP_ERROR(logger_, "SpeedFilter: Mode is not supported");
    return;
  }

  mask_topic_ = joinWithParentNamespace(msg->filter_mask_topic);

  // Setting new filter mask subscriber
  RCLCPP_INFO(
    logger_,
    "SpeedFilter: Subscribing to \"%s\" topic for filter mask...",
    mask_topic_.c_str());
  mask_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
    mask_topic_,
    std::bind(&SpeedFilter::maskCallback, this, std::placeholders::_1),
    nav2::qos::LatchedSubscriptionQoS(3));
}

void SpeedFilter::maskCallback(
  const nav_msgs::msg::OccupancyGrid::ConstSharedPtr & msg)
{
  std::lock_guard<CostmapFilter::mutex_t> guard(*getMutex());

  if (!nav2::validateMsg(*msg)) {
    RCLCPP_ERROR(logger_, "SpeedFilter: Received malformed filter mask. Rejecting.");
    return;
  }

  if (!filter_mask_) {
    RCLCPP_INFO(
      logger_,
      "SpeedFilter: Received filter mask from %s topic.", mask_topic_.c_str());
  } else {
    RCLCPP_WARN(
      logger_,
      "SpeedFilter: New filter mask arrived from %s topic. Updating old filter mask.",
      mask_topic_.c_str());
    filter_mask_.reset();
  }

  filter_mask_ = msg;
}

void SpeedFilter::pathCallback(
  const nav_msgs::msg::Path::ConstSharedPtr & msg)
{
  if (!nav2::validateMsg(*msg)) {
    RCLCPP_ERROR(logger_, "Received path message is malformed. Rejecting.");
    return;
  }

  std::lock_guard<CostmapFilter::mutex_t> guard(*getMutex());

  current_path_ = msg;

  // Reset cached start index when new path is received
  lookahead_start_idx_ = 0;
  lookahead_ref_dist_ = std::numeric_limits<double>::infinity();
}

bool SpeedFilter::getSpeedLimitAtPose(
  const geometry_msgs::msg::Pose & pose,
  const geometry_msgs::msg::TransformStamped & mask_transform,
  double & speed_limit)
{
  geometry_msgs::msg::Pose mask_pose;  // robot coordinates in mask frame

  // All samples in this process call use the same global-to-mask transform.
  auto planar_pose = pose;
  planar_pose.position.z = 0.0;
  tf2::doTransform(planar_pose, mask_pose, mask_transform);

  // Converting mask_pose robot position to filter_mask_ indexes (mask_robot_i, mask_robot_j)
  unsigned int mask_robot_i, mask_robot_j;
  if (!nav2_util::worldToMap(
      filter_mask_, mask_pose.position.x, mask_pose.position.y,
      mask_robot_i, mask_robot_j))
  {
    return false;
  }

  // Getting filter_mask data from cell where the robot placed and
  // calculating speed limit value
  int8_t speed_mask_data = getMaskData(filter_mask_, mask_robot_i, mask_robot_j);
  if (speed_mask_data == SPEED_MASK_NO_LIMIT) {
    // Corresponding filter mask cell is free.
    // Setting no speed limit there.
    speed_limit = NO_SPEED_LIMIT;
  } else if (speed_mask_data == SPEED_MASK_UNKNOWN) {
    // Corresponding filter mask cell is unknown.
    // Do nothing.
    RCLCPP_ERROR(
      logger_,
      "SpeedFilter: Found unknown cell in filter_mask[%i, %i], "
      "which is invalid for this kind of filter",
      mask_robot_i, mask_robot_j);
    return false;
  } else {
    // Normal case: speed_mask_data in range of [1..100]
    speed_limit = speed_mask_data * multiplier_ + base_;
    if (percentage_) {
      if (speed_limit < 0.0 || speed_limit > 100.0) {
        RCLCPP_WARN(
          logger_,
          "SpeedFilter: Speed limit in filter_mask[%i, %i] is %f%%, "
          "out of bounds of [0, 100]. Setting it to no-limit value.",
          mask_robot_i, mask_robot_j, speed_limit);
        speed_limit = NO_SPEED_LIMIT;
      }
    } else {
      if (speed_limit < 0.0) {
        RCLCPP_WARN(
          logger_,
          "SpeedFilter: Speed limit in filter_mask[%i, %i] is less than 0 m/s, "
          "which can not be true. Setting it to no-limit value.",
          mask_robot_i, mask_robot_j);
        speed_limit = NO_SPEED_LIMIT;
      }
    }
  }
  return true;
}

void SpeedFilter::updateLookaheadStart(
  const nav_msgs::msg::Path & path,
  const geometry_msgs::msg::Pose & robot_pose)
{
  const auto & poses = path.poses;
  const size_t start = (lookahead_start_idx_ < poses.size()) ? lookahead_start_idx_ : 0;

  // distance_from_path() only scans forward from start
  const size_t forward_idx =
    nav2_util::distance_from_path(path, robot_pose, start).closest_segment_index;
  if (forward_idx != start) {
    lookahead_start_idx_ = forward_idx;
    lookahead_ref_dist_ = nav2_util::geometry_utils::euclidean_distance(
      robot_pose.position, poses[forward_idx].pose.position);
    return;
  }

  // Still on the cached segment. Moving forward along a segment moves the robot away from its
  // start point by at most one segment length, so only a larger increase over the closest
  // approach means the robot has backed away from the path.
  const double dist_to_cached_point = nav2_util::geometry_utils::euclidean_distance(
    robot_pose.position, poses[start].pose.position);
  const double segment_length = (start + 1 < poses.size()) ?
    nav2_util::geometry_utils::euclidean_distance(
    poses[start].pose.position, poses[start + 1].pose.position) : 0.0;
  const double threshold = backup_threshold_scale_ *
    std::max(segment_length, static_cast<double>(filter_mask_->info.resolution));

  if (dist_to_cached_point <= lookahead_ref_dist_ + threshold) {
    lookahead_ref_dist_ = std::min(lookahead_ref_dist_, dist_to_cached_point);
    return;
  }

  // Search back by as much path as the robot is away from the cached point. Bounding it keeps
  // a part of the path that passes near the robot, but is further back, out of reach.
  size_t back_idx = start;
  double walked = 0.0;
  while (back_idx != 0 && walked < dist_to_cached_point) {
    walked += nav2_util::geometry_utils::euclidean_distance(
      poses[back_idx - 1].pose.position, poses[back_idx].pose.position);
    back_idx--;
  }

  // Segments from start onward were already searched above, so only back_idx..start (inclusive,
  // hence the half segment margin) needs to be searched again.
  lookahead_start_idx_ = nav2_util::distance_from_path(
    path, robot_pose, back_idx, walked + 0.5 * segment_length).closest_segment_index;
  lookahead_ref_dist_ = nav2_util::geometry_utils::euclidean_distance(
    robot_pose.position, poses[lookahead_start_idx_].pose.position);
}

bool SpeedFilter::getSpeedLimitFromLookahead(
  const geometry_msgs::msg::Pose & robot_pose,
  double lookahead_dist,
  const geometry_msgs::msg::TransformStamped & mask_transform,
  double & speed_limit)
{
  double min_speed_limit = std::numeric_limits<double>::max();

  // Release the hold by default, a stricter limit ahead re-arms it
  held_lookahead_dist_ = 0.0;

  // Lookahead endpoint for visualization
  auto lookahead_point_msg = std::make_unique<geometry_msgs::msg::PointStamped>();
  lookahead_point_msg->header.frame_id = global_frame_;
  lookahead_point_msg->header.stamp = clock_->now();
  lookahead_point_msg->point = robot_pose.position;

  // Transform path if not in the global frame
  nav_msgs::msg::Path transformed_path;
  if (!nav2_util::transformPathInTargetFrame(
      *current_path_, transformed_path, *transform_manager_, global_frame_,
      transform_tolerance_))
  {
    RCLCPP_ERROR_THROTTLE(
      logger_, *(clock_), 5000,
      "SpeedFilter: Failed to transform path to global frame, "
      "no speed limit will be published");
    return false;
  }

  const auto & poses = transformed_path.poses;
  updateLookaheadStart(transformed_path, robot_pose);

  // Check robot's current pose
  double limit_at_robot_pose = NO_SPEED_LIMIT;
  if (!getSpeedLimitAtPose(robot_pose, mask_transform, limit_at_robot_pose)) {
    // Pose mapped outside mask or transform failed
    RCLCPP_ERROR_THROTTLE(logger_, *(clock_), 5000,
        "SpeedFilter: Failed to get speed limit at robot pose");
    return false;
  }

  if (limit_at_robot_pose != NO_SPEED_LIMIT) {
    min_speed_limit = limit_at_robot_pose;
  }

  // Walk poses from the lookahead start index forward, sampling the speed limit at each pose.
  double dist_along_path = 0.0;
  for (size_t i = lookahead_start_idx_; i < poses.size(); ++i) {
    if (dist_along_path > lookahead_dist) {
      break;
    }

    // Update lookahead endpoint for visualization
    lookahead_point_msg->point = poses[i].pose.position;

    double sampled_speed_limit = NO_SPEED_LIMIT;
    if (getSpeedLimitAtPose(poses[i].pose, mask_transform, sampled_speed_limit) &&
      sampled_speed_limit != NO_SPEED_LIMIT)
    {
      min_speed_limit = std::min(min_speed_limit, sampled_speed_limit);
    }

    // Accumulate distance to the next pose for the following iteration's check
    if (i + 1 < poses.size()) {
      dist_along_path += nav2_util::geometry_utils::euclidean_distance(
        poses[i].pose.position, poses[i + 1].pose.position);
    }
  }

  if (lookahead_pub_ && lookahead_pub_->get_subscription_count() > 0) {
    lookahead_pub_->publish(std::move(lookahead_point_msg));
  }

  // No limit found anywhere along the lookahead, fall back to no-limit
  if (min_speed_limit == std::numeric_limits<double>::max()) {
    min_speed_limit = NO_SPEED_LIMIT;
  }

  // Hold the lookahead distance if upcoming speed limit is different from the current one
  if (limit_at_robot_pose != min_speed_limit) {
    held_lookahead_dist_ = lookahead_dist;
  }

  speed_limit = min_speed_limit;
  return true;
}

void SpeedFilter::process(
  nav2_costmap_2d::Costmap2D & /*master_grid*/,
  int /*min_i*/, int /*min_j*/, int /*max_i*/, int /*max_j*/,
  const geometry_msgs::msg::Pose & pose)
{
  std::lock_guard<CostmapFilter::mutex_t> guard(*getMutex());

  if (!filter_mask_) {
    // Show warning message every 2 seconds to not litter an output
    RCLCPP_WARN_THROTTLE(
      logger_, *(clock_), 2000,
      "SpeedFilter: Filter mask was not received");
    return;
  }

  std::string mask_transform_error;
  const auto mask_transform = transform_manager_->getLatestTransform(
    filter_mask_->header.frame_id, global_frame_, transform_staleness_threshold_,
      &mask_transform_error);
  if (!mask_transform) {
    RCLCPP_ERROR(logger_, "SpeedFilter: Failed to transform global frame to mask frame: %s",
      mask_transform_error.c_str());
    return;
  }

  // Decide path lookahead vs just checking at robot pose.
  // Path lookahead requires a non-empty path received
  const bool use_path_lookahead =
    enable_path_lookahead_ &&
    current_path_ && !current_path_->poses.empty();

  if (use_path_lookahead) {
    const auto twist = odom_smoother_->getTwist();
    const double linear_vel = std::abs(twist.linear.x);

    // Calculate lookahead distance at current velocity
    double d_lookahead = max_lookahead_;
    if (max_decel_ < 0.0) {
      d_lookahead = (linear_vel * linear_vel) / (2.0 * std::abs(max_decel_));
      d_lookahead = std::clamp(d_lookahead, min_lookahead_, max_lookahead_);

      // If lookahead distance is being held, don't let it shrink below the held value
      d_lookahead = std::max(d_lookahead, held_lookahead_dist_);
    }

    if (!getSpeedLimitFromLookahead(pose, d_lookahead, *mask_transform, speed_limit_)) {
      RCLCPP_ERROR(logger_, "SpeedFilter: Failed to get speed limit from lookahead");
      return;
    }
  } else {
    if (!getSpeedLimitAtPose(pose, *mask_transform, speed_limit_)) {
      RCLCPP_ERROR(logger_, "SpeedFilter: Failed to get speed limit at pose");
      return;
    }
  }

  if (speed_limit_ != speed_limit_prev_) {
    if (speed_limit_ != NO_SPEED_LIMIT) {
      RCLCPP_DEBUG(logger_, "SpeedFilter: Speed limit is set to %f", speed_limit_);
    } else {
      RCLCPP_DEBUG(logger_, "SpeedFilter: Speed limit is set to its default value");
    }

    // Forming and publishing new SpeedLimit message
    std::unique_ptr<nav2_msgs::msg::SpeedLimit> msg =
      std::make_unique<nav2_msgs::msg::SpeedLimit>();
    msg->header.frame_id = global_frame_;
    msg->header.stamp = clock_->now();
    msg->percentage = percentage_;
    msg->speed_limit = speed_limit_;
    speed_limit_pub_->publish(std::move(msg));

    speed_limit_prev_ = speed_limit_;
  }
}

void SpeedFilter::resetFilter()
{
  std::lock_guard<CostmapFilter::mutex_t> guard(*getMutex());

  filter_info_sub_.reset();
  mask_sub_.reset();
  if (clear_path_on_reset_) {
    // resetFilter() also runs on a full costmap clear, not only on deactivation.
    current_path_.reset();
  }
  if (speed_limit_pub_) {
    speed_limit_pub_->on_deactivate();
    speed_limit_pub_.reset();
  }
  if (lookahead_pub_) {
    lookahead_pub_->on_deactivate();
    lookahead_pub_.reset();
  }
}

bool SpeedFilter::isActive()
{
  std::lock_guard<CostmapFilter::mutex_t> guard(*getMutex());

  if (filter_mask_) {
    return true;
  }
  return false;
}

}  // namespace nav2_costmap_2d

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nav2_costmap_2d::SpeedFilter, nav2_costmap_2d::Layer)
