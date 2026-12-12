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

#include <memory>
#include "nav2_ros_common/transform_manager.hpp"
#include "angles/angles.h"
#include "pluginlib/class_list_macros.hpp"
#include "nav2_controller/plugins/feasible_path_handler.hpp"
#include "nav2_util/path_utils.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_core/controller_exceptions.hpp"


using rcl_interfaces::msg::ParameterType;
using std::placeholders::_1;

namespace nav2_controller
{
using nav2_util::geometry_utils::euclidean_distance;

void PrunablePath::set(const nav_msgs::msg::Path & new_path)
{
  path = new_path;
  start_index = 0u;
  remaining_lengths.assign(path.poses.size(), 0.0);
  for (size_t i = path.poses.size(); i > 1; --i) {
    remaining_lengths[i - 2] = remaining_lengths[i - 1] +
      euclidean_distance(path.poses[i - 2].pose, path.poses[i - 1].pose);
  }
}

FeasiblePathHandler::~FeasiblePathHandler()
{
  auto node = node_.lock();
  if (post_set_params_handler_ && node) {
    node->remove_post_set_parameters_callback(post_set_params_handler_.get());
  }
  post_set_params_handler_.reset();
  if (on_set_params_handler_ && node) {
    node->remove_on_set_parameters_callback(on_set_params_handler_.get());
  }
  on_set_params_handler_.reset();
}

void FeasiblePathHandler::initialize(
  const nav2::LifecycleNode::WeakPtr & parent,
  const rclcpp::Logger & logger,
  const std::string & plugin_name,
  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros,
  nav2::TransformManager::SharedPtr transform_manager)
{
  logger_ = logger;
  plugin_name_ = plugin_name;
  node_ = parent;
  auto node = node_.lock();
  costmap_ros_ = costmap_ros;
  transform_manager_ = transform_manager;
  transform_tolerance_ = costmap_ros_->getTransformTolerance();
  reject_unit_path_ = node->declare_or_get_parameter(
    plugin_name + ".reject_unit_path", false);
  max_robot_pose_search_dist_ = node->declare_or_get_parameter(
    plugin_name + ".max_robot_pose_search_dist", getCostmapMaxExtent());
  prune_distance_ = node->declare_or_get_parameter(
    plugin_name + ".prune_distance", 2.0);
  enforce_path_inversion_ = node->declare_or_get_parameter(
    plugin_name + ".enforce_path_inversion", false);
  enforce_path_rotation_ = node->declare_or_get_parameter(
    plugin_name + ".enforce_path_rotation", false);
  inversion_xy_tolerance_ = node->declare_or_get_parameter(
    plugin_name + ".inversion_xy_tolerance", 0.2);
  inversion_yaw_tolerance_ = node->declare_or_get_parameter(
    plugin_name + ".inversion_yaw_tolerance", 0.4);
  minimum_rotation_angle_ = node->declare_or_get_parameter(
    plugin_name + ".minimum_rotation_angle", 0.785);
  if (max_robot_pose_search_dist_ < 0.0) {
    RCLCPP_WARN(
      logger_, "Max robot search distance is negative, setting to max to search"
      " every point on path for the closest value.");
    max_robot_pose_search_dist_ = std::numeric_limits<double>::max();
  }
  constraint_locale_ = 0u;
  if (!enforce_path_rotation_) {
    minimum_rotation_angle_ = 0.0f;
  }

  // Add callback for dynamic parameters
  post_set_params_handler_ = node->add_post_set_parameters_callback(
    std::bind(
      &FeasiblePathHandler::updateParametersCallback,
      this, std::placeholders::_1));
  on_set_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(
      &FeasiblePathHandler::validateParameterUpdatesCallback,
      this, std::placeholders::_1));
}

double FeasiblePathHandler::getCostmapMaxExtent() const
{
  const double max_costmap_dim_meters = std::max(
    costmap_ros_->getCostmap()->getSizeInMetersX(),
    costmap_ros_->getCostmap()->getSizeInMetersY());
  return max_costmap_dim_meters / 2.0;
}

void FeasiblePathHandler::prunePlan(nav_msgs::msg::Path & plan, const nav2_core::PathIterator end)
{
  plan.poses.erase(plan.poses.begin(), end);
}

bool FeasiblePathHandler::isWithinInversionTolerances(
  const geometry_msgs::msg::PoseStamped & robot_pose)
{
  // Keep full path if we are within tolerance of the inversion pose
  const auto last_pose = global_plan_up_to_constraint_.path.poses.back();
  float distance = hypotf(
    robot_pose.pose.position.x - last_pose.pose.position.x,
    robot_pose.pose.position.y - last_pose.pose.position.y);

  float angle_distance = angles::shortest_angular_distance(
    tf2::getYaw(robot_pose.pose.orientation),
    tf2::getYaw(last_pose.pose.orientation));

  return distance <= inversion_xy_tolerance_ &&
         fabs(angle_distance) <= inversion_yaw_tolerance_;
}

void FeasiblePathHandler::setPlan(const nav_msgs::msg::Path & path)
{
  std::lock_guard<std::mutex> lock_reinit(mutex_);
  global_plan_ = path;
  global_plan_up_to_constraint_.set(global_plan_);
  if (enforce_path_inversion_ || enforce_path_rotation_) {
    constraint_locale_ = nav2_util::removePosesAfterFirstConstraint(
      global_plan_up_to_constraint_.path, enforce_path_inversion_, minimum_rotation_angle_);
  }
}

geometry_msgs::msg::PoseStamped FeasiblePathHandler::transformToGlobalPlanFrame(
  const geometry_msgs::msg::PoseStamped & pose)
{
  if (global_plan_up_to_constraint_.empty()) {
    throw nav2_core::InvalidPath("Received plan with zero length");
  }

  if (reject_unit_path_ && global_plan_up_to_constraint_.size() == 1u) {
    throw nav2_core::InvalidPath("Received plan with length of one");
  }

  // let's get the pose of the robot in the frame of the plan

  std::string robot_pose_error;
  const auto robot_pose = transform_manager_->transformStampedPose(
    global_plan_up_to_constraint_.path.header.frame_id, pose,
    transform_tolerance_, &robot_pose_error);
  if (!robot_pose) {
    throw nav2_core::ControllerTFError("Unable to transform robot pose into global plan's frame: " +
        robot_pose_error);
  }
  return *robot_pose;
}

nav2_core::PathSegment FeasiblePathHandler::findPlanSegment(
  const geometry_msgs::msg::PoseStamped & pose)
{
  std::lock_guard<std::mutex> lock_reinit(mutex_);
  global_pose_ = transformToGlobalPlanFrame(pose);

  // Limit the search for the closest pose up to max_robot_pose_search_dist on the path
  auto closest_pose_upper_bound =
    nav2_util::geometry_utils::first_after_integrated_distance(
    global_plan_up_to_constraint_.begin(), global_plan_up_to_constraint_.end(),
      max_robot_pose_search_dist_);

  // First find the closest pose on the path to the robot
  // bounded by when the path turns around (if it does) so we don't get a pose from a later
  // portion of the path
  auto closest_point =
    nav2_util::geometry_utils::min_by(
    global_plan_up_to_constraint_.begin(), closest_pose_upper_bound,
    [this](const geometry_msgs::msg::PoseStamped & ps) {
      return euclidean_distance(global_pose_, ps);
    });

  // Do not prune the global plan below 2 points, so there are enough points to interpolate the
  // end-of-path direction.
  if (global_plan_up_to_constraint_.size() > 1u &&
    closest_point == std::prev(global_plan_up_to_constraint_.end()))
  {
    closest_point = std::prev(closest_point);
  }

  auto pruned_plan_end =
    nav2_util::geometry_utils::first_after_integrated_distance(
    closest_point, global_plan_up_to_constraint_.end(), prune_distance_);

  return {closest_point, pruned_plan_end};
}


nav_msgs::msg::Path FeasiblePathHandler::transformLocalPlan(
  const nav2_core::PathIterator & closest_point,
  const nav2_core::PathIterator & pruned_plan_end)
{
  std::lock_guard<std::mutex> lock_reinit(mutex_);
  nav_msgs::msg::Path transformed_plan;
  transformed_plan.header.frame_id = costmap_ros_->getGlobalFrameID();
  transformed_plan.header.stamp = global_pose_.header.stamp;
  unsigned int mx, my;

  // Uses timestamp which has already been validated for staleness
  std::string tf_error_details;
  const auto plan_to_costmap = transform_manager_->getStampedTransform(
    costmap_ros_->getGlobalFrameID(), global_plan_.header.frame_id,
    rclcpp::Time(global_pose_.header.stamp), transform_tolerance_, &tf_error_details);
  if (!plan_to_costmap) {
    throw nav2_core::ControllerTFError(
      "Unable to transform global plan into costmap frame: " + tf_error_details);
  }

  // Find the furthest relevant pose on the path to consider within costmap
  // bounds
  // Transforming it to the costmap frame in the same loop
  std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(
    *(costmap_ros_->getCostmap()->getMutex()));
  for (auto global_plan_pose = closest_point; global_plan_pose != pruned_plan_end;
    ++global_plan_pose)
  {
    geometry_msgs::msg::PoseStamped plan_pose = *global_plan_pose;
    plan_pose.header = global_pose_.header;
    geometry_msgs::msg::PoseStamped costmap_plan_pose;
    tf2::doTransform(plan_pose, costmap_plan_pose, *plan_to_costmap);
    if (!costmap_ros_->getCostmap()->worldToMap(
        costmap_plan_pose.pose.position.x,
        costmap_plan_pose.pose.position.y, mx, my))
    {
      break;
    }

    transformed_plan.poses.push_back(costmap_plan_pose);
  }

  // Remove the portion of the global plan that we've already passed so we don't
  // process it on the next iteration (this is called path pruning)
  global_plan_up_to_constraint_.prune(closest_point);

  if ((enforce_path_inversion_ || enforce_path_rotation_) && constraint_locale_ != 0u) {
    if (isWithinInversionTolerances(global_pose_)) {
      prunePlan(global_plan_, global_plan_.poses.begin() + constraint_locale_);
      global_plan_up_to_constraint_.set(global_plan_);
      constraint_locale_ = nav2_util::removePosesAfterFirstConstraint(
        global_plan_up_to_constraint_.path, enforce_path_inversion_, minimum_rotation_angle_);
    }
  }

  if (transformed_plan.poses.empty()) {
    throw nav2_core::InvalidPath("Resulting plan has 0 poses in it.");
  }

  return transformed_plan;
}

double FeasiblePathHandler::getRemainingPathLength()
{
  std::lock_guard<std::mutex> lock_reinit(mutex_);
  return global_plan_up_to_constraint_.remainingLength();
}

geometry_msgs::msg::PoseStamped FeasiblePathHandler::getTransformedGoal(
  const builtin_interfaces::msg::Time & stamp)
{
  auto goal = global_plan_.poses.back();
  goal.header.frame_id = global_plan_.header.frame_id;
  goal.header.stamp = stamp;
  if (goal.header.frame_id.empty()) {
    throw nav2_core::ControllerTFError("Goal pose has an empty frame_id");
  }

  std::string tf_error_details;
  const auto transformed_goal = costmap_ros_->getTransformManager()->transformStampedPose(
    costmap_ros_->getGlobalFrameID(), goal, transform_tolerance_, &tf_error_details);
  if (!transformed_goal) {
    throw nav2_core::ControllerTFError("Unable to transform goal pose into costmap frame: " +
        tf_error_details);
  }
  return *transformed_goal;
}

rcl_interfaces::msg::SetParametersResult
FeasiblePathHandler::validateParameterUpdatesCallback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  for (const auto & parameter : parameters) {
    const auto & param_type = parameter.get_type();
    const auto & param_name = parameter.get_name();
    if (param_name.find(plugin_name_ + ".") != 0) {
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
FeasiblePathHandler::updateParametersCallback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  std::lock_guard<std::mutex> lock_reinit(mutex_);
  rcl_interfaces::msg::SetParametersResult result;
  for (const auto & parameter : parameters) {
    const auto & param_type = parameter.get_type();
    const auto & param_name = parameter.get_name();
    if (param_name.find(plugin_name_ + ".") != 0) {
      continue;
    }
    if (param_type == ParameterType::PARAMETER_DOUBLE) {
      if (param_name == plugin_name_ + ".max_robot_pose_search_dist") {
        max_robot_pose_search_dist_ = parameter.as_double();
      } else if (param_name == plugin_name_ + ".inversion_xy_tolerance") {
        inversion_xy_tolerance_ = parameter.as_double();
      } else if (param_name == plugin_name_ + ".inversion_yaw_tolerance") {
        inversion_yaw_tolerance_ = parameter.as_double();
      } else if (param_name == plugin_name_ + ".prune_distance") {
        prune_distance_ = parameter.as_double();
      } else if (param_name == plugin_name_ + ".minimum_rotation_angle") {
        minimum_rotation_angle_ = parameter.as_double();
      }
    } else if (param_type == ParameterType::PARAMETER_BOOL) {
      if (param_name == plugin_name_ + ".enforce_path_inversion") {
        enforce_path_inversion_ = parameter.as_bool();
      } else if (param_name == plugin_name_ + ".enforce_path_rotation") {
        enforce_path_rotation_ = parameter.as_bool();
        if (!enforce_path_rotation_) {
          minimum_rotation_angle_ = 0.0f;
        }
      }
    }
  }
}

}  // namespace nav2_controller

PLUGINLIB_EXPORT_CLASS(nav2_controller::FeasiblePathHandler, nav2_core::PathHandler)
