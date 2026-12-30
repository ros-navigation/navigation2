// Copyright (c) 2022 Joshua Wallace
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

#include <mutex>
#include <utility>

#include "nav2_behaviors/plugins/assisted_teleop.hpp"
#include "nav2_ros_common/node_utils.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_ros_common/validate_messages.hpp"

namespace nav2_behaviors
{
AssistedTeleop::AssistedTeleop()
: TimedBehavior<AssistedTeleopAction>(),
  feedback_(std::make_shared<AssistedTeleopAction::Feedback>())
{}

void AssistedTeleop::onConfigure()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }

  // set up parameters
  projection_time_ = node->declare_or_get_parameter(
    behavior_name_ + ".projection_time", 1.0);
  simulation_time_step_ = node->declare_or_get_parameter(
    behavior_name_ + ".simulation_time_step", 0.1);
  teleop_command_timeout_ = node->declare_or_get_parameter(
    behavior_name_ + ".teleop_command_timeout", 0.25);
  std::string cmd_vel_teleop = node->declare_or_get_parameter(
    behavior_name_ + ".cmd_vel_teleop", std::string("cmd_vel_teleop"));

  vel_sub_ = std::make_unique<nav2_util::TwistSubscriber>(
    node,
    cmd_vel_teleop,
    [&](const geometry_msgs::msg::Twist::ConstSharedPtr & msg) {
      if (!nav2::validateMsg(*msg)) {
        RCLCPP_ERROR(logger_, "Received cmd_vel_teleop message is malformed. Rejecting.");
        return;
      }
      std::lock_guard<std::mutex> lock(teleop_mutex_);
      teleop_twist_.twist = *msg;
      teleop_twist_.header.stamp = clock_->now();
      received_first_command_ = true;
    }, [&](const geometry_msgs::msg::TwistStamped::ConstSharedPtr & msg) {
      if (!nav2::validateMsg(*msg)) {
        RCLCPP_ERROR(logger_, "Received cmd_vel_teleop message is malformed. Rejecting.");
        return;
      }
      std::lock_guard<std::mutex> lock(teleop_mutex_);
      teleop_twist_ = *msg;
      received_first_command_ = true;
    });

  preempt_teleop_sub_ = node->create_subscription<std_msgs::msg::Empty>(
    "preempt_teleop",
    std::bind(
      &AssistedTeleop::preemptTeleopCallback,
      this, std::placeholders::_1));
}

ResultStatus AssistedTeleop::onRun(const std::shared_ptr<const AssistedTeleopAction::Goal> command)
{
  {
    std::lock_guard<std::mutex> lock(teleop_mutex_);
    preempt_teleop_ = false;
    received_first_command_ = false;
  }
  command_time_allowance_ = command->time_allowance;
  end_time_ = this->clock_->now() + command_time_allowance_;
  return ResultStatus{Status::SUCCEEDED, AssistedTeleopActionResult::NONE, ""};
}

void AssistedTeleop::onActionCompletion(std::shared_ptr<AssistedTeleopActionResult>/*result*/)
{
  std::lock_guard<std::mutex> lock(teleop_mutex_);
  teleop_twist_ = geometry_msgs::msg::TwistStamped();
  received_first_command_ = false;
  preempt_teleop_ = false;
}

ResultStatus AssistedTeleop::onCycleUpdate()
{
  feedback_->current_teleop_duration = elapsed_time_;
  action_server_->publish_feedback(feedback_);

  rclcpp::Duration time_remaining = end_time_ - this->clock_->now();
  if (time_remaining.seconds() < 0.0 && command_time_allowance_.seconds() > 0.0) {
    std::string error_msg = "Exceeded time allowance before reaching the " + behavior_name_ +
      "goal - Exiting " + behavior_name_;
    RCLCPP_WARN_STREAM(logger_, error_msg.c_str());
    return ResultStatus{Status::FAILED, AssistedTeleopActionResult::TIMEOUT, error_msg};
  }

  auto snapshot = getTeleopSnapshot(this->clock_->now());

  // user states that teleop was successful
  if (snapshot.preempt) {
    stopRobot();
    return ResultStatus{Status::SUCCEEDED, AssistedTeleopActionResult::NONE, ""};
  }

  // teleop source stopped publishing (operator released input, node or link died)
  if (snapshot.stale) {
    std::string error_msg = "No teleop command received within teleop_command_timeout (" +
      std::to_string(teleop_command_timeout_) + " s) - Exiting " + behavior_name_;
    RCLCPP_WARN_STREAM(logger_, error_msg.c_str());
    return ResultStatus{Status::FAILED, AssistedTeleopActionResult::TELEOP_INPUT_TIMEOUT,
      error_msg};
  }

  geometry_msgs::msg::PoseStamped current_pose;
  std::string tf_error;
  if (!getLatestPose(current_pose, &tf_error)) {
    std::string error_msg = "Current robot pose is not available for " + behavior_name_ + ": " +
      tf_error;
    RCLCPP_ERROR_STREAM(logger_, error_msg.c_str());
    return ResultStatus{Status::FAILED, AssistedTeleopActionResult::TF_ERROR, error_msg};
  }

  geometry_msgs::msg::Pose projected_pose = current_pose.pose;

  auto scaled_twist = std::make_unique<geometry_msgs::msg::TwistStamped>(
    std::move(snapshot.command));
  bool fetch_data = true;
  for (double time = simulation_time_step_; time < projection_time_;
    time += simulation_time_step_)
  {
    projected_pose = projectPose(projected_pose, scaled_twist->twist, simulation_time_step_);

    if (!local_collision_checker_->isCollisionFree(projected_pose, fetch_data)) {
      if (time == simulation_time_step_) {
        RCLCPP_DEBUG_STREAM_THROTTLE(
          logger_,
          *clock_,
          1000,
          behavior_name_.c_str() << " collided on first time step, setting velocity to zero");
        scaled_twist->twist.linear.x = 0.0f;
        scaled_twist->twist.linear.y = 0.0f;
        scaled_twist->twist.angular.z = 0.0f;
        break;
      } else {
        RCLCPP_DEBUG_STREAM_THROTTLE(
          logger_,
          *clock_,
          1000,
          behavior_name_.c_str() << " collision approaching in " << time << " seconds");
        double scale_factor = time / projection_time_;
        scaled_twist->twist.linear.x *= scale_factor;
        scaled_twist->twist.linear.y *= scale_factor;
        scaled_twist->twist.angular.z *= scale_factor;
        break;
      }
    }
    fetch_data = false;
  }
  vel_pub_->publish(std::move(scaled_twist));

  return ResultStatus{Status::RUNNING, AssistedTeleopActionResult::NONE, ""};
}

geometry_msgs::msg::Pose AssistedTeleop::projectPose(
  const geometry_msgs::msg::Pose & pose,
  const geometry_msgs::msg::Twist & twist,
  double projection_time)
{
  geometry_msgs::msg::Pose projected_pose = pose;

  double theta = tf2::getYaw(pose.orientation);

  projected_pose.position.x += projection_time * (
    twist.linear.x * cos(theta) -
    twist.linear.y * sin(theta));

  projected_pose.position.y += projection_time * (
    twist.linear.x * sin(theta) +
    twist.linear.y * cos(theta));

  double new_theta = theta + projection_time * twist.angular.z;
  projected_pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(new_theta);

  return projected_pose;
}

void AssistedTeleop::preemptTeleopCallback(const std_msgs::msg::Empty::ConstSharedPtr &)
{
  std::lock_guard<std::mutex> lock(teleop_mutex_);
  preempt_teleop_ = true;
}

AssistedTeleop::TeleopSnapshot AssistedTeleop::getTeleopSnapshot(const rclcpp::Time & now) const
{
  std::lock_guard<std::mutex> lock(teleop_mutex_);
  return {teleop_twist_, preempt_teleop_, isTeleopCommandStale(now)};
}

bool AssistedTeleop::isTeleopCommandStale(const rclcpp::Time & now) const
{
  if (teleop_command_timeout_ <= 0.0 || !received_first_command_) {
    return false;
  }
  return (now - rclcpp::Time(teleop_twist_.header.stamp, now.get_clock_type())).seconds() >
         teleop_command_timeout_;
}

}  // namespace nav2_behaviors

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nav2_behaviors::AssistedTeleop, nav2_core::Behavior)
