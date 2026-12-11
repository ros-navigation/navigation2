// Copyright (c) 2018 Intel Corporation
// Copyright (c) 2020 Sarthak Mittal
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

#include <chrono>
#include <string>
#include <memory>
#include <cmath>

#include "nav2_ros_common/transform_manager.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

#include "behaviortree_cpp/decorator_node.h"

#include "nav2_behavior_tree/plugins/decorator/distance_controller.hpp"

namespace nav2_behavior_tree
{

DistanceController::DistanceController(
  const std::string & name,
  const BT::NodeConfiguration & conf)
: BT::DecoratorNode(name, conf),
  distance_(1.0),
  first_time_(false)
{
  node_ = config().blackboard->get<nav2::LifecycleNode::SharedPtr>("node");
  transform_manager_ =
    config().blackboard->get<nav2::TransformManager::SharedPtr>("transform_manager");
  transform_staleness_threshold_ = node_->declare_or_get_parameter(
    "transform_staleness_threshold", 0.0);

  global_frame_ = BT::deconflictPortAndParamFrame<std::string>(
    node_, "global_frame", this);
  robot_base_frame_ = BT::deconflictPortAndParamFrame<std::string>(
    node_, "robot_base_frame", this);
}

void DistanceController::initialize()
{
  getInput("distance", distance_);
}

inline BT::NodeStatus DistanceController::tick()
{
  if (!BT::isStatusActive(status())) {
    initialize();

    // Reset the starting position since we're starting a new iteration of
    // the distance controller (moving from IDLE to RUNNING)
    std::string tf_error_details;
    const auto start_pose_result = transform_manager_->getLatestPose(
      global_frame_, robot_base_frame_, transform_staleness_threshold_, &tf_error_details);
    if (!start_pose_result) {
      RCLCPP_DEBUG(node_->get_logger(), "Current robot pose is not available: %s",
          tf_error_details.c_str());
      return BT::NodeStatus::FAILURE;
    }
    start_pose_ = *start_pose_result;
    first_time_ = true;
  }

  setStatus(BT::NodeStatus::RUNNING);

  // Determine distance travelled since we've started this iteration

  std::string current_pose_error;
  const auto current_pose = transform_manager_->getLatestPose(
    global_frame_, robot_base_frame_, transform_staleness_threshold_, &current_pose_error);
  if (!current_pose) {
    RCLCPP_DEBUG(node_->get_logger(), "Current robot pose is not available: %s",
        current_pose_error.c_str());
    return BT::NodeStatus::FAILURE;
  }

  // Get euclidean distance
  auto travelled = nav2_util::geometry_utils::euclidean_distance(
    start_pose_.pose, current_pose->pose);

  // The child gets ticked the first time through and every time the threshold
  // distance is crossed. In addition, once the child begins to run, it is
  // ticked each time 'til completion
  if (first_time_ || (child_node_->status() == BT::NodeStatus::RUNNING) ||
    travelled >= distance_)
  {
    first_time_ = false;
    const BT::NodeStatus child_state = child_node_->executeTick();

    switch (child_state) {
      case BT::NodeStatus::SKIPPED:
      case BT::NodeStatus::RUNNING:
        return child_state;
      case BT::NodeStatus::SUCCESS: {
          std::string tf_error_details;
          const auto start_pose_result = transform_manager_->getLatestPose(
            global_frame_, robot_base_frame_, transform_staleness_threshold_,
            &tf_error_details);
          if (!start_pose_result) {
            RCLCPP_DEBUG(node_->get_logger(), "Current robot pose is not available: %s",
              tf_error_details.c_str());
            return BT::NodeStatus::FAILURE;
          }
          start_pose_ = *start_pose_result;
          return BT::NodeStatus::SUCCESS;
        }
      case BT::NodeStatus::FAILURE:
      default:
        return BT::NodeStatus::FAILURE;
    }
  }

  return status();
}

}  // namespace nav2_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<nav2_behavior_tree::DistanceController>("DistanceController");
}
