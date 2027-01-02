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
// limitations under the License. Reserved.

#ifndef BEHAVIOR_TREE__DUMMY_ACTION_SERVER_HPP_
#define BEHAVIOR_TREE__DUMMY_ACTION_SERVER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>
#include <chrono>

#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp/node.hpp"

namespace nav2_system_tests
{

using namespace std::chrono_literals;  // NOLINT
using namespace std::chrono;  // NOLINT
using namespace std::placeholders;  // NOLINT

using Range = std::pair<unsigned int, unsigned int>;
using Ranges = std::vector<Range>;

template<class ActionT>
class DummyActionServer
{
public:
  explicit DummyActionServer(
    const rclcpp::Node::SharedPtr & node,
    std::string action_name)
  : node_(node),
    action_name_(action_name),
    goal_count_(0),
    result_(std::make_shared<typename ActionT::Result>())
  {
    action_server_ = rclcpp_action::create_server<ActionT>(
      node->get_node_base_interface(),
      node->get_node_clock_interface(),
      node->get_node_logging_interface(),
      node->get_node_waitables_interface(),
      action_name,
      std::bind(&DummyActionServer::handle_goal, this, _1, _2),
      std::bind(&DummyActionServer::handle_cancel, this, _1),
      std::bind(&DummyActionServer::handle_accepted, this, _1));
  }

  virtual ~DummyActionServer() = default;
  void setFailureRanges(const Ranges & failureRanges)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    failure_ranges_ = failureRanges;
  }

  void setRunningRanges(const Ranges & runningRanges)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    running_ranges_ = runningRanges;
  }

  void reset()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    failure_ranges_.clear();
    running_ranges_.clear();
    goal_count_ = 0;
    updateResultForSuccess(result_);
  }

  int getGoalCount() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return goal_count_;
  }

  std::shared_ptr<typename ActionT::Result> getResult(void)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::make_shared<typename ActionT::Result>(*result_);
  }

protected:
  virtual void updateResultForFailure(std::shared_ptr<typename ActionT::Result> & result)
  {
    result->error_code = ActionT::Result::UNKNOWN;
    result->error_msg = "Unknown Failure";
  }

  virtual void updateResultForSuccess(std::shared_ptr<typename ActionT::Result> & result)
  {
    result->error_code = ActionT::Result::NONE;
    result->error_msg = "";
  }

  virtual rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const typename ActionT::Goal>/*goal*/)
  {
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  virtual rclcpp_action::CancelResponse handle_cancel(
    const typename std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>>)
  {
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> goal_handle)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    goal_count_++;
    const bool fail = isInRanges(goal_count_, failure_ranges_);

    // if current goal index exists in running range, the goal finishes after 1 second
    // to simulate a long running action
    if (isInRanges(goal_count_, running_ranges_)) {
      running_timer_ = node_->create_wall_timer(
        1s, [this, goal_handle, fail](rclcpp::TimerBase & timer) {
          timer.cancel();
          std::lock_guard<std::mutex> timer_lock(mutex_);
          finishGoal(goal_handle, fail);
        });
      return;
    }

    finishGoal(goal_handle, fail);
  }

  void finishGoal(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> & goal_handle, bool fail)
  {
    if (fail) {
      updateResultForFailure(result_);
      goal_handle->abort(result_);
    } else {
      updateResultForSuccess(result_);
      goal_handle->succeed(result_);
    }
  }

  static bool isInRanges(unsigned int index, const Ranges & ranges)
  {
    for (const auto & range : ranges) {
      if (index >= range.first && index <= range.second) {
        return true;
      }
    }
    return false;
  }

protected:
  rclcpp::Node::SharedPtr node_;
  typename rclcpp_action::Server<ActionT>::SharedPtr action_server_;
  std::string action_name_;

  // contains pairs of indices which define a range for which the
  // requested action goal will return running for 1s or be aborted
  // for all other indices, the action server will return success
  Ranges failure_ranges_;
  Ranges running_ranges_;
  rclcpp::TimerBase::SharedPtr running_timer_;

  // The tests read and set these while the server thread is running
  mutable std::mutex mutex_;
  unsigned int goal_count_;
  std::shared_ptr<typename ActionT::Result> result_;
};
}  // namespace nav2_system_tests

#endif  // BEHAVIOR_TREE__DUMMY_ACTION_SERVER_HPP_
