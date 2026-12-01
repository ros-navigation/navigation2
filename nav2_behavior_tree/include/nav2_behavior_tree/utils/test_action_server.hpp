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

#ifndef NAV2_BEHAVIOR_TREE__UTILS__TEST_ACTION_SERVER_HPP_
#define NAV2_BEHAVIOR_TREE__UTILS__TEST_ACTION_SERVER_HPP_

#include <atomic>
#include <chrono>
#include <string>
#include <memory>
#include <thread>
#include <vector>

#include "rclcpp/executors.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/utilities.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

template<class ActionT>
class TestActionServer : public rclcpp::Node
{
public:
  explicit TestActionServer(
    std::string action_name,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("test_action_server", options)
  {
    using namespace std::placeholders;  // NOLINT

    this->action_server_ = rclcpp_action::create_server<ActionT>(
      this->get_node_base_interface(),
      this->get_node_clock_interface(),
      this->get_node_logging_interface(),
      this->get_node_waitables_interface(),
      action_name,
      std::bind(&TestActionServer::handle_goal, this, _1, _2),
      std::bind(&TestActionServer::handle_cancel, this, _1),
      std::bind(&TestActionServer::handle_accepted, this, _1));
  }

  std::shared_ptr<const typename ActionT::Goal> getCurrentGoal() const
  {
    return current_goal_;
  }

  void setReturnSuccess(bool return_success)
  {
    return_success_ = return_success;
  }

  bool getReturnSuccess(void)
  {
    return return_success_;
  }

  bool isGoalCancelled()
  {
    return goal_cancelled_;
  }

  /**
   * @brief Whether stop() was called, for a goal that waits for something to end it
   */
  bool isStopping() const
  {
    return stopping_;
  }

  /**
   * @brief Ask running goals to end and join their threads. Call it once the executor has
   * stopped spinning and before rclcpp::shutdown(), so no goal outlives ROS.
   */
  void stop()
  {
    stopping_ = true;
    for (auto & thread : goal_threads_) {
      thread.join();
    }
    goal_threads_.clear();
  }

  ~TestActionServer() override
  {
    stop();
  }

protected:
  virtual rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const typename ActionT::Goal> goal)
  {
    current_goal_ = goal;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  virtual rclcpp_action::CancelResponse handle_cancel(
    const typename std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>>)
  {
    goal_cancelled_ = true;
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  virtual void execute(
    const typename std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> goal_handle) = 0;

  void handle_accepted(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> goal_handle)
  {
    using namespace std::placeholders;  // NOLINT
    // this needs to return quickly to avoid blocking the executor, so spin up a new thread;
    // stop() joins it
    goal_threads_.emplace_back(std::bind(&TestActionServer::execute, this, _1), goal_handle);
  }

private:
  typename rclcpp_action::Server<ActionT>::SharedPtr action_server_;
  std::shared_ptr<const typename ActionT::Goal> current_goal_;
  bool return_success_ = true;
  bool goal_cancelled_ = false;
  std::atomic<bool> stopping_{false};
  std::vector<std::thread> goal_threads_;
};

/**
 * @brief Run a test binary's tests against a TestActionServer spun on its own executor,
 * then stop the executor and the server's goals and shut down ROS, in that order.
 * @param server The server to spin
 * @param run_tests Runs the tests and returns their result, e.g. RUN_ALL_TESTS()
 * @return run_tests()'s result
 */
template<class ServerT, class RunTestsT>
int run_tests_with_server(std::shared_ptr<ServerT> server, RunTestsT run_tests)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(server);
  std::thread spin_thread([&executor]() {
      executor.spin();
    });
  // up to Lyrical, a cancel() that comes before spin() has started is lost, so wait for it
  while (!executor.is_spinning() && rclcpp::ok()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  int result = run_tests();

  executor.cancel();
  spin_thread.join();
  server->stop();
  rclcpp::shutdown();
  return result;
}

#endif  // NAV2_BEHAVIOR_TREE__UTILS__TEST_ACTION_SERVER_HPP_
