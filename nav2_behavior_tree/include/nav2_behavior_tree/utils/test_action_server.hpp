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

#include <chrono>
#include <condition_variable>
#include <exception>
#include <string>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "rclcpp/node.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

// Must be owned by a std::shared_ptr: handle_accepted() calls shared_from_this().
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
    // this needs to return quickly to avoid blocking the executor, so spin up a new thread.
    // The thread holds the server, so a test that drops its pointer cannot destroy the
    // server under a goal still executing; join_goal_threads() collects it.
    auto self = std::static_pointer_cast<TestActionServer>(this->shared_from_this());
    auto context = this->get_node_base_interface()->get_context();
    std::lock_guard<std::mutex> lock(goal_threads_mutex_);
    ++running_goals_;
    goal_threads_.emplace_back([self, handle = goal_handle, context]() mutable {
        try {
          self->execute(handle);
        } catch (const std::exception &) {
          // A goal still running when the test shuts ROS down cannot report on
          // the dead context (an RCLError, or a runtime_error as the server no
          // longer finds the goal); that is teardown, not a failure.
          if (context->is_valid()) {
            throw;
          }
        }
        // End a goal that has not ended here, where an error from the dead
        // context can be caught: up to Kilted, one thrown in ~ServerGoalHandle
        // escapes the destructor (std::terminate).
        try {
          if (handle->is_canceling()) {
            handle->canceled(std::make_shared<typename ActionT::Result>());
          } else if (handle->is_active()) {
            handle->abort(std::make_shared<typename ActionT::Result>());
          }
        } catch (const std::exception &) {
          if (context->is_valid()) {
            throw;
          }
        }
        handle.reset();
        {
          std::lock_guard<std::mutex> goal_lock(self->goal_threads_mutex_);
          --self->running_goals_;
        }
        self->goal_threads_cv_.notify_all();
      });
  }

public:
  /**
   * @brief Wait for the goals' execute threads, after rclcpp::shutdown() and before
   * the server is dropped. A goal that never ends is detached after the timeout,
   * still holding the server, rather than hanging the test.
   * @param timeout How long to wait for the goals to end
   */
  void join_goal_threads(std::chrono::seconds timeout = std::chrono::seconds(5))
  {
    std::vector<std::thread> threads;
    bool all_done = false;
    {
      std::unique_lock<std::mutex> lock(goal_threads_mutex_);
      all_done = goal_threads_cv_.wait_for(lock, timeout, [this]() {return running_goals_ == 0;});
      threads.swap(goal_threads_);
    }
    for (auto & thread : threads) {
      if (all_done) {
        thread.join();
      } else {
        thread.detach();
      }
    }
    if (!all_done) {
      // Logging still works after rclcpp::shutdown(), on the console.
      RCLCPP_WARN(this->get_logger(), "Goal threads still running after the timeout, detached");
    }
  }

  /**
   * @brief Join any goal threads join_goal_threads() did not collect. Only reached
   * once every goal thread let go of the server; the last one may be running this
   * destructor itself.
   */
  ~TestActionServer() override
  {
    for (auto & thread : goal_threads_) {
      if (thread.get_id() == std::this_thread::get_id()) {
        thread.detach();
      } else if (thread.joinable()) {
        thread.join();
      }
    }
  }

private:
  typename rclcpp_action::Server<ActionT>::SharedPtr action_server_;
  std::shared_ptr<const typename ActionT::Goal> current_goal_;
  bool return_success_ = true;
  bool goal_cancelled_ = false;
  std::mutex goal_threads_mutex_;
  std::condition_variable goal_threads_cv_;
  std::vector<std::thread> goal_threads_;
  size_t running_goals_ = 0;
};

/**
 * @brief Run a test binary's tests against a TestActionServer spun on its own executor,
 * stop the executor before rclcpp::shutdown() and join the server's goal threads after.
 * @param server The server to spin, owned by a std::shared_ptr
 * @param run_tests Runs the tests and returns their result, e.g. RUN_ALL_TESTS()
 * @return run_tests()'s result, or 1 if the server's executor never started spinning
 */
template<class ServerT, class RunTestsT>
int run_tests_with_server(std::shared_ptr<ServerT> server, RunTestsT run_tests)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(server);
  std::thread spin_thread([&executor]() {
      executor.spin();
    });

  // a cancel() that comes before spin() has started is lost, so wait for it to start
  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!executor.is_spinning() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  bool spinning = executor.is_spinning();
  int result = 1;
  if (spinning) {
    result = run_tests();
  } else {
    RCLCPP_ERROR(server->get_logger(), "The server's executor did not start spinning in 5 s");
  }

  executor.cancel();
  if (spinning) {
    spin_thread.join();
    rclcpp::shutdown();
  } else {
    // a shut-down context also ends a spin() that has not started yet
    rclcpp::shutdown();
    spin_thread.join();
  }
  server->join_goal_threads();
  return result;
}

#endif  // NAV2_BEHAVIOR_TREE__UTILS__TEST_ACTION_SERVER_HPP_
