// Copyright (c) 2026 Dexory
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

#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "nav2_behavior_tree/bt_action_server.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/msg/behavior_tree_log.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using namespace std::chrono_literals;  // NOLINT

// Runs a BtActionServer on a tree and records what it publishes on behavior_tree_log
class BtActionServerLogTest : public ::testing::Test
{
protected:
  using Action = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Action>;
  using ResultCode = rclcpp_action::ResultCode;

  void TearDown() override
  {
    if (server_) {
      server_->on_deactivate();
    }
    executor_.cancel();
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
    if (server_) {
      server_->on_cleanup();
    }
    std::filesystem::remove(bt_file_);
  }

  // Start a server whose tree has a Sequence named "root" around the given nodes
  void startServer(const std::string & nodes)
  {
    // Unique per process, so that parallel runs do not share the file
    bt_file_ = std::filesystem::temp_directory_path() /
      ("test_bt_action_server_" + std::to_string(getpid()) + ".xml");
    std::ofstream xml(bt_file_);
    xml << R"(<root BTCPP_format="4" main_tree_to_execute="MainTree">)";
    xml << R"(<BehaviorTree ID="MainTree"><Sequence name="root">)";
    xml << nodes;
    xml << "</Sequence></BehaviorTree></root>";
    xml.close();

    server_node_ = std::make_shared<nav2::LifecycleNode>("bt_server");
    server_ = std::make_unique<nav2_behavior_tree::BtActionServer<Action, nav2::LifecycleNode>>(
      server_node_, "navigate", std::vector<std::string>{}, bt_file_.string(),
      [](Action::Goal::ConstSharedPtr) {return true;},
      []() {},
      [](Action::Goal::ConstSharedPtr) {},
      [](Action::Result::SharedPtr, nav2_behavior_tree::BtStatus &) {});
    ASSERT_TRUE(server_->on_configure());
    ASSERT_TRUE(server_->on_activate());

    client_node_ = std::make_shared<rclcpp::Node>("bt_client");
    client_ = rclcpp_action::create_client<Action>(client_node_, "navigate");
    log_sub_ = client_node_->create_subscription<nav2_msgs::msg::BehaviorTreeLog>(
      "behavior_tree_log", rclcpp::QoS(100),
      [this](nav2_msgs::msg::BehaviorTreeLog::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        events_.insert(events_.end(), msg->event_log.begin(), msg->event_log.end());
      });

    executor_.add_node(server_node_->get_node_base_interface());
    executor_.add_node(client_node_);
    spin_thread_ = std::thread([this]() {executor_.spin();});

    ASSERT_TRUE(client_->wait_for_action_server(10s));
    ASSERT_TRUE(waitFor([this]() {return log_sub_->get_publisher_count() > 0;}));
  }

  void sendGoal()
  {
    auto future = client_->async_send_goal(Action::Goal());
    ASSERT_EQ(future.wait_for(10s), std::future_status::ready);
    goal_handle_ = future.get();
    ASSERT_NE(goal_handle_, nullptr);
  }

  void expectResult(ResultCode code)
  {
    auto future = client_->async_get_result(goal_handle_);
    ASSERT_EQ(future.wait_for(10s), std::future_status::ready);
    EXPECT_EQ(future.get().code, code);
  }

  // Whether the root's transition arrives on the topic, without any other goal being sent
  bool rootTransitionLogged(const std::string & previous, const std::string & current)
  {
    return waitFor(
      [&]() {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto & event : events_) {
          if (event.node_name == "root" && event.previous_status == previous &&
          event.current_status == current)
          {
            return true;
          }
        }
        return false;
      });
  }

  static bool waitFor(const std::function<bool()> & condition)
  {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (!condition()) {
      if (std::chrono::steady_clock::now() > deadline) {
        return false;
      }
      std::this_thread::sleep_for(10ms);
    }
    return true;
  }

  std::filesystem::path bt_file_;
  nav2::LifecycleNode::SharedPtr server_node_;
  std::unique_ptr<nav2_behavior_tree::BtActionServer<Action, nav2::LifecycleNode>> server_;
  rclcpp::Node::SharedPtr client_node_;
  rclcpp_action::Client<Action>::SharedPtr client_;
  rclcpp::Subscription<nav2_msgs::msg::BehaviorTreeLog>::SharedPtr log_sub_;
  GoalHandle::SharedPtr goal_handle_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread spin_thread_;
  std::mutex mutex_;
  std::vector<nav2_msgs::msg::BehaviorTreeStatusChange> events_;
};

TEST_F(BtActionServerLogTest, logs_final_transition_on_success)
{
  ASSERT_NO_FATAL_FAILURE(startServer(R"(<Sleep msec="50"/><AlwaysSuccess/>)"));
  ASSERT_NO_FATAL_FAILURE(sendGoal());
  expectResult(ResultCode::SUCCEEDED);
  EXPECT_TRUE(rootTransitionLogged("RUNNING", "SUCCESS"));
}

TEST_F(BtActionServerLogTest, logs_final_transition_on_failure)
{
  ASSERT_NO_FATAL_FAILURE(startServer(R"(<Sleep msec="50"/><AlwaysFailure/>)"));
  ASSERT_NO_FATAL_FAILURE(sendGoal());
  expectResult(ResultCode::ABORTED);
  EXPECT_TRUE(rootTransitionLogged("RUNNING", "FAILURE"));
}

// The loop callback never runs when the tree completes on its first tick
TEST_F(BtActionServerLogTest, logs_transitions_of_single_tick_tree)
{
  ASSERT_NO_FATAL_FAILURE(startServer("<AlwaysSuccess/>"));
  ASSERT_NO_FATAL_FAILURE(sendGoal());
  expectResult(ResultCode::SUCCEEDED);
  EXPECT_TRUE(rootTransitionLogged("RUNNING", "SUCCESS"));
}

TEST_F(BtActionServerLogTest, logs_halt_on_cancel)
{
  ASSERT_NO_FATAL_FAILURE(startServer(R"(<Sleep msec="60000"/>)"));
  ASSERT_NO_FATAL_FAILURE(sendGoal());
  ASSERT_TRUE(rootTransitionLogged("IDLE", "RUNNING"));
  client_->async_cancel_goal(goal_handle_);
  expectResult(ResultCode::CANCELED);
  EXPECT_TRUE(rootTransitionLogged("RUNNING", "IDLE"));
}

// A node that throws leaves the tree without a final status, so its halt is the last transition
TEST_F(BtActionServerLogTest, logs_halt_on_exception)
{
  ASSERT_NO_FATAL_FAILURE(startServer(R"(<Sleep msec="50"/><Script code="a := missing"/>)"));
  ASSERT_NO_FATAL_FAILURE(sendGoal());
  expectResult(ResultCode::ABORTED);
  EXPECT_TRUE(rootTransitionLogged("RUNNING", "IDLE"));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
