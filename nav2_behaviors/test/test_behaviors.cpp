// Copyright (c) 2019 Intel Corporation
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

#include <algorithm>
#include <atomic>
#include <functional>
#include <string>
#include <memory>
#include <chrono>
#include <iostream>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "gtest/gtest.h"
#include "rclcpp/executors.hpp"
#include "rclcpp/future_return_code.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/utilities.hpp"

#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_behaviors/timed_behavior.hpp"
#include "nav2_msgs/action/dummy_behavior.hpp"
#include "nav2_ros_common/subscription.hpp"
#include "nav2_ros_common/tf2_factories.hpp"

using nav2_behaviors::TimedBehavior;
using nav2_behaviors::Status;
using nav2_behaviors::ResultStatus;
using BehaviorAction = nav2_msgs::action::DummyBehavior;
using ClientGoalHandle = rclcpp_action::ClientGoalHandle<BehaviorAction>;

using namespace std::chrono_literals;

// A behavior for testing the base class

class DummyBehavior : public TimedBehavior<BehaviorAction>
{
  using CostmapInfoType = nav2_core::CostmapInfoType;

public:
  DummyBehavior()
  : TimedBehavior<BehaviorAction>(),
    initialized_(false) {}

  ~DummyBehavior() = default;

  ResultStatus onRun(const std::shared_ptr<const BehaviorAction::Goal> goal) override
  {
    // A normal behavior would catch the command and initialize
    initialized_ = false;
    command_ = goal->command.data;
    start_time_ = std::chrono::system_clock::now();

    // onRun method can have various possible outcomes (success, failure, cancelled)
    // The output is defined by the tester class on the command string.
    if (command_ == "Testing success" || command_ == "Testing failure on run" ||
      command_ == "Testing command then failure" || command_ == "Testing motion" ||
      command_ == "Testing pending goal")
    {
      initialized_ = true;
      return ResultStatus{Status::SUCCEEDED, 0, ""};
    }

    return ResultStatus{Status::FAILED, 0, "failed"};
  }

  ResultStatus onCycleUpdate() override
  {
    // A normal behavior would set the robot in motion in the first call
    // and check for robot states on subsequent calls to check if the movement
    // was completed.

    cycle_started_ = true;
    if (command_ == "Testing pending goal") {
      // Keep the second goal pending until deactivation starts.
      const auto deadline = std::chrono::steady_clock::now() + 5s;
      while (action_server_->is_server_active() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(1ms);
      }
      return ResultStatus{Status::RUNNING, 0, ""};
    }

    if (command_ == "Testing command then failure" || command_ == "Testing motion") {
      auto cmd_vel = std::make_unique<geometry_msgs::msg::TwistStamped>();
      cmd_vel->twist.linear.x = 0.4;
      vel_pub_->publish(std::move(cmd_vel));
      if (command_ == "Testing command then failure") {
        return ResultStatus{Status::FAILED, 0, "failed"};
      }
    } else if (command_ != "Testing success" || !initialized_) {
      return ResultStatus{Status::FAILED, 0, "failed"};
    }

    // For testing, pretend the robot takes some fixed
    // amount of time to complete the motion.
    auto current_time = std::chrono::system_clock::now();
    auto motion_duration = 1s;

    if (current_time - start_time_ >= motion_duration) {
      // Movement was completed
      return ResultStatus{Status::SUCCEEDED, 0, ""};
    }

    return ResultStatus{Status::RUNNING, 0, ""};
  }

  /**
   * @brief Method to determine the required costmap info
   * @return costmap resources needed
   */
  CostmapInfoType getResourceInfo() override {return CostmapInfoType::LOCAL;}

  std::atomic<bool> cycle_started_{false};

private:
  bool initialized_;
  std::string command_;
  std::chrono::system_clock::time_point start_time_;
};

// Define a test class to hold the context for the tests

class BehaviorTest : public ::testing::Test
{
protected:
  BehaviorTest() = default;
  ~BehaviorTest() = default;

  void SetUp() override
  {
    node_lifecycle_ =
      std::make_shared<nav2::LifecycleNode>(
      "LifecycleBehaviorTestNode", rclcpp::NodeOptions());

    std::string local_costmap_topic = node_lifecycle_->declare_or_get_parameter(
      "local_costmap_topic", std::string("local_costmap/costmap_raw"));
    std::string local_footprint_topic = node_lifecycle_->declare_or_get_parameter(
      "local_footprint_topic", std::string("local_costmap/published_footprint"));
    std::string global_costmap_topic = node_lifecycle_->declare_or_get_parameter(
      "global_costmap_topic", std::string("global_costmap/costmap_raw"));
    std::string global_footprint_topic = node_lifecycle_->declare_or_get_parameter(
      "global_footprint_topic", std::string("global_costmap/published_footprint"));

    tf_buffer_ = nav2::create_transform_buffer(node_lifecycle_);
    tf_listener_ = nav2::create_transform_listener(*tf_buffer_, node_lifecycle_);

    std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> local_costmap_sub_ =
      std::make_shared<nav2_costmap_2d::CostmapSubscriber>(
      node_lifecycle_, global_costmap_topic);

    std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> global_costmap_sub_ =
      std::make_shared<nav2_costmap_2d::CostmapSubscriber>(
      node_lifecycle_, global_costmap_topic);

    std::shared_ptr<nav2_costmap_2d::FootprintSubscriber> local_footprint_sub_ =
      std::make_shared<nav2_costmap_2d::FootprintSubscriber>(
      node_lifecycle_, local_footprint_topic, *tf_buffer_);

    std::shared_ptr<nav2_costmap_2d::FootprintSubscriber> global_footprint_sub_ =
      std::make_shared<nav2_costmap_2d::FootprintSubscriber>(
      node_lifecycle_, global_footprint_topic, *tf_buffer_);

    std::shared_ptr<nav2_costmap_2d::CostmapTopicCollisionChecker> local_collision_checker_ =
      std::make_shared<nav2_costmap_2d::CostmapTopicCollisionChecker>(
      *local_costmap_sub_, *local_footprint_sub_,
      node_lifecycle_->get_name());

    std::shared_ptr<nav2_costmap_2d::CostmapTopicCollisionChecker> global_collision_checker_ =
      std::make_shared<nav2_costmap_2d::CostmapTopicCollisionChecker>(
      *global_costmap_sub_, *global_footprint_sub_,
      node_lifecycle_->get_name());

    behavior_ = std::make_shared<DummyBehavior>();
    behavior_->configure(
      node_lifecycle_,
      "Behavior",
      tf_buffer_,
      local_collision_checker_,
      global_collision_checker_);
    behavior_->activate();

    cmd_vel_sub_ = node_lifecycle_->create_subscription<geometry_msgs::msg::TwistStamped>(
      "cmd_vel", [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
        velocities_.push_back(msg->twist.linear.x);
      });

    client_ = rclcpp_action::create_client<BehaviorAction>(
      node_lifecycle_->get_node_base_interface(),
      node_lifecycle_->get_node_graph_interface(),
      node_lifecycle_->get_node_logging_interface(),
      node_lifecycle_->get_node_waitables_interface(), "Behavior");
    std::cout << "Setup complete." << std::endl;
  }

  void TearDown() override {}

  bool sendCommand(const std::string & command)
  {
    if (!client_->wait_for_action_server(4s)) {
      std::cout << "Server not up" << std::endl;
      return false;
    }

    auto goal = BehaviorAction::Goal();
    goal.command.data = command;
    auto future_goal = client_->async_send_goal(goal);

    if (rclcpp::spin_until_future_complete(node_lifecycle_, future_goal, 4s) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      std::cout << "failed sending goal" << std::endl;
      // failed sending the goal
      return false;
    }

    goal_handle_ = future_goal.get();

    if (!goal_handle_) {
      std::cout << "goal was rejected" << std::endl;
      // goal was rejected by the action server
      return false;
    }

    return true;
  }

  bool waitFor(const std::function<bool()> & ready, std::chrono::milliseconds timeout = 2s)
  {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node_lifecycle_->get_node_base_interface());
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!ready() && std::chrono::steady_clock::now() < deadline) {
      executor.spin_once(10ms);
    }
    return ready();
  }

  void deactivateRunningBehavior()
  {
    auto result = client_->async_get_result(goal_handle_);
    behavior_->deactivate();
    ASSERT_EQ(
      rclcpp::spin_until_future_complete(node_lifecycle_, result, 2s),
      rclcpp::FutureReturnCode::SUCCESS);
    EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  }

  Status getOutcome()
  {
    if (getResult().code == rclcpp_action::ResultCode::SUCCEEDED) {
      return Status::SUCCEEDED;
    }

    return Status::FAILED;
  }

  ClientGoalHandle::WrappedResult getResult()
  {
    std::cout << "Getting async result..." << std::endl;
    auto future_result = client_->async_get_result(goal_handle_);
    std::cout << "Waiting on future..." << std::endl;
    rclcpp::spin_until_future_complete(node_lifecycle_, future_result);
    std::cout << "future received!" << std::endl;
    return future_result.get();
  }

  nav2::LifecycleNode::SharedPtr node_lifecycle_;
  std::shared_ptr<DummyBehavior> behavior_;
  std::shared_ptr<nav2::ActionClient<BehaviorAction>> client_;
  std::shared_ptr<rclcpp_action::ClientGoalHandle<BehaviorAction>> goal_handle_;
  nav2::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_sub_;
  std::vector<double> velocities_;
  nav2::TransformBuffer::SharedPtr tf_buffer_;
  nav2::TransformListener::SharedPtr tf_listener_;
};

// Define the tests

TEST_F(BehaviorTest, testingSuccess)
{
  ASSERT_TRUE(sendCommand("Testing success"));
  EXPECT_EQ(getOutcome(), Status::SUCCEEDED);
  SUCCEED();
}

TEST_F(BehaviorTest, testingFailureOnRun)
{
  ASSERT_TRUE(sendCommand("Testing failure on run"));
  EXPECT_EQ(getOutcome(), Status::FAILED);
  SUCCEED();
}

TEST_F(BehaviorTest, testingFailureOnInit)
{
  ASSERT_TRUE(sendCommand("Testing failure on init"));
  EXPECT_EQ(getOutcome(), Status::FAILED);
  SUCCEED();
}

TEST_F(BehaviorTest, testingSequentialFailures)
{
  ASSERT_TRUE(sendCommand("Testing failure on run"));
  EXPECT_EQ(getOutcome(), Status::FAILED);
  SUCCEED();
}

TEST_F(BehaviorTest, testingFailureStopsRobot)
{
  ASSERT_TRUE(sendCommand("Testing command then failure"));
  EXPECT_EQ(getOutcome(), Status::FAILED);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_lifecycle_->get_node_base_interface());
  for (int i = 0; i < 10; ++i) {
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_GE(velocities_.size(), 2u);
  EXPECT_NE(velocities_.front(), 0.0);
  EXPECT_EQ(velocities_.back(), 0.0);
}

TEST_F(BehaviorTest, testingTotalElapsedTimeIsGratherThanZeroIfStarted)
{
  ASSERT_TRUE(sendCommand("Testing success"));
  EXPECT_GT(getResult().result->total_elapsed_time.sec, 0.0);
  SUCCEED();
}

TEST_F(BehaviorTest, testingTotalElapsedTimeIsZeroIfFailureOnInit)
{
  ASSERT_TRUE(sendCommand("Testing failure on init"));
  EXPECT_EQ(getResult().result->total_elapsed_time.sec, 0.0);
  SUCCEED();
}

TEST_F(BehaviorTest, testingTotalElapsedTimeIsZeroIfFailureOnRun)
{
  ASSERT_TRUE(sendCommand("Testing failure on run"));
  EXPECT_EQ(getResult().result->total_elapsed_time.sec, 0.0);
  SUCCEED();
}

TEST_F(BehaviorTest, testingDeactivateStopsMotion)
{
  ASSERT_TRUE(sendCommand("Testing motion"));
  const bool moving = waitFor([this] {return !velocities_.empty();});
  deactivateRunningBehavior();

  ASSERT_TRUE(moving);
  EXPECT_NE(velocities_.front(), 0.0);
  ASSERT_TRUE(waitFor([this] {return velocities_.back() == 0.0;}));
  const auto count = velocities_.size();
  EXPECT_FALSE(waitFor([this, count] {return velocities_.size() > count;}, 100ms));
  EXPECT_EQ(std::count(velocities_.begin(), velocities_.end(), 0.0), 1);
}

TEST_F(BehaviorTest, testingDeactivateWithPendingGoal)
{
  ASSERT_TRUE(sendCommand("Testing pending goal"));
  auto current = client_->async_get_result(goal_handle_);
  const bool started = waitFor([this] {return behavior_->cycle_started_.load();});
  const bool accepted = started && sendCommand("Testing success");
  behavior_->deactivate();

  ASSERT_TRUE(started);
  ASSERT_TRUE(accepted);
  auto pending = client_->async_get_result(goal_handle_);
  ASSERT_EQ(
    rclcpp::spin_until_future_complete(node_lifecycle_, current, 2s),
    rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_EQ(
    rclcpp::spin_until_future_complete(node_lifecycle_, pending, 2s),
    rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_EQ(current.get().code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_EQ(pending.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_GT(rclcpp::Duration(current.get().result->total_elapsed_time).nanoseconds(), 0);
  EXPECT_EQ(rclcpp::Duration(pending.get().result->total_elapsed_time).nanoseconds(), 0);
}

TEST_F(BehaviorTest, testingDeactivateWhileIdle)
{
  ASSERT_TRUE(waitFor([this] {return cmd_vel_sub_->get_publisher_count() > 0;}));
  behavior_->deactivate();
  EXPECT_FALSE(waitFor([this] {return !velocities_.empty();}, 100ms));
}

TEST_F(BehaviorTest, testingDeactivateWithoutMotion)
{
  ASSERT_TRUE(waitFor([this] {return cmd_vel_sub_->get_publisher_count() > 0;}));
  ASSERT_TRUE(sendCommand("Testing success"));
  EXPECT_TRUE(waitFor([this] {return behavior_->cycle_started_.load();}));
  deactivateRunningBehavior();
  ASSERT_TRUE(waitFor([this] {return !velocities_.empty();}, 100ms));
  EXPECT_EQ(velocities_.back(), 0.0);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);

  // initialize ROS
  rclcpp::init(argc, argv);

  bool all_successful = RUN_ALL_TESTS();

  // shutdown ROS
  rclcpp::shutdown();

  return all_successful;
}
