// Copyright (c) 2026 AnandOmmi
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

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <thread>

#include "gtest/gtest.h"
#include "lifecycle_msgs/msg/state.hpp"
#include "nav2_msgs/action/follow_gps_waypoints.hpp"
#include "nav2_msgs/action/follow_waypoints.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_waypoint_follower/waypoint_follower.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "robot_localization/srv/from_ll.hpp"

using namespace std::chrono_literals;  // NOLINT

using FollowWaypoints = nav2_msgs::action::FollowWaypoints;
using FollowGPSWaypoints = nav2_msgs::action::FollowGPSWaypoints;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using FromLL = robot_localization::srv::FromLL;

class GoalIndexTest : public ::testing::Test
{
protected:
  using NavGoalHandle = rclcpp_action::ServerGoalHandle<NavigateToPose>;

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("goal_index_test");

    // Fake navigator: succeeds right away, or runs until canceled if hold_goals_ is set
    nav_server_ = rclcpp_action::create_server<NavigateToPose>(
      node_, "navigate_to_pose",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateToPose::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<NavGoalHandle>) {
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<NavGoalHandle> handle) {
        nav_goals_received_++;
        if (hold_goals_) {
          held_goal_ = handle;
        } else {
          handle->succeed(std::make_shared<NavigateToPose::Result>());
        }
      });
    cancel_timer_ = node_->create_wall_timer(
      10ms, [this]() {
        if (held_goal_ && held_goal_->is_canceling()) {
          held_goal_->canceled(std::make_shared<NavigateToPose::Result>());
          held_goal_.reset();
          nav_goal_canceled_ = true;
        }
      });

    from_ll_server_ = node_->create_service<FromLL>(
      "/fromLL",
      [](const FromLL::Request::SharedPtr, FromLL::Response::SharedPtr) {});

    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("bond_heartbeat_period", 0.0)});
    follower_ = std::make_shared<nav2_waypoint_follower::WaypointFollower>(options);
    ASSERT_EQ(
      follower_->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(
      follower_->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

    executor_.add_node(node_);
    executor_.add_node(follower_->get_node_base_interface());
    spin_thread_ = std::thread([this]() {executor_.spin();});
  }

  void TearDown() override
  {
    if (spin_thread_.joinable()) {
      // Wait for the executor to start, otherwise the cancel request is lost
      waitFor([this]() {return executor_.is_spinning();});
      executor_.cancel();
      spin_thread_.join();
    }
    follower_->deactivate();
    follower_->cleanup();
  }

  static bool waitFor(const std::function<bool()> & condition)
  {
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (!condition()) {
      if (std::chrono::steady_clock::now() > deadline) {
        return false;
      }
      std::this_thread::sleep_for(10ms);
    }
    return true;
  }

  template<typename ActionT>
  typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult sendGoal(
    const typename rclcpp_action::Client<ActionT>::SharedPtr & client,
    const typename ActionT::Goal & goal)
  {
    typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult wrapped_result{};
    wrapped_result.code = rclcpp_action::ResultCode::UNKNOWN;

    if (!client->wait_for_action_server(10s)) {
      ADD_FAILURE() << "Action server is not available";
      return wrapped_result;
    }
    auto handle_future = client->async_send_goal(goal);
    if (handle_future.wait_for(10s) != std::future_status::ready || !handle_future.get()) {
      ADD_FAILURE() << "Goal was not accepted";
      return wrapped_result;
    }
    auto result_future = client->async_get_result(handle_future.get());
    if (result_future.wait_for(10s) != std::future_status::ready) {
      ADD_FAILURE() << "No result received";
      return wrapped_result;
    }
    return result_future.get();
  }

  static FollowWaypoints::Goal makeGoal(uint32_t goal_index)
  {
    FollowWaypoints::Goal goal;
    goal.goal_index = goal_index;
    goal.poses.resize(1);
    goal.poses[0].header.frame_id = "map";
    goal.poses[0].pose.orientation.w = 1.0;
    return goal;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Server<NavigateToPose>::SharedPtr nav_server_;
  rclcpp::Service<FromLL>::SharedPtr from_ll_server_;
  rclcpp::TimerBase::SharedPtr cancel_timer_;
  std::shared_ptr<NavGoalHandle> held_goal_;
  std::shared_ptr<nav2_waypoint_follower::WaypointFollower> follower_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread spin_thread_;
  std::atomic<bool> hold_goals_{false};
  std::atomic<bool> nav_goal_canceled_{false};
  std::atomic<int> nav_goals_received_{0};
};

TEST_F(GoalIndexTest, OutOfRangeIndexIsAborted)
{
  auto client = rclcpp_action::create_client<FollowWaypoints>(node_, "follow_waypoints");

  for (const uint32_t goal_index : {1u, 1000000u}) {
    const auto result = sendGoal<FollowWaypoints>(client, makeGoal(goal_index));
    ASSERT_EQ(result.code, rclcpp_action::ResultCode::ABORTED);
    EXPECT_EQ(result.result->error_code, FollowWaypoints::Result::NO_VALID_WAYPOINTS);
    EXPECT_FALSE(result.result->error_msg.empty());
  }
  EXPECT_EQ(nav_goals_received_, 0);

  // The server must still handle a valid goal afterwards
  const auto result = sendGoal<FollowWaypoints>(client, makeGoal(0));
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(nav_goals_received_, 1);
}

TEST_F(GoalIndexTest, OutOfRangeIndexInPreemptingGoalIsAborted)
{
  auto client = rclcpp_action::create_client<FollowWaypoints>(node_, "follow_waypoints");
  ASSERT_TRUE(client->wait_for_action_server(10s));

  hold_goals_ = true;
  client->async_send_goal(makeGoal(0));
  ASSERT_TRUE(waitFor([this]() {return nav_goals_received_ == 1;}));

  const auto result = sendGoal<FollowWaypoints>(client, makeGoal(1000000));
  ASSERT_EQ(result.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.result->error_code, FollowWaypoints::Result::NO_VALID_WAYPOINTS);

  // The robot must not keep driving to the waypoint of the preempted goal
  EXPECT_TRUE(waitFor([this]() {return nav_goal_canceled_.load();}));
  EXPECT_EQ(nav_goals_received_, 1);

  // The server must still handle a valid goal afterwards
  hold_goals_ = false;
  EXPECT_EQ(
    sendGoal<FollowWaypoints>(client, makeGoal(0)).code,
    rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(GoalIndexTest, OutOfRangeIndexInGPSGoalIsAborted)
{
  auto client = rclcpp_action::create_client<FollowGPSWaypoints>(node_, "follow_gps_waypoints");

  FollowGPSWaypoints::Goal goal;
  goal.goal_index = 1000000;
  goal.gps_poses.resize(1);

  const auto result = sendGoal<FollowGPSWaypoints>(client, goal);
  ASSERT_EQ(result.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.result->error_code, FollowGPSWaypoints::Result::NO_WAYPOINTS_GIVEN);
  EXPECT_EQ(nav_goals_received_, 0);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);

  rclcpp::init(0, nullptr);

  int result = RUN_ALL_TESTS();

  rclcpp::shutdown();

  return result;
}
