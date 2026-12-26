// Copyright (c) 2026 Navigation2 Contributors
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

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "nav2_behavior_tree/bt_action_server.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/action/spin.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using namespace std::chrono_literals;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using Spin = nav2_msgs::action::Spin;
using BtServer = nav2_behavior_tree::BtActionServer<NavigateToPose, nav2::LifecycleNode>;

class BtActionServerTest : public ::testing::Test
{
protected:
  void checkResult(
    const std::string & tree_id, rclcpp_action::ResultCode status,
    uint16_t error_code, const std::string & error_msg)
  {
    auto node = std::make_shared<nav2::LifecycleNode>("bt_action_server_test");
    BtServer server(
      node, "test_navigate_to_pose", {}, tree_id,
      [](NavigateToPose::Goal::ConstSharedPtr) {return true;}, []() {}, nullptr,
      [](NavigateToPose::Result::SharedPtr, nav2_behavior_tree::BtStatus &) {},
      {TEST_BT_DIRECTORY});
    ASSERT_TRUE(server.on_configure());
    ASSERT_TRUE(server.on_activate());

    // Simulate the outputs left by an aborted Spin before the tree finishes.
    auto blackboard = server.getBlackboard();
    blackboard->set("spin_error_code", Spin::Result::COLLISION_AHEAD);
    blackboard->set("spin_error_msg", std::string("Collision ahead"));

    auto client = rclcpp_action::create_client<NavigateToPose>(node, "test_navigate_to_pose");
    ASSERT_TRUE(client->wait_for_action_server(5s));
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());
    auto goal = client->async_send_goal(NavigateToPose::Goal());
    ASSERT_EQ(executor.spin_until_future_complete(goal, 5s), rclcpp::FutureReturnCode::SUCCESS);
    ASSERT_NE(goal.get(), nullptr);
    auto result = client->async_get_result(goal.get());
    ASSERT_EQ(executor.spin_until_future_complete(result, 5s), rclcpp::FutureReturnCode::SUCCESS);
    EXPECT_EQ(result.get().code, status);
    ASSERT_NE(result.get().result, nullptr);
    EXPECT_EQ(result.get().result->error_code, error_code);
    EXPECT_EQ(result.get().result->error_msg, error_msg);

    EXPECT_TRUE(server.on_deactivate());
    EXPECT_TRUE(server.on_cleanup());
  }
};

TEST_F(BtActionServerTest, SuccessIgnoresRecoveredError)
{
  checkResult("Recovered", rclcpp_action::ResultCode::SUCCEEDED, NavigateToPose::Result::NONE, "");
}

TEST_F(BtActionServerTest, FailureReportsUnrecoveredError)
{
  checkResult(
    "Unrecovered", rclcpp_action::ResultCode::ABORTED, Spin::Result::COLLISION_AHEAD,
    "Collision ahead");
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
