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

#include <gtest/gtest.h>
#include <chrono>
#include <memory>
#include <set>
#include <string>
#include <thread>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/quaternion.hpp"

#include "behaviortree_cpp/bt_factory.h"
#include "rclcpp/rclcpp.hpp"

#include "nav2_behavior_tree/utils/test_action_server.hpp"
#include "nav2_behavior_tree/plugins/action/navigate_to_pose_action.hpp"

class NavigateToPoseActionServer : public TestActionServer<nav2_msgs::action::NavigateToPose>
{
public:
  NavigateToPoseActionServer()
  : TestActionServer("navigate_to_pose")
  {}

protected:
  void execute(
    const typename std::shared_ptr<
      rclcpp_action::ServerGoalHandle<nav2_msgs::action::NavigateToPose>> goal_handle)
  override
  {
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<nav2_msgs::action::NavigateToPose::Result>();
    goal_handle->succeed(result);
  }
};

class NavigateToPoseActionTestFixture : public ::testing::Test
{
public:
  static void SetUpTestCase()
  {
    node_ = std::make_shared<nav2::LifecycleNode>("navigate_to_pose_action_test_fixture");
    factory_ = std::make_shared<BT::BehaviorTreeFactory>();

    config_ = new BT::NodeConfiguration();

    // Create the blackboard that will be shared by all of the nodes in the tree
    config_->blackboard = BT::Blackboard::create();
    // Put items on the blackboard
    config_->blackboard->set(
      "node",
      node_);
    config_->blackboard->set<std::chrono::milliseconds>(
      "server_timeout",
      std::chrono::milliseconds(20));
    config_->blackboard->set<std::chrono::milliseconds>(
      "bt_loop_duration",
      std::chrono::milliseconds(10));
    config_->blackboard->set<std::chrono::milliseconds>(
      "wait_for_service_timeout",
      std::chrono::milliseconds(1000));
    config_->blackboard->set("initial_pose_received", false);

    BT::NodeBuilder builder =
      [](const std::string & name, const BT::NodeConfiguration & config)
      {
        return std::make_unique<nav2_behavior_tree::NavigateToPoseAction>(
          name, "navigate_to_pose", config);
      };

    factory_->registerBuilder<nav2_behavior_tree::NavigateToPoseAction>(
      "NavigateToPose", builder);
  }

  static void TearDownTestCase()
  {
    delete config_;
    config_ = nullptr;
    node_.reset();
    action_server_.reset();
    factory_.reset();
  }

  void TearDown() override
  {
    tree_.reset();
  }

  static std::shared_ptr<NavigateToPoseActionServer> action_server_;

protected:
  static nav2::LifecycleNode::SharedPtr node_;
  static BT::NodeConfiguration * config_;
  static std::shared_ptr<BT::BehaviorTreeFactory> factory_;
  static std::shared_ptr<BT::Tree> tree_;
};

nav2::LifecycleNode::SharedPtr NavigateToPoseActionTestFixture::node_ = nullptr;
std::shared_ptr<NavigateToPoseActionServer>
NavigateToPoseActionTestFixture::action_server_ = nullptr;
BT::NodeConfiguration * NavigateToPoseActionTestFixture::config_ = nullptr;
std::shared_ptr<BT::BehaviorTreeFactory> NavigateToPoseActionTestFixture::factory_ = nullptr;
std::shared_ptr<BT::Tree> NavigateToPoseActionTestFixture::tree_ = nullptr;

TEST_F(NavigateToPoseActionTestFixture, test_tick)
{
  // create tree
  std::string xml_txt =
    R"(
      <root BTCPP_format="4">
        <BehaviorTree ID="MainTree">
            <NavigateToPose goal="{goal}" />
        </BehaviorTree>
      </root>)";

  tree_ = std::make_shared<BT::Tree>(factory_->createTreeFromText(xml_txt, config_->blackboard));

  geometry_msgs::msg::PoseStamped pose;
  pose.pose.position.x = 1.5;
  pose.pose.orientation.w = 1.0;
  config_->blackboard->set("goal", pose);

  // tick until node succeeds
  while (tree_->rootNode()->status() != BT::NodeStatus::SUCCESS) {
    tree_->rootNode()->executeTick();
  }

  // goal should have reached our server
  EXPECT_EQ(tree_->rootNode()->status(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(action_server_->getCurrentGoal()->pose, pose);

  // halt node so another goal can be sent
  tree_->haltTree();
  EXPECT_EQ(tree_->rootNode()->status(), BT::NodeStatus::IDLE);

  // set new goal
  pose.pose.position.x = -2.5;
  pose.pose.orientation.x = 1.0;
  config_->blackboard->set("goal", pose);

  while (tree_->rootNode()->status() != BT::NodeStatus::SUCCESS) {
    tree_->rootNode()->executeTick();
  }

  EXPECT_EQ(action_server_->getCurrentGoal()->pose, pose);
  EXPECT_EQ(tree_->rootNode()->status(), BT::NodeStatus::SUCCESS);
}

TEST_F(NavigateToPoseActionTestFixture, test_tick_missing_goal)
{
  // goal port remapped to a blackboard entry that was never set
  std::string xml_txt =
    R"(
      <root BTCPP_format="4">
        <BehaviorTree ID="MainTree">
            <NavigateToPose goal="{unset_goal}" error_code_id="{error_code}"
                error_msg="{error_msg}" />
        </BehaviorTree>
      </root>)";

  tree_ = std::make_shared<BT::Tree>(factory_->createTreeFromText(xml_txt, config_->blackboard));

  const auto last_goal = action_server_->getCurrentGoal();

  // no goal must be sent; the node fails right away
  EXPECT_EQ(tree_->rootNode()->executeTick(), BT::NodeStatus::FAILURE);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_EQ(action_server_->getCurrentGoal(), last_goal);
  EXPECT_EQ(
    config_->blackboard->get<uint16_t>("error_code"),
    nav2_msgs::action::NavigateToPose::Result::SEND_GOAL_FAILURE);
  EXPECT_EQ(
    config_->blackboard->get<std::string>("error_msg"),
    "NavigateToPoseAction: goal not provided");
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);

  // initialize ROS
  rclcpp::init(argc, argv);

  // initialize action server and spin on new thread
  NavigateToPoseActionTestFixture::action_server_ =
    std::make_shared<NavigateToPoseActionServer>();

  auto server = NavigateToPoseActionTestFixture::action_server_;
  rclcpp::executors::SingleThreadedExecutor server_executor;
  server_executor.add_node(server);
  std::thread server_thread([&server_executor]() {
      server_executor.spin();
    });

  // a cancel() that comes before spin() has started is lost, so wait for it to start
  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!server_executor.is_spinning()) {
    if (std::chrono::steady_clock::now() > deadline) {
      RCLCPP_ERROR(server->get_logger(), "The server's executor did not start spinning in 5 s");
      // a shut-down context also ends a spin() that has not started yet
      server_executor.cancel();
      rclcpp::shutdown();
      server_thread.join();
      return 1;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  int all_successful = RUN_ALL_TESTS();

  // stop serving requests before ROS shuts down; collect the goal threads after
  server_executor.cancel();
  server_thread.join();
  server_executor.remove_node(server);

  // shutdown ROS
  rclcpp::shutdown();
  server->join_goal_threads();
  server.reset();

  return all_successful;
}
