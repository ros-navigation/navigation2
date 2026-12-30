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
#include <condition_variable>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>

#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

#include "behaviortree_cpp/bt_factory.h"

#include "nav2_behavior_tree/utils/test_action_server.hpp"
#include "nav2_behavior_tree/plugins/action/follow_path_action.hpp"

using namespace std::chrono_literals;

class FollowPathActionServer : public TestActionServer<nav2_msgs::action::FollowPath>
{
public:
  FollowPathActionServer()
  : TestActionServer("follow_path")
  {}

  void blockGoalResponse()
  {
    std::lock_guard<std::mutex> lock(goal_response_mutex_);
    goal_response_blocked_ = true;
  }

  void releaseGoalResponse()
  {
    {
      std::lock_guard<std::mutex> lock(goal_response_mutex_);
      goal_response_blocked_ = false;
    }
    goal_response_cv_.notify_all();
  }

protected:
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID & goal_id,
    std::shared_ptr<const nav2_msgs::action::FollowPath::Goal> goal) override
  {
    {
      std::unique_lock<std::mutex> lock(goal_response_mutex_);
      goal_response_cv_.wait(lock, [this]() {return !goal_response_blocked_;});
    }

    return TestActionServer<nav2_msgs::action::FollowPath>::handle_goal(goal_id, goal);
  }

  void execute(
    const typename std::shared_ptr<
      rclcpp_action::ServerGoalHandle<nav2_msgs::action::FollowPath>> goal_handle)
  override
  {
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<nav2_msgs::action::FollowPath::Result>();
    goal_handle->succeed(result);
  }

  std::condition_variable goal_response_cv_;
  std::mutex goal_response_mutex_;
  bool goal_response_blocked_{false};
};

class FollowPathActionTestFixture : public ::testing::Test
{
public:
  static void SetUpTestCase()
  {
    node_ = std::make_shared<nav2::LifecycleNode>("follow_path_action_test_fixture");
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
        return std::make_unique<nav2_behavior_tree::FollowPathAction>(
          name, "follow_path", config);
      };

    factory_->registerBuilder<nav2_behavior_tree::FollowPathAction>(
      "FollowPath", builder);
  }

  static void TearDownTestCase()
  {
    delete config_;
    config_ = nullptr;
    node_.reset();
    action_server_->stop();
    action_server_.reset();
    factory_.reset();
  }

  void TearDown() override
  {
    tree_.reset();
  }

  static std::shared_ptr<FollowPathActionServer> action_server_;

protected:
  static nav2::LifecycleNode::SharedPtr node_;
  static BT::NodeConfiguration * config_;
  static std::shared_ptr<BT::BehaviorTreeFactory> factory_;
  static std::shared_ptr<BT::Tree> tree_;
};

nav2::LifecycleNode::SharedPtr FollowPathActionTestFixture::node_ = nullptr;
std::shared_ptr<FollowPathActionServer>
FollowPathActionTestFixture::action_server_ = nullptr;
BT::NodeConfiguration * FollowPathActionTestFixture::config_ = nullptr;
std::shared_ptr<BT::BehaviorTreeFactory> FollowPathActionTestFixture::factory_ = nullptr;
std::shared_ptr<BT::Tree> FollowPathActionTestFixture::tree_ = nullptr;

TEST_F(FollowPathActionTestFixture, test_tick)
{
  // create tree
  std::string xml_txt =
    R"(
      <root BTCPP_format="4">
        <BehaviorTree ID="MainTree">
            <FollowPath path="{path}" controller_id="FollowPath"/>
        </BehaviorTree>
      </root>)";

  tree_ = std::make_shared<BT::Tree>(factory_->createTreeFromText(xml_txt, config_->blackboard));

  // set new path on blackboard
  nav_msgs::msg::Path path;
  path.poses.resize(1);
  path.poses[0].pose.position.x = 1.0;
  config_->blackboard->set("path", path);

  // tick until node succeeds
  while (tree_->rootNode()->status() != BT::NodeStatus::SUCCESS) {
    tree_->rootNode()->executeTick();
  }

  // the goal should have reached our server
  EXPECT_EQ(tree_->rootNode()->status(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tree_->rootNode()->getInput<std::string>("controller_id"), std::string("FollowPath"));
  EXPECT_EQ(action_server_->getCurrentGoal()->path.poses.size(), 1u);
  EXPECT_EQ(action_server_->getCurrentGoal()->path.poses[0].pose.position.x, 1.0);
  EXPECT_EQ(action_server_->getCurrentGoal()->controller_id, std::string("FollowPath"));

  // halt node so another goal can be sent
  tree_->haltTree();
  EXPECT_EQ(tree_->rootNode()->status(), BT::NodeStatus::IDLE);

  // set new goal
  path.poses[0].pose.position.x = -2.5;
  config_->blackboard->set("path", path);

  while (tree_->rootNode()->status() != BT::NodeStatus::SUCCESS) {
    tree_->rootNode()->executeTick();
  }

  EXPECT_EQ(tree_->rootNode()->status(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(action_server_->getCurrentGoal()->path.poses.size(), 1u);
  EXPECT_EQ(action_server_->getCurrentGoal()->path.poses[0].pose.position.x, -2.5);
}

TEST_F(FollowPathActionTestFixture, test_server_timeout)
{
  std::string xml_txt =
    R"(
      <root BTCPP_format="4">
        <BehaviorTree ID="MainTree">
            <FollowPath path="{path}" controller_id="FollowPath"
              error_code_id="{error_code}" error_msg="{error_msg}"/>
        </BehaviorTree>
      </root>)";

  nav_msgs::msg::Path path;
  path.poses.resize(1);
  config_->blackboard->set("path", path);
  action_server_->blockGoalResponse();
  tree_ = std::make_shared<BT::Tree>(factory_->createTreeFromText(xml_txt, config_->blackboard));

  auto result = BT::NodeStatus::RUNNING;
  while (result == BT::NodeStatus::RUNNING) {
    result = tree_->tickOnce();
  }

  EXPECT_EQ(result, BT::NodeStatus::FAILURE);
  EXPECT_EQ(
    config_->blackboard->get<uint16_t>("error_code"),
    nav2_msgs::action::FollowPath::Result::CONTROLLER_TIMED_OUT);
  EXPECT_EQ(
    config_->blackboard->get<std::string>("error_msg"),
    "Behavior Tree action client timed out waiting.");

  action_server_->releaseGoalResponse();
}

TEST_F(FollowPathActionTestFixture, test_error_cleared_on_new_execution)
{
  std::string xml_txt =
    R"(
      <root BTCPP_format="4">
        <BehaviorTree ID="MainTree">
            <FollowPath path="{path}" controller_id="FollowPath"
              error_code_id="{error_code}" error_msg="{error_msg}"/>
        </BehaviorTree>
      </root>)";

  nav_msgs::msg::Path path;
  path.poses.resize(1);
  config_->blackboard->set("path", path);
  // Error left over from a previous execution
  config_->blackboard->set<uint16_t>(
    "error_code", nav2_msgs::action::FollowPath::Result::FAILED_TO_MAKE_PROGRESS);
  config_->blackboard->set<std::string>("error_msg", "Failed to make progress");
  tree_ = std::make_shared<BT::Tree>(factory_->createTreeFromText(xml_txt, config_->blackboard));

  // Hold the goal response so that the node keeps running
  action_server_->blockGoalResponse();
  EXPECT_EQ(tree_->tickOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(
    config_->blackboard->get<uint16_t>("error_code"),
    nav2_msgs::action::FollowPath::Result::NONE);
  EXPECT_EQ(config_->blackboard->get<std::string>("error_msg"), "");

  action_server_->releaseGoalResponse();
  tree_->haltTree();
}

TEST(FollowPathAction, testProgressCheckerIdUpdate)
{
  auto node = std::make_shared<nav2::LifecycleNode>("test_node");
  auto factory = std::make_shared<BT::BehaviorTreeFactory>();

  auto config = new BT::NodeConfiguration();
  config->blackboard = BT::Blackboard::create();
  config->blackboard->set("node", node);
  config->blackboard->set<std::chrono::milliseconds>("server_timeout", 20ms);
  config->blackboard->set<std::chrono::milliseconds>("bt_loop_duration", 10ms);
  config->blackboard->set<std::chrono::milliseconds>("wait_for_service_timeout", 1000ms);

  BT::NodeBuilder builder = [](const std::string & name, const BT::NodeConfiguration & conf) {
      return std::make_unique<nav2_behavior_tree::FollowPathAction>(name, "follow_path", conf);
    };

  factory->registerBuilder<nav2_behavior_tree::FollowPathAction>("FollowPath", builder);

  // Create tree with progress_checker_id input
  std::string xml_txt =
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="MainTree">
        <FollowPath path="{path}" controller_id="FollowPath" progress_checker_id="{progress_checker_id}"/>
      </BehaviorTree>
    </root>)";

  auto tree = std::make_shared<BT::Tree>(factory->createTreeFromText(xml_txt, config->blackboard));

  // Set initial progress_checker_id on blackboard
  config->blackboard->set("progress_checker_id", std::string("initial_checker"));
  tree->rootNode()->executeTick();

  // Change progress_checker_id on blackboard
  config->blackboard->set("progress_checker_id", std::string("new_progress_checker"));
  auto feedback = std::make_shared<nav2_msgs::action::FollowPath::Feedback>();
  auto follow_path_node = dynamic_cast<nav2_behavior_tree::FollowPathAction *>(tree->rootNode());
  ASSERT_NE(follow_path_node, nullptr);
  follow_path_node->on_wait_for_result(feedback);
}

TEST(FollowPathAction, testGoalCheckerIdUpdate)
{
  auto node = std::make_shared<nav2::LifecycleNode>("test_node");
  auto factory = std::make_shared<BT::BehaviorTreeFactory>();

  auto config = new BT::NodeConfiguration();
  config->blackboard = BT::Blackboard::create();
  config->blackboard->set("node", node);
  config->blackboard->set<std::chrono::milliseconds>("server_timeout", 20ms);
  config->blackboard->set<std::chrono::milliseconds>("bt_loop_duration", 10ms);
  config->blackboard->set<std::chrono::milliseconds>("wait_for_service_timeout", 1000ms);

  BT::NodeBuilder builder = [](const std::string & name, const BT::NodeConfiguration & conf) {
      return std::make_unique<nav2_behavior_tree::FollowPathAction>(name, "follow_path", conf);
    };

  factory->registerBuilder<nav2_behavior_tree::FollowPathAction>("FollowPath", builder);

  std::string xml_txt =
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="MainTree">
        <FollowPath path="{path}" controller_id="FollowPath" goal_checker_id="{goal_checker_id}" progress_checker_id="{progress_checker_id}"/>
      </BehaviorTree>
    </root>)";

  auto tree = std::make_shared<BT::Tree>(factory->createTreeFromText(xml_txt, config->blackboard));

  // Set initial goal_checker_id on blackboard
  config->blackboard->set("goal_checker_id", std::string("initial_goal_checker"));
  tree->rootNode()->executeTick();

  // Change goal_checker_id on blackboard
  config->blackboard->set("goal_checker_id", std::string("new_goal_checker"));
  auto feedback = std::make_shared<nav2_msgs::action::FollowPath::Feedback>();
  auto follow_path_node = dynamic_cast<nav2_behavior_tree::FollowPathAction *>(tree->rootNode());
  ASSERT_NE(follow_path_node, nullptr);
  follow_path_node->on_wait_for_result(feedback);
}

TEST(FollowPathAction, testControllerIdUpdate)
{
  auto node = std::make_shared<nav2::LifecycleNode>("test_node");
  auto factory = std::make_shared<BT::BehaviorTreeFactory>();

  auto config = new BT::NodeConfiguration();
  config->blackboard = BT::Blackboard::create();
  config->blackboard->set("node", node);
  config->blackboard->set<std::chrono::milliseconds>("server_timeout", 20ms);
  config->blackboard->set<std::chrono::milliseconds>("bt_loop_duration", 10ms);
  config->blackboard->set<std::chrono::milliseconds>("wait_for_service_timeout", 1000ms);

  BT::NodeBuilder builder = [](const std::string & name, const BT::NodeConfiguration & conf) {
      return std::make_unique<nav2_behavior_tree::FollowPathAction>(name, "follow_path", conf);
    };

  factory->registerBuilder<nav2_behavior_tree::FollowPathAction>("FollowPath", builder);

  std::string xml_txt =
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="MainTree">
        <FollowPath path="{path}" controller_id="{controller_id}" goal_checker_id="FollowPath" progress_checker_id="{progress_checker_id}"/>
      </BehaviorTree>
    </root>)";

  auto tree = std::make_shared<BT::Tree>(factory->createTreeFromText(xml_txt, config->blackboard));

  // Set initial controller_id on blackboard
  config->blackboard->set("controller_id", std::string("initial_controller"));
  tree->rootNode()->executeTick();

  // Change controller_id on blackboard
  config->blackboard->set("controller_id", std::string("new_controller"));
  auto feedback = std::make_shared<nav2_msgs::action::FollowPath::Feedback>();
  auto follow_path_node = dynamic_cast<nav2_behavior_tree::FollowPathAction *>(tree->rootNode());
  ASSERT_NE(follow_path_node, nullptr);
  follow_path_node->on_wait_for_result(feedback);
}

TEST(FollowPathAction, testPathHandlerUpdate)
{
  auto node = std::make_shared<nav2::LifecycleNode>("test_node");
  auto factory = std::make_shared<BT::BehaviorTreeFactory>();

  auto config = new BT::NodeConfiguration();
  config->blackboard = BT::Blackboard::create();
  config->blackboard->set("node", node);
  config->blackboard->set<std::chrono::milliseconds>("server_timeout", 20ms);
  config->blackboard->set<std::chrono::milliseconds>("bt_loop_duration", 10ms);
  config->blackboard->set<std::chrono::milliseconds>("wait_for_service_timeout", 1000ms);

  BT::NodeBuilder builder = [](const std::string & name, const BT::NodeConfiguration & conf) {
      return std::make_unique<nav2_behavior_tree::FollowPathAction>(name, "follow_path", conf);
    };

  factory->registerBuilder<nav2_behavior_tree::FollowPathAction>("FollowPath", builder);

  std::string xml_txt =
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="MainTree">
        <FollowPath path="{path}" path_handler_id="{path_handler_id}" />
      </BehaviorTree>
    </root>)";

  auto tree = std::make_shared<BT::Tree>(factory->createTreeFromText(xml_txt, config->blackboard));

  // Set initial path_handler_id on blackboard
  config->blackboard->set("path_handler_id", std::string("initial_path_handler"));
  tree->rootNode()->executeTick();

  // Change path_handler_id on blackboard
  config->blackboard->set("path_handler_id", std::string("new_path_handler"));
  auto feedback = std::make_shared<nav2_msgs::action::FollowPath::Feedback>();
  auto follow_path_node = dynamic_cast<nav2_behavior_tree::FollowPathAction *>(tree->rootNode());
  ASSERT_NE(follow_path_node, nullptr);
  follow_path_node->on_wait_for_result(feedback);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);

  // initialize ROS
  rclcpp::init(argc, argv);

  // initialize action server and spin on new thread
  FollowPathActionTestFixture::action_server_ =
    std::make_shared<FollowPathActionServer>();

  std::thread server_thread([]() {
      rclcpp::spin(FollowPathActionTestFixture::action_server_);
    });

  int all_successful = RUN_ALL_TESTS();

  // shutdown ROS
  rclcpp::shutdown();
  server_thread.join();

  return all_successful;
}
