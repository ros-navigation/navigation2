// Copyright (c) 2025 Open Navigation LLC
// Copyright (c) 2026 Pranav Kolekar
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
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"

#include "nav2_behavior_tree/utils/test_action_server.hpp"
#include "nav2_behavior_tree/plugins/action/track_precomputed_route_action.hpp"

using Action = nav2_msgs::action::TrackPrecomputedRoute;
using namespace std::chrono_literals;  // NOLINT

class TrackPrecomputedRouteActionServer : public TestActionServer<Action>
{
public:
  TrackPrecomputedRouteActionServer()
  : TestActionServer("track_precomputed_route")
  {}

  void setFinish(bool finish)
  {
    finish_ = finish;
  }

  int getGoalCount()
  {
    return goal_count_;
  }

protected:
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const Action::Goal> goal) override
  {
    auto response = TestActionServer::handle_goal(uuid, goal);
    goal_count_++;
    return response;
  }

  void execute(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<Action>> goal_handle) override
  {
    auto feedback = std::make_shared<Action::Feedback>();
    feedback->last_node_id = 1;
    feedback->next_node_id = 2;
    feedback->current_edge_id = 3;
    feedback->path.poses.resize(4);
    feedback->rerouted = true;
    feedback->operations_triggered = {"AdjustSpeedLimit"};

    while (!finish_ && !goal_handle->is_canceling() && rclcpp::ok()) {
      goal_handle->publish_feedback(feedback);
      std::this_thread::sleep_for(10ms);
    }
    if (!rclcpp::ok()) {
      return;
    }

    auto result = std::make_shared<Action::Result>();
    result->execution_duration = rclcpp::Duration::from_seconds(0.1);
    if (goal_handle->is_canceling()) {
      goal_handle->canceled(result);
    } else if (getReturnSuccess()) {
      goal_handle->succeed(result);
    } else {
      result->error_code = Action::Result::NO_VALID_ROUTE;
      result->error_msg = "No valid route";
      goal_handle->abort(result);
    }
  }

private:
  std::atomic<bool> finish_{false};
  std::atomic<int> goal_count_{0};
};

class TrackPrecomputedRouteActionTestFixture : public ::testing::Test
{
public:
  static void SetUpTestCase()
  {
    node_ = std::make_shared<nav2::LifecycleNode>("track_precomputed_route_action_test_fixture");
    factory_ = std::make_shared<BT::BehaviorTreeFactory>();

    config_ = new BT::NodeConfiguration();

    // Create the blackboard that will be shared by all of the nodes in the tree
    config_->blackboard = BT::Blackboard::create();
    // Put items on the blackboard
    config_->blackboard->set("node", node_);
    config_->blackboard->set<std::chrono::milliseconds>("server_timeout", 100ms);
    config_->blackboard->set<std::chrono::milliseconds>("bt_loop_duration", 10ms);
    config_->blackboard->set<std::chrono::milliseconds>("wait_for_service_timeout", 1000ms);
    config_->blackboard->set("initial_pose_received", false);

    BT::NodeBuilder builder =
      [](const std::string & name, const BT::NodeConfiguration & config)
      {
        return std::make_unique<nav2_behavior_tree::TrackPrecomputedRouteAction>(
          name, "track_precomputed_route", config);
      };

    factory_->registerBuilder<nav2_behavior_tree::TrackPrecomputedRouteAction>(
      "TrackPrecomputedRoute", builder);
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

  void SetUp() override
  {
    action_server_->setFinish(false);
    action_server_->setReturnSuccess(true);

    route_ = nav2_msgs::msg::Route();
    route_.nodes.resize(2);
    route_.nodes[0].nodeid = 1;
    route_.nodes[1].nodeid = 2;
    route_.edges.resize(1);
    route_.edges[0].edgeid = 3;
    config_->blackboard->set("route", route_);

    std::string xml_txt =
      R"(
      <root BTCPP_format="4">
        <BehaviorTree ID="MainTree">
            <TrackPrecomputedRoute route="{route}" execution_duration="{execution_duration}"
              last_node_id="{last_node_id}" next_node_id="{next_node_id}"
              current_edge_id="{current_edge_id}" path="{path}" rerouted="{rerouted}"
              operations_triggered="{operations_triggered}"
              error_code_id="{error_code_id}" error_msg="{error_msg}"/>
        </BehaviorTree>
      </root>)";
    tree_ = std::make_shared<BT::Tree>(factory_->createTreeFromText(xml_txt, config_->blackboard));
  }

  void TearDown() override
  {
    action_server_->setFinish(true);
    tree_.reset();
  }

  static std::shared_ptr<TrackPrecomputedRouteActionServer> action_server_;

protected:
  bool tickUntil(std::function<bool()> condition, std::chrono::milliseconds timeout = 5s)
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      tree_->rootNode()->executeTick();
      if (condition()) {
        return true;
      }
      std::this_thread::sleep_for(5ms);
    }
    return false;
  }

  bool tickUntilStatus(BT::NodeStatus status)
  {
    return tickUntil([&]() {return tree_->rootNode()->status() == status;});
  }

  bool tickUntilFeedback()
  {
    return tickUntil([&]() {return get<uint16_t>("current_edge_id") == 3;});
  }

  template<typename T>
  T get(const std::string & key)
  {
    T value{};
    [[maybe_unused]] bool found = config_->blackboard->get<T>(key, value);
    return value;
  }

  static nav2::LifecycleNode::SharedPtr node_;
  static BT::NodeConfiguration * config_;
  static std::shared_ptr<BT::BehaviorTreeFactory> factory_;
  std::shared_ptr<BT::Tree> tree_;
  nav2_msgs::msg::Route route_;
};

nav2::LifecycleNode::SharedPtr TrackPrecomputedRouteActionTestFixture::node_ = nullptr;
std::shared_ptr<TrackPrecomputedRouteActionServer>
TrackPrecomputedRouteActionTestFixture::action_server_ = nullptr;
BT::NodeConfiguration * TrackPrecomputedRouteActionTestFixture::config_ = nullptr;
std::shared_ptr<BT::BehaviorTreeFactory> TrackPrecomputedRouteActionTestFixture::factory_ = nullptr;

TEST_F(TrackPrecomputedRouteActionTestFixture, test_tick)
{
  ASSERT_TRUE(tickUntilFeedback());
  EXPECT_EQ(action_server_->getCurrentGoal()->route, route_);
  EXPECT_EQ(get<uint16_t>("last_node_id"), 1);
  EXPECT_EQ(get<uint16_t>("next_node_id"), 2);
  EXPECT_EQ(get<nav_msgs::msg::Path>("path").poses.size(), 4u);
  EXPECT_TRUE(get<bool>("rerouted"));
  EXPECT_EQ(
    get<std::vector<std::string>>("operations_triggered"),
    std::vector<std::string>{"AdjustSpeedLimit"});

  action_server_->setFinish(true);
  ASSERT_TRUE(tickUntilStatus(BT::NodeStatus::SUCCESS));
  EXPECT_EQ(
    rclcpp::Duration(get<builtin_interfaces::msg::Duration>("execution_duration")),
    rclcpp::Duration::from_seconds(0.1));
  EXPECT_EQ(get<uint16_t>("error_code_id"), Action::Result::NONE);

  // The feedback ports are cleared once done
  EXPECT_EQ(get<uint16_t>("current_edge_id"), 0);
  EXPECT_TRUE(get<nav_msgs::msg::Path>("path").poses.empty());
  EXPECT_FALSE(get<bool>("rerouted"));
}

TEST_F(TrackPrecomputedRouteActionTestFixture, test_aborted)
{
  action_server_->setReturnSuccess(false);
  ASSERT_TRUE(tickUntilFeedback());

  action_server_->setFinish(true);
  ASSERT_TRUE(tickUntilStatus(BT::NodeStatus::FAILURE));
  EXPECT_EQ(get<uint16_t>("error_code_id"), Action::Result::NO_VALID_ROUTE);
  EXPECT_EQ(get<std::string>("error_msg"), "No valid route");
  EXPECT_EQ(get<uint16_t>("current_edge_id"), 0);
}

TEST_F(TrackPrecomputedRouteActionTestFixture, test_route_updates)
{
  const int initial_count = action_server_->getGoalCount();
  ASSERT_TRUE(tickUntilFeedback());
  EXPECT_EQ(action_server_->getGoalCount(), initial_count + 1);

  // The same route with a new stamp and cost is not a new goal
  route_.header.stamp = node_->now();
  route_.route_cost = 10.0;
  config_->blackboard->set("route", route_);
  EXPECT_FALSE(
    tickUntil([&]() {return action_server_->getGoalCount() != initial_count + 1;}, 200ms));

  // An extended route is
  route_.nodes.resize(3);
  route_.nodes[2].nodeid = 4;
  route_.edges.resize(2);
  route_.edges[1].edgeid = 5;
  config_->blackboard->set("route", route_);
  ASSERT_TRUE(tickUntil([&]() {return action_server_->getGoalCount() != initial_count + 1;}));
  EXPECT_EQ(action_server_->getCurrentGoal()->route, route_);

  // It is sent only once
  EXPECT_FALSE(
    tickUntil([&]() {return action_server_->getGoalCount() != initial_count + 2;}, 200ms));

  action_server_->setFinish(true);
  EXPECT_TRUE(tickUntilStatus(BT::NodeStatus::SUCCESS));
}

TEST_F(TrackPrecomputedRouteActionTestFixture, test_halt)
{
  ASSERT_TRUE(tickUntilFeedback());
  EXPECT_FALSE(action_server_->isGoalCancelled());

  tree_->haltTree();
  EXPECT_TRUE(action_server_->isGoalCancelled());
  EXPECT_EQ(tree_->rootNode()->status(), BT::NodeStatus::IDLE);
  EXPECT_EQ(get<uint16_t>("current_edge_id"), 0);
  EXPECT_EQ(get<uint16_t>("error_code_id"), Action::Result::NONE);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);

  // initialize ROS
  rclcpp::init(argc, argv);

  // initialize action server and spin on new thread
  TrackPrecomputedRouteActionTestFixture::action_server_ =
    std::make_shared<TrackPrecomputedRouteActionServer>();

  std::thread server_thread([]() {
      rclcpp::spin(TrackPrecomputedRouteActionTestFixture::action_server_);
    });

  int all_successful = RUN_ALL_TESTS();

  // shutdown ROS
  rclcpp::shutdown();
  server_thread.join();

  return all_successful;
}
