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
#include <memory>
#include <string>

#include "behaviortree_cpp/bt_factory.h"

#include "nav2_behavior_tree/utils/test_action_server.hpp"
#include "nav2_behavior_tree/plugins/action/track_precomputed_route_cancel_node.hpp"

class CancelTrackPrecomputedRouteServer
  : public TestActionServer<nav2_msgs::action::TrackPrecomputedRoute>
{
public:
  CancelTrackPrecomputedRouteServer()
  : TestActionServer("track_precomputed_route")
  {}

protected:
  void execute(
    const typename std::shared_ptr<
      rclcpp_action::ServerGoalHandle<nav2_msgs::action::TrackPrecomputedRoute>>
    goal_handle)
  {
    while (!goal_handle->is_canceling()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
  }
};

class CancelTrackPrecomputedRouteActionTestFixture : public ::testing::Test
{
public:
  static void SetUpTestCase()
  {
    node_ =
      std::make_shared<nav2::LifecycleNode>("cancel_track_precomputed_route_action_test_fixture");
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
    client_ = rclcpp_action::create_client<nav2_msgs::action::TrackPrecomputedRoute>(
      node_, "track_precomputed_route");

    BT::NodeBuilder builder =
      [](const std::string & name, const BT::NodeConfiguration & config)
      {
        return std::make_unique<nav2_behavior_tree::TrackPrecomputedRouteCancel>(
          name, "track_precomputed_route", config);
      };

    factory_->registerBuilder<nav2_behavior_tree::TrackPrecomputedRouteCancel>(
      "CancelTrackPrecomputedRoute", builder);
  }

  static void TearDownTestCase()
  {
    delete config_;
    config_ = nullptr;
    node_.reset();
    action_server_->stop();
    action_server_.reset();
    client_.reset();
    factory_.reset();
  }

  void TearDown() override
  {
    tree_.reset();
  }

  static std::shared_ptr<CancelTrackPrecomputedRouteServer> action_server_;
  static std::shared_ptr<nav2::ActionClient<nav2_msgs::action::TrackPrecomputedRoute>> client_;

protected:
  static nav2::LifecycleNode::SharedPtr node_;
  static BT::NodeConfiguration * config_;
  static std::shared_ptr<BT::BehaviorTreeFactory> factory_;
  static std::shared_ptr<BT::Tree> tree_;
};

nav2::LifecycleNode::SharedPtr CancelTrackPrecomputedRouteActionTestFixture::node_ = nullptr;
std::shared_ptr<CancelTrackPrecomputedRouteServer>
CancelTrackPrecomputedRouteActionTestFixture::action_server_ = nullptr;
std::shared_ptr<nav2::ActionClient<nav2_msgs::action::TrackPrecomputedRoute>>
CancelTrackPrecomputedRouteActionTestFixture::client_ = nullptr;

BT::NodeConfiguration * CancelTrackPrecomputedRouteActionTestFixture::config_ = nullptr;
std::shared_ptr<BT::BehaviorTreeFactory>
CancelTrackPrecomputedRouteActionTestFixture::factory_ = nullptr;
std::shared_ptr<BT::Tree> CancelTrackPrecomputedRouteActionTestFixture::tree_ = nullptr;

TEST_F(CancelTrackPrecomputedRouteActionTestFixture, test_ports)
{
  std::string xml_txt =
    R"(
      <root BTCPP_format="4">
        <BehaviorTree ID="MainTree">
             <CancelTrackPrecomputedRoute name="TrackPrecomputedRouteCancel"/>
        </BehaviorTree>
      </root>)";

  tree_ = std::make_shared<BT::Tree>(factory_->createTreeFromText(xml_txt, config_->blackboard));
  auto send_goal_options = nav2::ActionClient<
    nav2_msgs::action::TrackPrecomputedRoute>::SendGoalOptions();

  auto goal_msg = nav2_msgs::action::TrackPrecomputedRoute::Goal();

  client_->wait_for_action_server();
  client_->async_send_goal(goal_msg, send_goal_options);

  // Adding a sleep so that the goal is indeed older than 10ms as described in our abstract class
  std::this_thread::sleep_for(std::chrono::milliseconds(15));

  // Executing tick
  tree_->rootNode()->executeTick();

  // BT node should return success, once when the goal is cancelled
  EXPECT_EQ(tree_->rootNode()->status(), BT::NodeStatus::SUCCESS);

  // Adding another test case to check if the goal is in fact cancelling
  EXPECT_EQ(action_server_->isGoalCancelled(), true);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);

  // initialize ROS
  rclcpp::init(argc, argv);

  // initialize action server and spin on new thread
  CancelTrackPrecomputedRouteActionTestFixture::action_server_ =
    std::make_shared<CancelTrackPrecomputedRouteServer>();
  std::thread server_thread([]() {
      rclcpp::spin(CancelTrackPrecomputedRouteActionTestFixture::action_server_);
    });

  int all_successful = RUN_ALL_TESTS();

  // shutdown ROS
  rclcpp::shutdown();
  server_thread.join();

  return all_successful;
}
