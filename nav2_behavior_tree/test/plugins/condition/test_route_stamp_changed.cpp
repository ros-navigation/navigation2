// Copyright (c) 2026 Hello Robot Inc. (Ola Ghattas)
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
#include "builtin_interfaces/msg/time.hpp"
#include "nav2_msgs/msg/route.hpp"
#include "rclcpp/rclcpp.hpp"

#include "nav2_behavior_tree/plugins/condition/route_stamp_changed_condition.hpp"

class RouteStampChangedTestFixture : public ::testing::Test
{
public:
  void SetUp() override
  {
    factory_.registerNodeType<nav2_behavior_tree::RouteStampChanged>("RouteStampChanged");
    blackboard_ = BT::Blackboard::create();
    const std::string xml_txt =
      R"(
        <root BTCPP_format="4">
          <BehaviorTree ID="MainTree">
            <RouteStampChanged route="{route}" route_stamp="{route_stamp}"/>
          </BehaviorTree>
        </root>)";
    tree_ = std::make_unique<BT::Tree>(factory_.createTreeFromText(xml_txt, blackboard_));
  }

protected:
  BT::NodeStatus check(int32_t route_sec, int32_t followed_sec)
  {
    nav2_msgs::msg::Route route;
    route.header.stamp.sec = route_sec;
    blackboard_->set("route", route);
    builtin_interfaces::msg::Time followed;
    followed.sec = followed_sec;
    blackboard_->set("route_stamp", followed);
    return tree_->rootNode()->executeTick();
  }

  BT::BehaviorTreeFactory factory_;
  BT::Blackboard::Ptr blackboard_;
  std::unique_ptr<BT::Tree> tree_;
};

TEST_F(RouteStampChangedTestFixture, test_same_route)
{
  EXPECT_EQ(check(1, 1), BT::NodeStatus::FAILURE);
  EXPECT_EQ(check(1, 1), BT::NodeStatus::FAILURE);
}

TEST_F(RouteStampChangedTestFixture, test_rerouted)
{
  EXPECT_EQ(check(1, 1), BT::NodeStatus::FAILURE);
  // Rerouted while still following the old route
  EXPECT_EQ(check(2, 1), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(check(2, 1), BT::NodeStatus::SUCCESS);
  // Following the new route
  EXPECT_EQ(check(2, 2), BT::NodeStatus::FAILURE);
}

TEST_F(RouteStampChangedTestFixture, test_missing_input_fails)
{
  EXPECT_EQ(tree_->rootNode()->executeTick(), BT::NodeStatus::FAILURE);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int all_successful = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return all_successful;
}
