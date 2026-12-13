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
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "nav2_msgs/msg/route.hpp"
#include "rclcpp/rclcpp.hpp"

#include "nav2_behavior_tree/plugins/condition/is_route_changed_condition.hpp"

class IsRouteChangedConditionTestFixture : public ::testing::Test
{
public:
  void SetUp() override
  {
    factory_.registerNodeType<nav2_behavior_tree::IsRouteChangedCondition>("IsRouteChanged");
    blackboard_ = BT::Blackboard::create();
    const std::string xml_txt =
      R"(
        <root BTCPP_format="4">
          <BehaviorTree ID="MainTree">
            <IsRouteChanged route="{route}" followed_route="{followed_route}"/>
          </BehaviorTree>
        </root>)";
    tree_ = std::make_unique<BT::Tree>(factory_.createTreeFromText(xml_txt, blackboard_));
  }

protected:
  // Route through the given node IDs, with each edge ID made from its two node IDs
  static nav2_msgs::msg::Route makeRoute(const std::vector<uint16_t> & node_ids)
  {
    nav2_msgs::msg::Route route;
    for (size_t i = 0; i < node_ids.size(); ++i) {
      nav2_msgs::msg::RouteNode node;
      node.nodeid = node_ids[i];
      route.nodes.push_back(node);
      if (i > 0) {
        nav2_msgs::msg::RouteEdge edge;
        edge.edgeid = static_cast<uint16_t>(100 * node_ids[i - 1] + node_ids[i]);
        route.edges.push_back(edge);
      }
    }
    return route;
  }

  BT::NodeStatus check(
    const nav2_msgs::msg::Route & route,
    const nav2_msgs::msg::Route & followed_route)
  {
    blackboard_->set("route", route);
    blackboard_->set("followed_route", followed_route);
    return tree_->rootNode()->executeTick();
  }

  BT::BehaviorTreeFactory factory_;
  BT::Blackboard::Ptr blackboard_;
  std::unique_ptr<BT::Tree> tree_;
};

TEST_F(IsRouteChangedConditionTestFixture, test_same_route)
{
  const auto route = makeRoute({1, 2, 3, 4});
  EXPECT_EQ(check(route, route), BT::NodeStatus::FAILURE);
}

TEST_F(IsRouteChangedConditionTestFixture, test_route_recomputed_from_reached_node)
{
  // Recomputed from node 2 or node 4 with the same edges ahead
  EXPECT_EQ(check(makeRoute({2, 3, 4}), makeRoute({1, 2, 3, 4})), BT::NodeStatus::FAILURE);
  EXPECT_EQ(check(makeRoute({4}), makeRoute({1, 2, 3, 4})), BT::NodeStatus::FAILURE);
}

TEST_F(IsRouteChangedConditionTestFixture, test_rerouted)
{
  // Turns off at node 2 and joins the old route again at node 4
  EXPECT_EQ(check(makeRoute({2, 5, 4}), makeRoute({1, 2, 3, 4})), BT::NodeStatus::SUCCESS);
  // Same edges ahead but a different goal
  EXPECT_EQ(check(makeRoute({2, 3}), makeRoute({1, 2, 3, 4})), BT::NodeStatus::SUCCESS);
  // Starts before the followed route
  EXPECT_EQ(check(makeRoute({0, 1, 2, 3, 4}), makeRoute({1, 2, 3, 4})), BT::NodeStatus::SUCCESS);
}

TEST_F(IsRouteChangedConditionTestFixture, test_empty_route_is_not_changed)
{
  EXPECT_EQ(check(nav2_msgs::msg::Route(), makeRoute({1, 2})), BT::NodeStatus::FAILURE);
}

TEST_F(IsRouteChangedConditionTestFixture, test_missing_input_fails)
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
