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
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "nav_msgs/msg/path.hpp"
#include "nav2_msgs/msg/route.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "nav2_behavior_tree/plugins/action/route_to_path_action.hpp"

class RouteToPathTestFixture : public ::testing::Test
{
public:
  static void SetUpTestCase()
  {
    node_ = std::make_shared<nav2::LifecycleNode>("route_to_path_test_fixture");
    factory_ = std::make_shared<BT::BehaviorTreeFactory>();
    factory_->registerNodeType<nav2_behavior_tree::RouteToPath>("RouteToPath");
  }

  static void TearDownTestCase()
  {
    node_.reset();
    factory_.reset();
  }

  void SetUp() override
  {
    blackboard_ = BT::Blackboard::create();
    blackboard_->set("node", node_);
    useDensity("0.1");
  }

  void TearDown() override
  {
    tree_.reset();
  }

protected:
  BT::NodeStatus tick()
  {
    return tree_->rootNode()->executeTick();
  }

  void useDensity(const std::string & density)
  {
    std::string xml_txt =
      R"(
        <root BTCPP_format="4">
          <BehaviorTree ID="MainTree">
            <RouteToPath route="{route}" path_density="DENSITY" path="{path}"/>
          </BehaviorTree>
        </root>)";
    const std::string placeholder = "DENSITY";
    xml_txt.replace(xml_txt.find(placeholder), placeholder.size(), density);
    tree_ = std::make_shared<BT::Tree>(factory_->createTreeFromText(xml_txt, blackboard_));
  }

  // Route through the given points, with an edge between each pair of consecutive points
  static nav2_msgs::msg::Route makeRoute(const std::vector<std::pair<double, double>> & points)
  {
    nav2_msgs::msg::Route route;
    route.header.frame_id = "map";
    for (const auto & point : points) {
      nav2_msgs::msg::RouteNode node;
      node.position.x = point.first;
      node.position.y = point.second;
      if (!route.nodes.empty()) {
        nav2_msgs::msg::RouteEdge edge;
        edge.start = route.nodes.back().position;
        edge.end = node.position;
        route.edges.push_back(edge);
      }
      route.nodes.push_back(node);
    }
    return route;
  }

  nav_msgs::msg::Path path() const
  {
    return blackboard_->get<nav_msgs::msg::Path>("path");
  }

  static nav2::LifecycleNode::SharedPtr node_;
  static std::shared_ptr<BT::BehaviorTreeFactory> factory_;
  BT::Blackboard::Ptr blackboard_;
  std::shared_ptr<BT::Tree> tree_;
};

nav2::LifecycleNode::SharedPtr RouteToPathTestFixture::node_ = nullptr;
std::shared_ptr<BT::BehaviorTreeFactory> RouteToPathTestFixture::factory_ = nullptr;

TEST_F(RouteToPathTestFixture, test_single_line)
{
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}}));
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);

  const auto p = path();
  EXPECT_EQ(p.header.frame_id, "map");
  ASSERT_EQ(p.poses.size(), 11u);  // 1.0 m at 0.1 m spacing
  EXPECT_NEAR(p.poses.front().pose.position.x, 0.0, 1e-6);
  EXPECT_NEAR(p.poses[5].pose.position.x, 0.5, 1e-6);
  EXPECT_NEAR(p.poses.back().pose.position.x, 1.0, 1e-6);
  for (const auto & pose : p.poses) {
    EXPECT_EQ(pose.header.frame_id, "map");
    EXPECT_EQ(pose.header.stamp, p.header.stamp);
    EXPECT_NEAR(tf2::getYaw(pose.pose.orientation), 0.0, 1e-6);
  }
}

TEST_F(RouteToPathTestFixture, test_poses_face_along_line)
{
  blackboard_->set("route", makeRoute({{1.0, 0.0}, {1.0, 2.0}}));
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);

  const auto p = path();
  ASSERT_EQ(p.poses.size(), 21u);
  EXPECT_NEAR(p.poses.front().pose.position.y, 0.0, 1e-6);
  EXPECT_NEAR(p.poses.back().pose.position.y, 2.0, 1e-6);
  EXPECT_NEAR(tf2::getYaw(p.poses.back().pose.orientation), M_PI_2, 1e-6);
}

TEST_F(RouteToPathTestFixture, test_polyline)
{
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.05}, {3.0, 0.05}}));
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);

  const auto p = path();
  ASSERT_EQ(p.poses.size(), 32u);  // 10 + 11 + 10 steps, shared poses not repeated
  EXPECT_NEAR(p.poses[10].pose.position.x, 1.0, 1e-6);
  EXPECT_NEAR(p.poses[21].pose.position.x, 2.0, 1e-6);
  EXPECT_NEAR(p.poses.back().pose.position.x, 3.0, 1e-6);
  EXPECT_NEAR(p.poses.back().pose.position.y, 0.05, 1e-6);
  EXPECT_NEAR(tf2::getYaw(p.poses[15].pose.orientation), std::atan2(0.05, 1.0), 1e-6);
  for (size_t i = 1; i < p.poses.size(); ++i) {
    EXPECT_GT(
      std::hypot(
        p.poses[i].pose.position.x - p.poses[i - 1].pose.position.x,
        p.poses[i].pose.position.y - p.poses[i - 1].pose.position.y), 1e-6);
  }
}

TEST_F(RouteToPathTestFixture, test_repeated_node_skipped)
{
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}, {1.0, 0.0}, {1.0, 1.0}}));
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);

  const auto p = path();
  ASSERT_EQ(p.poses.size(), 21u);
  EXPECT_NEAR(p.poses[10].pose.position.x, 1.0, 1e-6);
  EXPECT_NEAR(p.poses[11].pose.position.y, 0.1, 1e-6);
  EXPECT_NEAR(p.poses.back().pose.position.y, 1.0, 1e-6);
}

TEST_F(RouteToPathTestFixture, test_single_node)
{
  blackboard_->set("route", makeRoute({{0.5, 0.0}}));
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);

  const auto p = path();
  ASSERT_EQ(p.poses.size(), 1u);
  EXPECT_NEAR(p.poses[0].pose.position.x, 0.5, 1e-6);
}

TEST_F(RouteToPathTestFixture, test_empty_route_fails)
{
  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);

  blackboard_->set("route", nav2_msgs::msg::Route());
  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
}

TEST_F(RouteToPathTestFixture, test_invalid_path_density_fails)
{
  useDensity("0.0");
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}}));
  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int all_successful = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return all_successful;
}
