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
#include "nav2_msgs/msg/route.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "nav2_behavior_tree/plugins/action/pop_next_aligned_route_edges_action.hpp"

using Points = std::vector<std::pair<double, double>>;

class PopNextAlignedRouteEdgesTestFixture : public ::testing::Test
{
public:
  static void SetUpTestCase()
  {
    node_ = std::make_shared<nav2::LifecycleNode>("pop_next_aligned_route_edges_test_fixture");
    factory_ = std::make_shared<BT::BehaviorTreeFactory>();
    factory_->registerNodeType<nav2_behavior_tree::PopNextAlignedRouteEdges>(
      "PopNextAlignedRouteEdges");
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
    useAlignmentThreshold(0.0);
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

  void useAlignmentThreshold(double edge_alignment_threshold)
  {
    std::string xml_txt =
      R"(
        <root BTCPP_format="4">
          <BehaviorTree ID="MainTree">
            <PopNextAlignedRouteEdges route="{route}" current_pose="{current_pose}"
                                      edge_alignment_threshold="ALIGNMENT_THRESHOLD"
                                      next_route_segment="{next_route_segment}" heading="{heading}"
                                      route_complete="{route_complete}"
                                      followed_route="{followed_route}"/>
          </BehaviorTree>
        </root>)";
    const std::string placeholder = "ALIGNMENT_THRESHOLD";
    xml_txt.replace(
      xml_txt.find(placeholder), placeholder.size(), std::to_string(edge_alignment_threshold));
    tree_ = std::make_shared<BT::Tree>(factory_->createTreeFromText(xml_txt, blackboard_));
  }

  void setRobotPose(double x, double y, double yaw = 0.0)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    pose.pose.orientation = tf2::toMsg(q);
    blackboard_->set("current_pose", pose);
  }

  // Route through the given points, with node IDs counting up from first_id
  static nav2_msgs::msg::Route makeRoute(
    const Points & points, int32_t stamp_sec, uint16_t first_id = 0)
  {
    nav2_msgs::msg::Route route;
    route.header.frame_id = "map";
    route.header.stamp.sec = stamp_sec;
    for (size_t i = 0; i < points.size(); ++i) {
      nav2_msgs::msg::RouteNode node;
      node.nodeid = static_cast<uint16_t>(first_id + i);
      node.position.x = points[i].first;
      node.position.y = points[i].second;
      route.nodes.push_back(node);
      if (i > 0) {
        nav2_msgs::msg::RouteEdge edge;
        edge.edgeid = static_cast<uint16_t>(100 + first_id + i);
        edge.start = route.nodes[i - 1].position;
        edge.end = node.position;
        route.edges.push_back(edge);
      }
    }
    return route;
  }

  nav2_msgs::msg::Route nextRouteSegment() const
  {
    return blackboard_->get<nav2_msgs::msg::Route>("next_route_segment");
  }

  // Checks the output goes through exactly these points
  void expectNodes(const Points & points) const
  {
    const auto next_route_segment = nextRouteSegment();
    ASSERT_EQ(next_route_segment.nodes.size(), points.size());
    ASSERT_EQ(next_route_segment.edges.size(), points.size() - 1);
    for (size_t i = 0; i < points.size(); ++i) {
      EXPECT_NEAR(next_route_segment.nodes[i].position.x, points[i].first, 1e-9);
      EXPECT_NEAR(next_route_segment.nodes[i].position.y, points[i].second, 1e-9);
    }
  }

  double heading() const
  {
    return blackboard_->get<double>("heading");
  }

  nav2_msgs::msg::Route followedRoute() const
  {
    return blackboard_->get<nav2_msgs::msg::Route>("followed_route");
  }

  // Route with its first edges and their start nodes removed
  static nav2_msgs::msg::Route removeFromStart(
    nav2_msgs::msg::Route route, size_t num_edges, int32_t stamp_sec)
  {
    route.header.stamp.sec = stamp_sec;
    route.nodes.erase(route.nodes.begin(), route.nodes.begin() + num_edges);
    route.edges.erase(route.edges.begin(), route.edges.begin() + num_edges);
    return route;
  }

  bool routeComplete() const
  {
    return blackboard_->get<bool>("route_complete");
  }

  static nav2::LifecycleNode::SharedPtr node_;
  static std::shared_ptr<BT::BehaviorTreeFactory> factory_;
  BT::Blackboard::Ptr blackboard_;
  std::shared_ptr<BT::Tree> tree_;
};

nav2::LifecycleNode::SharedPtr PopNextAlignedRouteEdgesTestFixture::node_ = nullptr;
std::shared_ptr<BT::BehaviorTreeFactory> PopNextAlignedRouteEdgesTestFixture::factory_ =
  nullptr;

TEST_F(PopNextAlignedRouteEdgesTestFixture, test_running_until_route_received)
{
  setRobotPose(0.0, 0.0);
  EXPECT_EQ(tick(), BT::NodeStatus::RUNNING);

  // An empty route is not a route yet
  blackboard_->set("route", nav2_msgs::msg::Route());
  EXPECT_EQ(tick(), BT::NodeStatus::RUNNING);
  EXPECT_FALSE(routeComplete());
}

TEST_F(PopNextAlignedRouteEdgesTestFixture, test_pops_edges_in_order_then_completes)
{
  setRobotPose(0.0, 0.0);
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}, {1.0, 2.0}}, 1));

  // Robot is on the first node
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{0.0, 0.0}, {1.0, 0.0}});
  const auto next_route_segment = nextRouteSegment();
  EXPECT_EQ(next_route_segment.header.frame_id, "map");
  EXPECT_EQ(next_route_segment.nodes[0].nodeid, 0u);
  EXPECT_EQ(next_route_segment.nodes[1].nodeid, 1u);
  EXPECT_EQ(next_route_segment.edges[0].edgeid, 101u);
  EXPECT_NEAR(heading(), 0.0, 1e-9);
  EXPECT_FALSE(routeComplete());

  // Second edge, turning left
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{1.0, 0.0}, {1.0, 2.0}});
  EXPECT_EQ(nextRouteSegment().edges[0].edgeid, 102u);
  EXPECT_NEAR(heading(), M_PI_2, 1e-9);

  // Out of edges
  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(routeComplete());
}

TEST_F(PopNextAlignedRouteEdgesTestFixture, test_approach_when_off_first_node)
{
  setRobotPose(-1.0, -1.0);
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}}, 1));

  // Robot to first node
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{-1.0, -1.0}, {0.0, 0.0}});
  EXPECT_NEAR(heading(), M_PI_4, 1e-9);

  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{0.0, 0.0}, {1.0, 0.0}});
  EXPECT_NEAR(heading(), 0.0, 1e-9);

  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(routeComplete());
}

TEST_F(PopNextAlignedRouteEdgesTestFixture, test_empty_route_keeps_last_route)
{
  setRobotPose(0.0, 0.0);
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}}, 1));
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);

  // Empty route input
  blackboard_->set("route", nav2_msgs::msg::Route());
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{1.0, 0.0}, {2.0, 0.0}});

  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(routeComplete());
}

TEST_F(PopNextAlignedRouteEdgesTestFixture, test_same_route_republished_does_not_reset)
{
  setRobotPose(0.0, 0.0);
  const auto route = makeRoute({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}}, 1);
  blackboard_->set("route", route);
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);

  // Same route again
  blackboard_->set("route", route);
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{1.0, 0.0}, {2.0, 0.0}});
}

TEST_F(PopNextAlignedRouteEdgesTestFixture, test_new_route_restarts)
{
  setRobotPose(0.0, 0.0);
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}}, 1));
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(followedRoute().header.stamp.sec, 1);

  // Rerouted at (1, 0) onto different nodes
  setRobotPose(1.0, 0.0);
  blackboard_->set("route", makeRoute({{1.0, 0.0}, {1.0, 1.0}, {2.0, 1.0}}, 2, 10));
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(followedRoute().header.stamp.sec, 2);
  expectNodes({{1.0, 0.0}, {1.0, 1.0}});

  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{1.0, 1.0}, {2.0, 1.0}});

  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(routeComplete());
}

TEST_F(PopNextAlignedRouteEdgesTestFixture, test_route_recomputed_from_reached_node_keeps_place)
{
  setRobotPose(0.0, 0.0);
  const auto route = makeRoute({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}, {3.0, 0.0}}, 1);
  blackboard_->set("route", route);
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{0.0, 0.0}, {1.0, 0.0}});

  // Recomputed from (1, 0) while the robot drives towards it
  setRobotPose(0.5, 0.0);
  blackboard_->set("route", removeFromStart(route, 1, 2));
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{1.0, 0.0}, {2.0, 0.0}});
  EXPECT_EQ(followedRoute().header.stamp.sec, 2);

  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{2.0, 0.0}, {3.0, 0.0}});

  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(routeComplete());
}

TEST_F(PopNextAlignedRouteEdgesTestFixture, test_route_removing_edges_not_output_restarts)
{
  setRobotPose(0.0, 0.0);
  const auto route = makeRoute({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}, {3.0, 0.0}}, 1);
  blackboard_->set("route", route);
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{0.0, 0.0}, {1.0, 0.0}});

  // Recomputed from (2, 0), which removes the edge from (1, 0) that was not output yet
  setRobotPose(0.5, 0.0);
  blackboard_->set("route", removeFromStart(route, 2, 2));
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{0.5, 0.0}, {2.0, 0.0}});

  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{2.0, 0.0}, {3.0, 0.0}});
}

TEST_F(PopNextAlignedRouteEdgesTestFixture, test_single_node_route)
{
  // Start and goal on the same node
  setRobotPose(0.0, 0.0);
  blackboard_->set("route", makeRoute({{0.5, 0.0}}, 1));
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{0.0, 0.0}, {0.5, 0.0}});

  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(routeComplete());
}

TEST_F(PopNextAlignedRouteEdgesTestFixture, test_halt_forgets_route)
{
  setRobotPose(0.0, 0.0);
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}}, 1));
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);

  // Next goal must wait for a new route
  tree_->haltTree();
  blackboard_->set("route", nav2_msgs::msg::Route());
  EXPECT_EQ(tick(), BT::NodeStatus::RUNNING);
  EXPECT_FALSE(routeComplete());
}

TEST_F(PopNextAlignedRouteEdgesTestFixture, test_frame_mismatch_fails)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.pose.orientation.w = 1.0;
  blackboard_->set("current_pose", pose);
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}}, 1));
  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_FALSE(routeComplete());
}

TEST_F(PopNextAlignedRouteEdgesTestFixture, test_missing_current_pose_fails)
{
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}}, 1));
  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_FALSE(routeComplete());

  // Pose now available
  setRobotPose(0.0, 0.0);
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{0.0, 0.0}, {1.0, 0.0}});
}

TEST_F(PopNextAlignedRouteEdgesTestFixture, test_no_approach_within_node_tolerance)
{
  // Within node_tolerance of the first node
  setRobotPose(0.05, 0.0);
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {0.0, 1.0}}, 1));

  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{0.0, 0.0}, {0.0, 1.0}});
  EXPECT_NEAR(heading(), M_PI_2, 1e-9);

  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(routeComplete());
}

TEST_F(PopNextAlignedRouteEdgesTestFixture, test_groups_aligned_edges)
{
  useAlignmentThreshold(0.1);
  setRobotPose(0.0, 0.0);
  // Three roughly aligned edges, then a left turn
  blackboard_->set(
    "route", makeRoute({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.05}, {3.0, 0.05}, {3.0, 1.0}}, 1));

  // The aligned edges come out together
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.05}, {3.0, 0.05}});
  const auto next_route_segment = nextRouteSegment();
  EXPECT_EQ(next_route_segment.edges[0].edgeid, 101u);
  EXPECT_EQ(next_route_segment.edges[2].edgeid, 103u);
  EXPECT_NEAR(heading(), 0.0, 1e-9);

  // The turn is too sharp to group
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{3.0, 0.05}, {3.0, 1.0}});
  EXPECT_NEAR(heading(), M_PI_2, 1e-9);

  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(routeComplete());
}

TEST_F(PopNextAlignedRouteEdgesTestFixture, test_approach_grouped_when_aligned)
{
  useAlignmentThreshold(0.1);
  setRobotPose(-1.0, 0.0);
  // The approach is aligned with the first two edges
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}, {2.0, 1.0}}, 1));

  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{-1.0, 0.0}, {0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}});
  EXPECT_NEAR(heading(), 0.0, 1e-9);

  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{2.0, 0.0}, {2.0, 1.0}});

  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(routeComplete());
}

TEST_F(PopNextAlignedRouteEdgesTestFixture, test_approach_not_grouped_when_not_aligned)
{
  useAlignmentThreshold(0.1);
  setRobotPose(0.0, -1.0);
  // The approach goes up to the first node, the first edges go right
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}}, 1));

  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{0.0, -1.0}, {0.0, 0.0}});
  EXPECT_NEAR(heading(), M_PI_2, 1e-9);

  // Route edges are still grouped
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}});

  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(routeComplete());
}

TEST_F(PopNextAlignedRouteEdgesTestFixture, test_alignment_threshold_is_per_edge)
{
  // Each turn is 0.08 rad: under the threshold, so the gentle curve comes out together
  useAlignmentThreshold(0.1);
  setRobotPose(0.0, 0.0);
  Points points{{0.0, 0.0}};
  double angle = 0.0;
  for (int i = 0; i < 4; ++i) {
    points.emplace_back(
      points.back().first + std::cos(angle), points.back().second + std::sin(angle));
    angle += 0.08;
  }
  blackboard_->set("route", makeRoute(points, 1));

  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  expectNodes(points);

  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(routeComplete());
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int all_successful = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return all_successful;
}
