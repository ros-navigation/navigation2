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

#include "nav2_behavior_tree/plugins/action/pop_next_route_edge_action.hpp"

class PopNextRouteEdgeTestFixture : public ::testing::Test
{
public:
  static void SetUpTestCase()
  {
    node_ = std::make_shared<nav2::LifecycleNode>("pop_next_route_edge_test_fixture");
    factory_ = std::make_shared<BT::BehaviorTreeFactory>();
    factory_->registerNodeType<nav2_behavior_tree::PopNextRouteEdge>("PopNextRouteEdge");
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
    const std::string xml_txt =
      R"(
        <root BTCPP_format="4">
          <BehaviorTree ID="MainTree">
            <PopNextRouteEdge route="{route}" current_pose="{current_pose}"
                              path_density="0.1" edge_path="{edge_path}"
                              edge_heading="{edge_heading}" route_complete="{route_complete}"
                              route_stamp="{route_stamp}"/>
          </BehaviorTree>
        </root>)";
    tree_ = std::make_shared<BT::Tree>(factory_->createTreeFromText(xml_txt, blackboard_));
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

  void useMergeAngle(double max_merge_angle)
  {
    std::string xml_txt =
      R"(
        <root BTCPP_format="4">
          <BehaviorTree ID="MainTree">
            <PopNextRouteEdge route="{route}" current_pose="{current_pose}"
                              path_density="0.1" max_merge_angle="MERGE_ANGLE"
                              edge_path="{edge_path}" edge_heading="{edge_heading}"
                              route_complete="{route_complete}"/>
          </BehaviorTree>
        </root>)";
    const std::string placeholder = "MERGE_ANGLE";
    xml_txt.replace(
      xml_txt.find(placeholder), placeholder.size(), std::to_string(max_merge_angle));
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

  // Route through the given points
  static nav2_msgs::msg::Route makeRoute(
    const std::vector<std::pair<double, double>> & points, int32_t stamp_sec)
  {
    nav2_msgs::msg::Route route;
    route.header.frame_id = "map";
    route.header.stamp.sec = stamp_sec;
    for (size_t i = 0; i < points.size(); ++i) {
      nav2_msgs::msg::RouteNode node;
      node.nodeid = static_cast<uint16_t>(i);
      node.position.x = points[i].first;
      node.position.y = points[i].second;
      route.nodes.push_back(node);
      if (i > 0) {
        nav2_msgs::msg::RouteEdge edge;
        edge.edgeid = static_cast<uint16_t>(100 + i);
        edge.start = route.nodes[i - 1].position;
        edge.end = node.position;
        route.edges.push_back(edge);
      }
    }
    return route;
  }

  nav_msgs::msg::Path edgePath() const
  {
    return blackboard_->get<nav_msgs::msg::Path>("edge_path");
  }

  double edgeHeading() const
  {
    return blackboard_->get<double>("edge_heading");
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

nav2::LifecycleNode::SharedPtr PopNextRouteEdgeTestFixture::node_ = nullptr;
std::shared_ptr<BT::BehaviorTreeFactory> PopNextRouteEdgeTestFixture::factory_ = nullptr;

TEST_F(PopNextRouteEdgeTestFixture, test_running_until_route_received)
{
  setRobotPose(0.0, 0.0);
  EXPECT_EQ(tick(), BT::NodeStatus::RUNNING);

  // An empty route is not a route yet
  blackboard_->set("route", nav2_msgs::msg::Route());
  EXPECT_EQ(tick(), BT::NodeStatus::RUNNING);
  EXPECT_FALSE(routeComplete());
}

TEST_F(PopNextRouteEdgeTestFixture, test_pops_edges_in_order_then_completes)
{
  setRobotPose(0.0, 0.0);
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}, {1.0, 2.0}}, 1));

  // Robot is on the first node
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  auto path = edgePath();
  EXPECT_EQ(path.header.frame_id, "map");
  ASSERT_EQ(path.poses.size(), 11u);  // 1.0 m at 0.1 m spacing
  EXPECT_NEAR(path.poses.front().pose.position.x, 0.0, 1e-9);
  EXPECT_NEAR(path.poses.back().pose.position.x, 1.0, 1e-9);
  EXPECT_NEAR(path.poses[5].pose.position.x, 0.5, 1e-9);
  EXPECT_NEAR(edgeHeading(), 0.0, 1e-9);
  for (const auto & pose : path.poses) {
    EXPECT_EQ(pose.header.frame_id, "map");
    EXPECT_NEAR(tf2::getYaw(pose.pose.orientation), 0.0, 1e-9);
  }
  EXPECT_FALSE(routeComplete());

  // Second edge, turning left
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  path = edgePath();
  ASSERT_EQ(path.poses.size(), 21u);
  EXPECT_NEAR(path.poses.front().pose.position.x, 1.0, 1e-9);
  EXPECT_NEAR(path.poses.front().pose.position.y, 0.0, 1e-9);
  EXPECT_NEAR(path.poses.back().pose.position.y, 2.0, 1e-9);
  EXPECT_NEAR(edgeHeading(), M_PI_2, 1e-9);
  EXPECT_NEAR(tf2::getYaw(path.poses.back().pose.orientation), M_PI_2, 1e-9);

  // Out of edges
  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(routeComplete());
}

TEST_F(PopNextRouteEdgeTestFixture, test_approach_segment_when_off_first_node)
{
  setRobotPose(-1.0, -1.0);
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}}, 1));

  // Robot to first node
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  auto path = edgePath();
  EXPECT_NEAR(path.poses.front().pose.position.x, -1.0, 1e-9);
  EXPECT_NEAR(path.poses.front().pose.position.y, -1.0, 1e-9);
  EXPECT_NEAR(path.poses.back().pose.position.x, 0.0, 1e-9);
  EXPECT_NEAR(path.poses.back().pose.position.y, 0.0, 1e-9);
  EXPECT_NEAR(edgeHeading(), M_PI_4, 1e-9);

  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  EXPECT_NEAR(edgePath().poses.back().pose.position.x, 1.0, 1e-9);
  EXPECT_NEAR(edgeHeading(), 0.0, 1e-9);

  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(routeComplete());
}

TEST_F(PopNextRouteEdgeTestFixture, test_empty_route_keeps_last_route)
{
  setRobotPose(0.0, 0.0);
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}}, 1));
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);

  // Empty route input
  blackboard_->set("route", nav2_msgs::msg::Route());
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  EXPECT_NEAR(edgePath().poses.back().pose.position.x, 2.0, 1e-9);

  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(routeComplete());
}

TEST_F(PopNextRouteEdgeTestFixture, test_same_route_republished_does_not_reset)
{
  setRobotPose(0.0, 0.0);
  const auto route = makeRoute({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}}, 1);
  blackboard_->set("route", route);
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);

  // Same route again
  blackboard_->set("route", route);
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  EXPECT_NEAR(edgePath().poses.back().pose.position.x, 2.0, 1e-9);
}

TEST_F(PopNextRouteEdgeTestFixture, test_new_route_restarts)
{
  setRobotPose(0.0, 0.0);
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}}, 1));
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard_->get<builtin_interfaces::msg::Time>("route_stamp").sec, 1);

  // Rerouted at (1, 0)
  setRobotPose(1.0, 0.0);
  blackboard_->set("route", makeRoute({{1.0, 0.0}, {1.0, 1.0}, {2.0, 1.0}}, 2));
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard_->get<builtin_interfaces::msg::Time>("route_stamp").sec, 2);
  auto path = edgePath();
  EXPECT_NEAR(path.poses.front().pose.position.x, 1.0, 1e-9);
  EXPECT_NEAR(path.poses.front().pose.position.y, 0.0, 1e-9);
  EXPECT_NEAR(path.poses.back().pose.position.y, 1.0, 1e-9);

  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  EXPECT_NEAR(edgePath().poses.back().pose.position.x, 2.0, 1e-9);
  EXPECT_NEAR(edgePath().poses.back().pose.position.y, 1.0, 1e-9);

  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(routeComplete());
}

TEST_F(PopNextRouteEdgeTestFixture, test_single_node_route)
{
  // Start and goal on the same node
  setRobotPose(0.0, 0.0);
  blackboard_->set("route", makeRoute({{0.5, 0.0}}, 1));
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  EXPECT_NEAR(edgePath().poses.back().pose.position.x, 0.5, 1e-9);

  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(routeComplete());
}

TEST_F(PopNextRouteEdgeTestFixture, test_halt_forgets_route)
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

TEST_F(PopNextRouteEdgeTestFixture, test_frame_mismatch_fails)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.pose.orientation.w = 1.0;
  blackboard_->set("current_pose", pose);
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}}, 1));
  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_FALSE(routeComplete());
}

TEST_F(PopNextRouteEdgeTestFixture, test_invalid_path_density_fails)
{
  const std::string xml_txt =
    R"(
      <root BTCPP_format="4">
        <BehaviorTree ID="MainTree">
          <PopNextRouteEdge route="{route}" current_pose="{current_pose}"
                            path_density="0.0" edge_path="{edge_path}"
                            edge_heading="{edge_heading}" route_complete="{route_complete}"/>
        </BehaviorTree>
      </root>)";
  tree_ = std::make_shared<BT::Tree>(factory_->createTreeFromText(xml_txt, blackboard_));

  setRobotPose(0.0, 0.0);
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}}, 1));
  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_FALSE(routeComplete());
}

TEST_F(PopNextRouteEdgeTestFixture, test_missing_current_pose_fails)
{
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}}, 1));
  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_FALSE(routeComplete());

  // Pose now available
  setRobotPose(0.0, 0.0);
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  EXPECT_NEAR(edgePath().poses.back().pose.position.x, 1.0, 1e-9);
}

TEST_F(PopNextRouteEdgeTestFixture, test_zero_length_edge_skipped)
{
  // Two nodes at the same position
  setRobotPose(0.0, 0.0);
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}, {1.0, 0.0}, {1.0, 1.0}}, 1));

  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  EXPECT_NEAR(edgePath().poses.back().pose.position.x, 1.0, 1e-9);
  EXPECT_NEAR(edgeHeading(), 0.0, 1e-9);

  // Zero-length edge skipped
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  EXPECT_NEAR(edgePath().poses.front().pose.position.y, 0.0, 1e-9);
  EXPECT_NEAR(edgePath().poses.back().pose.position.y, 1.0, 1e-9);
  EXPECT_NEAR(edgeHeading(), M_PI_2, 1e-9);

  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(routeComplete());
}

TEST_F(PopNextRouteEdgeTestFixture, test_no_approach_within_node_tolerance)
{
  // Within node_tolerance of the first node
  setRobotPose(0.05, 0.0);
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {0.0, 1.0}}, 1));

  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  const auto path = edgePath();
  EXPECT_NEAR(path.poses.front().pose.position.x, 0.0, 1e-9);
  EXPECT_NEAR(path.poses.front().pose.position.y, 0.0, 1e-9);
  EXPECT_NEAR(path.poses.back().pose.position.y, 1.0, 1e-9);
  EXPECT_NEAR(edgeHeading(), M_PI_2, 1e-9);

  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(routeComplete());
}

TEST_F(PopNextRouteEdgeTestFixture, test_merges_aligned_edges)
{
  useMergeAngle(0.1);
  setRobotPose(0.0, 0.0);
  // Three roughly aligned edges, then a left turn
  blackboard_->set(
    "route", makeRoute({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.05}, {3.0, 0.05}, {3.0, 1.0}}, 1));

  // The aligned edges come out as one path
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  auto path = edgePath();
  EXPECT_NEAR(path.poses.front().pose.position.x, 0.0, 1e-9);
  EXPECT_NEAR(path.poses.back().pose.position.x, 3.0, 1e-9);
  EXPECT_NEAR(path.poses.back().pose.position.y, 0.05, 1e-9);
  ASSERT_EQ(path.poses.size(), 32u);  // 10 + 11 + 10 steps, shared poses not repeated
  EXPECT_NEAR(path.poses[10].pose.position.x, 1.0, 1e-9);
  EXPECT_NEAR(path.poses[21].pose.position.x, 2.0, 1e-9);
  EXPECT_NEAR(tf2::getYaw(path.poses[15].pose.orientation), std::atan2(0.05, 1.0), 1e-9);
  EXPECT_NEAR(edgeHeading(), 0.0, 1e-9);
  for (size_t i = 1; i < path.poses.size(); ++i) {
    EXPECT_GT(
      std::hypot(
        path.poses[i].pose.position.x - path.poses[i - 1].pose.position.x,
        path.poses[i].pose.position.y - path.poses[i - 1].pose.position.y), 1e-6);
  }

  // The turn is too sharp to merge
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  path = edgePath();
  EXPECT_NEAR(path.poses.front().pose.position.y, 0.05, 1e-9);
  EXPECT_NEAR(path.poses.back().pose.position.y, 1.0, 1e-9);
  EXPECT_NEAR(edgeHeading(), M_PI_2, 1e-9);

  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(routeComplete());
}

TEST_F(PopNextRouteEdgeTestFixture, test_approach_never_merged)
{
  useMergeAngle(0.1);
  setRobotPose(-1.0, 0.0);
  // The approach is aligned with the first two edges, but is off the route
  blackboard_->set("route", makeRoute({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}, {2.0, 1.0}}, 1));

  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  auto path = edgePath();
  EXPECT_NEAR(path.poses.front().pose.position.x, -1.0, 1e-9);
  EXPECT_NEAR(path.poses.back().pose.position.x, 0.0, 1e-9);

  // Route edges still merge
  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  path = edgePath();
  EXPECT_NEAR(path.poses.front().pose.position.x, 0.0, 1e-9);
  EXPECT_NEAR(path.poses.back().pose.position.x, 2.0, 1e-9);

  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  EXPECT_NEAR(edgePath().poses.back().pose.position.y, 1.0, 1e-9);

  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(routeComplete());
}

TEST_F(PopNextRouteEdgeTestFixture, test_merge_threshold_is_per_edge)
{
  // Each turn is 0.08 rad: under the threshold, so the gentle curve is one path
  useMergeAngle(0.1);
  setRobotPose(0.0, 0.0);
  std::vector<std::pair<double, double>> points{{0.0, 0.0}};
  double heading = 0.0;
  for (int i = 0; i < 4; ++i) {
    points.emplace_back(
      points.back().first + std::cos(heading), points.back().second + std::sin(heading));
    heading += 0.08;
  }
  blackboard_->set("route", makeRoute(points, 1));

  ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
  EXPECT_NEAR(edgePath().poses.back().pose.position.x, points.back().first, 1e-9);
  EXPECT_NEAR(edgePath().poses.back().pose.position.y, points.back().second, 1e-9);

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
