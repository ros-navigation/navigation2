// Copyright (c) 2021 Joshua Wallace
// Copyright (c) 2021 Samsung Research America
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
// limitations under the License. Reserved.

#include <fstream>
#include <string>
#include <vector>
#include <memory>
#include <unordered_map>
#include <limits>
#include "ompl/base/spaces/SE2StateSpace.h"
#include "ompl/base/spaces/ReedsSheppStateSpace.h"
#include "nav2_smac_planner/node_lattice.hpp"
#include "gtest/gtest.h"
#include "nav2_ros_common/node_utils.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav2_smac_planner/a_star.hpp"

using json = nlohmann::json;

TEST(NodeLatticeTest, parser_test)
{
  std::string pkg_share_dir = nav2::get_package_share_directory("nav2_smac_planner");
  std::string filePath =
    pkg_share_dir +
    "/sample_primitives/5cm_resolution/0.5m_turning_radius/ackermann" +
    "/output.json";
  std::ifstream myJsonFile(filePath);

  ASSERT_TRUE(myJsonFile.is_open());

  json j;
  myJsonFile >> j;

  nav2_smac_planner::LatticeMetadata metaData;
  nav2_smac_planner::MotionPrimitive myPrimitive;
  nav2_smac_planner::MotionPose pose;

  json jsonMetaData = j["lattice_metadata"];
  json jsonPrimitives = j["primitives"];
  json jsonPose = jsonPrimitives[0]["poses"][0];

  nav2_smac_planner::fromJsonToMetaData(jsonMetaData, metaData);

  // Checks for parsing meta data
  EXPECT_NEAR(metaData.min_turning_radius, 0.5, 0.001);
  EXPECT_NEAR(metaData.grid_resolution, 0.05, 0.001);
  EXPECT_NEAR(metaData.number_of_headings, 16, 0.01);
  EXPECT_NEAR(metaData.heading_angles[0], 0.0, 0.01);
  EXPECT_EQ(metaData.number_of_trajectories, 72u);
  EXPECT_EQ(metaData.motion_model, std::string("ackermann"));

  std::vector<nav2_smac_planner::MotionPrimitive> myPrimitives;
  for (unsigned int i = 0; i < jsonPrimitives.size(); ++i) {
    nav2_smac_planner::MotionPrimitive newPrimitive;
    nav2_smac_planner::fromJsonToMotionPrimitive(jsonPrimitives[i], newPrimitive);
    myPrimitives.push_back(newPrimitive);
  }

  // Checks for parsing primitives
  EXPECT_EQ(myPrimitives.size(), 72u);
  EXPECT_NEAR(myPrimitives[0].trajectory_id, 0, 0.01);
  EXPECT_NEAR(myPrimitives[0].start_angle, 0.0, 0.01);
  EXPECT_NEAR(myPrimitives[0].end_angle, 13, 0.01);
  EXPECT_NEAR(myPrimitives[0].turning_radius, 0.5259, 0.01);
  EXPECT_NEAR(myPrimitives[0].trajectory_length, 0.64856, 0.01);
  EXPECT_NEAR(myPrimitives[0].arc_length, 0.58225, 0.01);
  EXPECT_NEAR(myPrimitives[0].straight_length, 0.06631, 0.01);

  EXPECT_NEAR(myPrimitives[0].poses[0]._x, 0.04981, 0.01);
  EXPECT_NEAR(myPrimitives[0].poses[0]._y, -0.00236, 0.01);
  EXPECT_NEAR(myPrimitives[0].poses[0]._theta, 6.1883, 0.01);

  EXPECT_NEAR(myPrimitives[0].poses[1]._x, 0.09917, 0.01);
  EXPECT_NEAR(myPrimitives[0].poses[1]._y, -0.00944, 0.01);
  EXPECT_NEAR(myPrimitives[0].poses[1]._theta, 6.09345, 0.015);
}

TEST(NodeLatticeTest, test_node_lattice_neighbors_and_parsing)
{
  auto node = std::make_shared<nav2::LifecycleNode>("test");
  std::string pkg_share_dir = nav2::get_package_share_directory("nav2_smac_planner");
  std::string filePath =
    pkg_share_dir +
    "/sample_primitives/5cm_resolution/0.5m_turning_radius/ackermann" +
    "/output.json";

  nav2_smac_planner::SearchInfo info;
  info.minimum_turning_radius = 1.1;
  info.non_straight_penalty = 1;
  info.change_penalty = 1;
  info.reverse_penalty = 1;
  info.cost_penalty = 1;
  info.retrospective_penalty = 0.0;
  info.analytic_expansion_ratio = 1;
  info.lattice_filepath = filePath;
  info.cache_obstacle_heuristic = true;
  info.allow_reverse_expansion = true;
  nav2_smac_planner::AStarAlgorithm<nav2_smac_planner::NodeLattice> a_star(
    nav2_smac_planner::MotionModel::STATE_LATTICE, info);
  int max_iterations = 10000;
  int terminal_checking_interval = 5000;
  double max_planning_time = 120.0;
  unsigned int angle_quantization = 16;

  a_star.initialize(
    false, max_iterations,
    std::numeric_limits<int>::max(), terminal_checking_interval, max_planning_time, 401,
    angle_quantization);

  nav2_costmap_2d::Costmap2D costmapA(100, 100, 0.05, 0.0, 0.0, 0);
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>();
  costmap_ros->on_configure(rclcpp_lifecycle::State());
  auto costmap = costmap_ros->getCostmap();
  *costmap = costmapA;

  std::unique_ptr<nav2_smac_planner::GridCollisionChecker> checker =
    std::make_unique<nav2_smac_planner::GridCollisionChecker>(costmap_ros, 72, node);
  checker->setFootprint(nav2_costmap_2d::Footprint(), true, 0.0);
  a_star.setCollisionChecker(checker.get());
  auto ctx = a_star.getContext();

  nav2_smac_planner::NodeLattice aNode(0, ctx);
  unsigned int direction_change_index = 0;
  aNode.setPose(nav2_smac_planner::NodeHybrid::Coordinates(0, 0, 0));
  nav2_smac_planner::MotionPrimitivePtrs projections =
    ctx->motion_table.getMotionPrimitives(
    &aNode,
    direction_change_index);

  EXPECT_NEAR(projections[0]->poses.back()._x, 0.5, 0.01);
  EXPECT_NEAR(projections[0]->poses.back()._y, -0.35, 0.01);
  EXPECT_NEAR(projections[0]->poses.back()._theta, 5.176, 0.01);

  EXPECT_NEAR(
    ctx->motion_table.getLatticeMetadata(
      filePath)
    .grid_resolution,
    0.05, 0.005);
}

TEST(NodeLatticeTest, test_node_lattice_conversions)
{
  auto node = std::make_shared<nav2::LifecycleNode>("test");
  std::string pkg_share_dir = nav2::get_package_share_directory("nav2_smac_planner");
  std::string filePath =
    pkg_share_dir +
    "/sample_primitives/5cm_resolution/0.5m_turning_radius/ackermann" +
    "/output.json";

  nav2_smac_planner::SearchInfo info;
  info.minimum_turning_radius = 1.1;
  info.non_straight_penalty = 1;
  info.change_penalty = 1;
  info.reverse_penalty = 1;
  info.cost_penalty = 1;
  info.retrospective_penalty = 0.0;
  info.analytic_expansion_ratio = 1;
  info.lattice_filepath = filePath;
  info.cache_obstacle_heuristic = true;

  nav2_smac_planner::AStarAlgorithm<nav2_smac_planner::NodeLattice> a_star(
    nav2_smac_planner::MotionModel::STATE_LATTICE, info);
  int max_iterations = 10000;
  int terminal_checking_interval = 5000;
  double max_planning_time = 120.0;
  unsigned int angle_quantization = 16;

  a_star.initialize(
    false, max_iterations,
    std::numeric_limits<int>::max(), terminal_checking_interval, max_planning_time, 401,
    angle_quantization);

  nav2_costmap_2d::Costmap2D costmapA(100, 100, 0.05, 0.0, 0.0, 0);
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>();
  costmap_ros->on_configure(rclcpp_lifecycle::State());
  auto costmap = costmap_ros->getCostmap();
  *costmap = costmapA;

  std::unique_ptr<nav2_smac_planner::GridCollisionChecker> checker =
    std::make_unique<nav2_smac_planner::GridCollisionChecker>(costmap_ros, 72, node);
  checker->setFootprint(nav2_costmap_2d::Footprint(), true, 0.0);
  a_star.setCollisionChecker(checker.get());
  auto ctx = a_star.getContext();

  nav2_smac_planner::NodeLattice aNode(0, ctx);
  aNode.setPose(nav2_smac_planner::NodeHybrid::Coordinates(0, 0, 0));

  EXPECT_NEAR(ctx->motion_table.getAngleFromBin(0u), 0.0, 0.005);
  EXPECT_NEAR(ctx->motion_table.getAngleFromBin(1u), 0.46364, 0.005);
  EXPECT_NEAR(ctx->motion_table.getAngleFromBin(2u), 0.78539, 0.005);

  EXPECT_EQ(ctx->motion_table.getClosestAngularBin(0.0), 0u);
  EXPECT_EQ(ctx->motion_table.getClosestAngularBin(0.5), 1u);
  EXPECT_EQ(ctx->motion_table.getClosestAngularBin(1.5), 4u);
}

TEST(NodeLatticeTest, test_node_lattice)
{
  auto node = std::make_shared<nav2::LifecycleNode>("test");
  std::string pkg_share_dir = nav2::get_package_share_directory("nav2_smac_planner");
  std::string filePath =
    pkg_share_dir +
    "/sample_primitives/5cm_resolution/0.5m_turning_radius/ackermann" +
    "/output.json";

  nav2_smac_planner::SearchInfo info;
  info.minimum_turning_radius = 1.1;
  info.non_straight_penalty = 1;
  info.change_penalty = 1;
  info.reverse_penalty = 1;
  info.cost_penalty = 1;
  info.retrospective_penalty = 0.1;
  info.analytic_expansion_ratio = 1;
  info.lattice_filepath = filePath;
  info.cache_obstacle_heuristic = true;
  info.allow_reverse_expansion = true;

  nav2_smac_planner::AStarAlgorithm<nav2_smac_planner::NodeLattice> a_star(
    nav2_smac_planner::MotionModel::STATE_LATTICE, info);
  int max_iterations = 10000;
  int terminal_checking_interval = 5000;
  double max_planning_time = 120.0;
  unsigned int angle_quantization = 16;

  a_star.initialize(
    false, max_iterations,
    std::numeric_limits<int>::max(), terminal_checking_interval, max_planning_time, 401,
    angle_quantization);

  nav2_costmap_2d::Costmap2D * costmapA = new nav2_costmap_2d::Costmap2D(
    10, 10, 0.05, 0.0, 0.0, 0);

  // Convert raw costmap into a costmap ros object
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>();
  costmap_ros->on_configure(rclcpp_lifecycle::State());
  auto costmap = costmap_ros->getCostmap();
  *costmap = *costmapA;

  std::unique_ptr<nav2_smac_planner::GridCollisionChecker> checker =
    std::make_unique<nav2_smac_planner::GridCollisionChecker>(costmap_ros, 72, node);
  checker->setFootprint(nav2_costmap_2d::Footprint(), true, 0.0);
  a_star.setCollisionChecker(checker.get());
  auto ctx = a_star.getContext();

  // Check defaults
  nav2_smac_planner::NodeLattice aNode(0, ctx);
  nav2_smac_planner::NodeLattice testA(49, ctx);
  EXPECT_EQ(testA.getIndex(), 49u);
  EXPECT_EQ(testA.getAccumulatedCost(), std::numeric_limits<float>::max());
  EXPECT_TRUE(std::isnan(testA.getCost()));
  EXPECT_EQ(testA.getMotionPrimitive(), nullptr);

  // Test visited state / reset
  EXPECT_EQ(testA.wasVisited(), false);
  testA.visited();
  EXPECT_EQ(testA.wasVisited(), true);
  testA.reset();
  EXPECT_EQ(testA.wasVisited(), false);


  // test node valid and cost
  testA.pose.x = 5;
  testA.pose.y = 5;
  testA.pose.theta = 0;
  EXPECT_EQ(testA.isNodeValid(true, checker.get()), true);
  EXPECT_EQ(testA.isNodeValid(false, checker.get()), true);
  EXPECT_EQ(testA.getCost(), 0.0f);

  // check collision checking
  EXPECT_EQ(testA.isNodeValid(false, checker.get()), true);

  // check operator== works on index
  nav2_smac_planner::NodeLattice testC(49, ctx);
  EXPECT_TRUE(testA == testC);

  // check accumulated costs are set
  testC.setAccumulatedCost(100);
  EXPECT_EQ(testC.getAccumulatedCost(), 100.0f);

  // check set pose and pose
  testC.setPose(nav2_smac_planner::NodeLattice::Coordinates(10.0, 5.0, 4));
  EXPECT_EQ(testC.pose.x, 10.0);
  EXPECT_EQ(testC.pose.y, 5.0);
  EXPECT_EQ(testC.pose.theta, 4);

  delete costmapA;
}

TEST(NodeLatticeTest, test_get_neighbors)
{
  auto lnode = std::make_shared<nav2::LifecycleNode>("test");
  std::string pkg_share_dir = nav2::get_package_share_directory("nav2_smac_planner");
  std::string filePath =
    pkg_share_dir +
    "/sample_primitives/5cm_resolution/0.5m_turning_radius/ackermann" +
    "/output.json";

  nav2_smac_planner::SearchInfo info;
  info.minimum_turning_radius = 1.1;
  info.non_straight_penalty = 1;
  info.change_penalty = 1;
  info.reverse_penalty = 1;
  info.cost_penalty = 1;
  info.analytic_expansion_ratio = 1;
  info.retrospective_penalty = 0.0;
  info.lattice_filepath = filePath;
  info.cache_obstacle_heuristic = true;
  info.allow_reverse_expansion = true;

  nav2_smac_planner::AStarAlgorithm<nav2_smac_planner::NodeLattice> a_star(
    nav2_smac_planner::MotionModel::STATE_LATTICE, info);
  int max_iterations = 10000;
  int terminal_checking_interval = 5000;
  double max_planning_time = 120.0;
  unsigned int angle_quantization = 16;

  a_star.initialize(
    false, max_iterations,
    std::numeric_limits<int>::max(), terminal_checking_interval, max_planning_time, 401,
    angle_quantization);

  nav2_costmap_2d::Costmap2D * costmapA = new nav2_costmap_2d::Costmap2D(
    10, 10, 0.05, 0.0, 0.0, 0);

  // Convert raw costmap into a costmap ros object
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>();
  costmap_ros->on_configure(rclcpp_lifecycle::State());
  auto costmap = costmap_ros->getCostmap();
  *costmap = *costmapA;

  std::unique_ptr<nav2_smac_planner::GridCollisionChecker> checker =
    std::make_unique<nav2_smac_planner::GridCollisionChecker>(costmap_ros, 72, lnode);
  checker->setFootprint(nav2_costmap_2d::Footprint(), true, 0.0);
  a_star.setCollisionChecker(checker.get());
  auto ctx = a_star.getContext();
  nav2_smac_planner::NodeLattice node(49, ctx);

  std::function<bool(const uint64_t &, nav2_smac_planner::NodeLattice * &)> neighborGetter =
    [](const uint64_t &, nav2_smac_planner::NodeLattice * &) -> bool
    {
      // because we don't return a real object
      return false;
    };

  nav2_smac_planner::NodeLattice::NodeVector neighbors;
  node.getNeighbors(neighborGetter, checker.get(), false, neighbors);
  // should be empty since totally invalid
  EXPECT_EQ(neighbors.size(), 0u);

  delete costmapA;
}

TEST(NodeLatticeTest, test_node_lattice_custom_footprint)
{
  auto lnode = std::make_shared<nav2::LifecycleNode>("test");
  std::string pkg_share_dir = nav2::get_package_share_directory("nav2_smac_planner");
  std::string filePath =
    pkg_share_dir +
    "/sample_primitives/5cm_resolution/0.5m_turning_radius/ackermann" +
    "/output.json";

  nav2_smac_planner::SearchInfo info;
  info.minimum_turning_radius = 0.5;
  info.non_straight_penalty = 1;
  info.change_penalty = 1;
  info.reverse_penalty = 1;
  info.cost_penalty = 1;
  info.retrospective_penalty = 0.1;
  info.analytic_expansion_ratio = 1;
  info.lattice_filepath = filePath;
  info.cache_obstacle_heuristic = true;
  info.allow_reverse_expansion = true;

  nav2_smac_planner::AStarAlgorithm<nav2_smac_planner::NodeLattice> a_star(
    nav2_smac_planner::MotionModel::STATE_LATTICE, info);
  int max_iterations = 10000;
  int terminal_checking_interval = 5000;
  double max_planning_time = 120.0;
  unsigned int angle_quantization = 16;

  a_star.initialize(
    false, max_iterations,
    std::numeric_limits<int>::max(), terminal_checking_interval, max_planning_time, 401,
    angle_quantization);

  nav2_costmap_2d::Costmap2D * costmap = new nav2_costmap_2d::Costmap2D(
    40, 40, 0.05, 0.0, 0.0, 0);

  // Convert raw costmap into a costmap ros object
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>();
  costmap_ros->on_configure(rclcpp_lifecycle::State());
  auto costmapi = costmap_ros->getCostmap();
  *costmapi = *costmap;

  std::unique_ptr<nav2_smac_planner::GridCollisionChecker> checker =
    std::make_unique<nav2_smac_planner::GridCollisionChecker>(costmap_ros, 72, lnode);

  // Make some custom asymmetrical footprint
  nav2_costmap_2d::Footprint footprint;
  geometry_msgs::msg::Point p;
  p.x = -0.1;
  p.y = -0.15;
  footprint.push_back(p);
  p.x = 0.35;
  p.y = -0.15;
  footprint.push_back(p);
  p.x = 0.35;
  p.y = 0.22;
  footprint.push_back(p);
  p.x = -0.1;
  p.y = 0.22;
  footprint.push_back(p);
  checker->setFootprint(footprint, false, 0.0);
  a_star.setCollisionChecker(checker.get());
  auto ctx = a_star.getContext();

  nav2_smac_planner::NodeLattice node(49, ctx);

  // Setting initial robot pose to (1.0, 1.0, 0.0)
  node.pose.x = 20;
  node.pose.y = 20;
  node.pose.theta = 0;

  // initialize direction change index
  unsigned int direction_change_index = 0;
  // Test that the node is valid though all motion primitives poses for custom footprint
  nav2_smac_planner::MotionPrimitivePtrs motion_primitives =
    ctx->motion_table.getMotionPrimitives(&node, direction_change_index);
  EXPECT_GT(motion_primitives.size(), 0u);
  for (unsigned int i = 0; i < motion_primitives.size(); i++) {
    EXPECT_EQ(node.isNodeValid(true, checker.get(), motion_primitives[i], false), true);
    EXPECT_EQ(node.isNodeValid(true, checker.get(), motion_primitives[i], true), true);
  }

  delete costmap;
}

TEST(NodeLatticeTest, test_rotation_in_place_checks_swept_corners)
{
  auto lnode = std::make_shared<nav2::LifecycleNode>("test");
  nav2_smac_planner::SearchInfo info;
  info.minimum_turning_radius = 0.5;
  info.lattice_filepath = nav2::get_package_share_directory("nav2_smac_planner") +
    "/sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json";
  nav2_smac_planner::AStarAlgorithm<nav2_smac_planner::NodeLattice> a_star(
    nav2_smac_planner::MotionModel::STATE_LATTICE, info);
  int max_iterations = 10000;
  int terminal_checking_interval = 5000;
  a_star.initialize(
    false, max_iterations, std::numeric_limits<int>::max(), terminal_checking_interval, 120.0, 401,
    16);

  nav2_costmap_2d::Costmap2D costmap(80, 80, 0.05, 0.0, 0.0, 0);
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>();
  costmap_ros->on_configure(rclcpp_lifecycle::State());
  *costmap_ros->getCostmap() = costmap;
  nav2_smac_planner::GridCollisionChecker checker(costmap_ros, 72, lnode);

  // Long and thin, so that it only touches the obstacle midway through the rotation
  nav2_costmap_2d::Footprint footprint;
  for (const auto & [x, y] : std::vector<std::pair<double, double>>{
    {1.0, 0.05}, {1.0, -0.05}, {-0.1, -0.05}, {-0.1, 0.05}})
  {
    geometry_msgs::msg::Point p;
    p.x = x;
    p.y = y;
    footprint.push_back(p);
  }
  checker.setFootprint(footprint, false, 0.0);
  a_star.setCollisionChecker(&checker);
  auto ctx = a_star.getContext();

  nav2_smac_planner::NodeLattice start(0, ctx);
  start.pose = nav2_smac_planner::NodeLattice::Coordinates(20.5, 20.5, 0.0);
  unsigned int direction_change_index = 0;
  auto primitives = ctx->motion_table.getMotionPrimitives(&start, direction_change_index);
  int rotations = 0;
  for (auto * primitive : primitives) {
    if (primitive->trajectory_length > 1e-4) {
      continue;
    }
    ++rotations;
    const double from = ctx->motion_table.getAngleFromBin(primitive->start_angle);
    const double to = ctx->motion_table.getAngleFromBin(primitive->end_angle);
    const double middle = from + std::remainder(to - from, 2.0 * M_PI) / 2.0;
    const unsigned int mx = 20.5 + 18.0 * std::cos(middle), my = 20.5 + 18.0 * std::sin(middle);

    nav2_smac_planner::NodeLattice free(1, ctx), blocked(1, ctx);
    free.pose = blocked.pose = nav2_smac_planner::NodeLattice::Coordinates(
      20.5, 20.5, primitive->end_angle);
    EXPECT_TRUE(free.isNodeValid(false, &checker, primitive, false));
    costmap_ros->getCostmap()->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
    // Valid at the end of the rotation, but not on the way
    EXPECT_FALSE(
      checker.inCollision(20.5, 20.5, static_cast<float>(
        std::fmod(to + 2.0 * M_PI, 2.0 * M_PI) / (2.0 * M_PI / 72.0)), false));
    EXPECT_FALSE(blocked.isNodeValid(false, &checker, primitive, false));

    // Same when the node was checked before without the rotation, like the goal is. The node stays
    // valid, since it can be reached in other ways
    nav2_smac_planner::NodeLattice goal(1, ctx);
    goal.pose = blocked.pose;
    EXPECT_TRUE(goal.isNodeValid(false, &checker));
    EXPECT_FALSE(goal.isNodeValid(false, &checker, primitive, false));
    EXPECT_TRUE(goal.isNodeValid(false, &checker));
    costmap_ros->getCostmap()->setCost(mx, my, nav2_costmap_2d::FREE_SPACE);
  }
  EXPECT_EQ(rotations, 2);
}

TEST(NodeLatticeTest, test_node_lattice_traversal_costs)
{
  auto node = std::make_shared<nav2::LifecycleNode>("test");
  std::string pkg_share_dir = nav2::get_package_share_directory("nav2_smac_planner");
  std::string filePath =
    pkg_share_dir +
    "/sample_primitives/5cm_resolution/0.5m_turning_radius/ackermann" +
    "/output.json";

  nav2_smac_planner::SearchInfo info;
  info.change_penalty = 0.1;
  info.use_quadratic_cost_penalty = true;
  info.non_straight_penalty = 1.1;
  info.reverse_penalty = 2.0;
  info.minimum_turning_radius = 8;  // 0.4m/5cm resolution costmap
  info.cost_penalty = 1.7;
  info.retrospective_penalty = 0.1;
  info.lattice_filepath = filePath;
  info.cache_obstacle_heuristic = true;
  info.allow_reverse_expansion = true;
  info.rotation_penalty = 5.0;

  nav2_smac_planner::AStarAlgorithm<nav2_smac_planner::NodeLattice> a_star(
    nav2_smac_planner::MotionModel::STATE_LATTICE, info);
  int max_iterations = 10000;
  int terminal_checking_interval = 5000;
  double max_planning_time = 120.0;
  unsigned int angle_quantization = 16;

  a_star.initialize(
    false, max_iterations,
    std::numeric_limits<int>::max(), terminal_checking_interval, max_planning_time, 401,
    angle_quantization);

  nav2_costmap_2d::Costmap2D * costmapA = new nav2_costmap_2d::Costmap2D(
    10, 10, 0.05, 0.0, 0.0, 0);

  for (unsigned int x = 4; x <= 6; x++) {
    for (unsigned int y = 4; y <= 6; y++) {
      costmapA->setCost(x, y, 253);
    }
  }

  // Convert raw costmap into a costmap ros object
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>();
  costmap_ros->on_configure(rclcpp_lifecycle::State());
  auto costmap = costmap_ros->getCostmap();
  *costmap = *costmapA;

  std::unique_ptr<nav2_smac_planner::GridCollisionChecker> checker =
    std::make_unique<nav2_smac_planner::GridCollisionChecker>(costmap_ros, angle_quantization,
    node);
  checker->setFootprint(nav2_costmap_2d::Footprint(), true, 0.0);
  a_star.setCollisionChecker(checker.get());
  auto ctx = a_star.getContext();

  // test construction
  nav2_smac_planner::NodeLattice testA(49, ctx);
  nav2_smac_planner::NodeLattice testB(49, ctx);
  EXPECT_TRUE(std::isnan(testA.getCost()));

  // test node valid and cost
  testA.pose.x = 5;
  testA.pose.y = 5;
  testA.pose.theta = 0;
  EXPECT_EQ(testA.isNodeValid(true, checker.get()), false);
  EXPECT_EQ(testA.getCost(), 253);

  // Get motion primitives for testing
  unsigned int direction_change_index = 0;
  nav2_smac_planner::MotionPrimitivePtrs testB_prims =
    ctx->motion_table.getMotionPrimitives(
    &testB, direction_change_index);
  nav2_smac_planner::MotionPrimitivePtrs testA_prims =
    ctx->motion_table.getMotionPrimitives(
    &testA, direction_change_index);

  testB.setMotionPrimitive(testB_prims[0]);
  testA.setMotionPrimitive(testA_prims[0]);
  float cost1 = testB.getTraversalCost(&testA);
  EXPECT_NEAR(cost1, 37.288f, 0.1);

  testA.setMotionPrimitive(testA_prims[1]);
  float cost2 = testB.getTraversalCost(&testA);
  EXPECT_NEAR(cost2, 21.17f, 0.1);

  testA.setMotionPrimitive(testA_prims[2]);
  float cost3 = testB.getTraversalCost(&testA);
  EXPECT_NEAR(cost3, 7.84f, 0.1);

  // check direction change penalty only applies when inverting direction of travel
  // (change penalty disabled to isolate it from steering direction changes)
  ctx->motion_table.change_penalty = 0.0;
  testA.backwards(true);
  float cost_reverse = testB.getTraversalCost(&testA);
  ctx->motion_table.direction_change_penalty = 1.0;
  float cost_reverse_change = testB.getTraversalCost(&testA);
  EXPECT_GT(cost_reverse_change, cost_reverse);
  testB.backwards(true);
  EXPECT_NEAR(testB.getTraversalCost(&testA), cost_reverse, 0.01);
  testA.backwards(false);
  EXPECT_NEAR(testB.getTraversalCost(&testA), cost_reverse_change / 2.0, 0.01);
  // no previous direction of travel from the start node
  nav2_smac_planner::NodeLattice testStart(49, ctx);
  testStart.backwards(true);
  EXPECT_NEAR(
    testStart.getTraversalCost(&testA), testA.getMotionPrimitive()->trajectory_length /
    ctx->motion_table.lattice_metadata.grid_resolution, 1e-3);
  ctx->motion_table.direction_change_penalty = 0.0;
  testA.backwards(false);
  testB.backwards(false);

  // check change penalty applies to steering direction changes, inverted when reversing
  nav2_smac_planner::MotionPrimitive * left = nullptr, * right = nullptr;
  for (auto & prim : testA_prims) {
    if (prim->arc_length > 0.001) {
      (prim->left_turn ? left : right) = prim;
    }
  }
  auto isChangePenalized = [&]() {
      ctx->motion_table.change_penalty = 0.0;
      const float cost = testB.getTraversalCost(&testA);
      ctx->motion_table.change_penalty = 1.0;
      return testB.getTraversalCost(&testA) > cost + 1e-3;
    };
  testB.setMotionPrimitive(left);
  testA.setMotionPrimitive(left);
  EXPECT_FALSE(isChangePenalized());
  testA.setMotionPrimitive(right);
  EXPECT_TRUE(isChangePenalized());
  testA.backwards(true);  // reversing a right turning primitive steers left
  EXPECT_FALSE(isChangePenalized());
  testA.setMotionPrimitive(left);
  EXPECT_TRUE(isChangePenalized());
  ctx->motion_table.change_penalty = 0.1;
  testA.backwards(false);

  // will throw because never collision checked testB
  EXPECT_THROW(testA.getTraversalCost(&testB), std::runtime_error);
  delete costmapA;
}


TEST(NodeLatticeTest, test_omni_selects_se2_state_space)
{
  std::string pkg_share_dir = nav2::get_package_share_directory("nav2_smac_planner");
  std::string filePath =
    pkg_share_dir +
    "/sample_primitives/5cm_resolution/0.5m_turning_radius/omni" +
    "/output.json";

  nav2_smac_planner::SearchInfo info;
  info.minimum_turning_radius = 0.5;
  info.non_straight_penalty = 1;
  info.change_penalty = 1;
  info.reverse_penalty = 1;
  info.cost_penalty = 1;
  info.retrospective_penalty = 0.0;
  info.lattice_filepath = filePath;
  info.allow_reverse_expansion = false;

  nav2_smac_planner::LatticeMotionTable motion_table;
  unsigned int size_x = 100;
  motion_table.initMotionModel(size_x, info);

  // Verify omni motion model selects SE2StateSpace
  EXPECT_EQ(motion_table.motion_model, nav2_smac_planner::MotionModel::OMNI);
  EXPECT_NE(
    dynamic_cast<ompl::base::SE2StateSpace *>(
      motion_table.state_space.get()),
    nullptr);
}

TEST(NodeLatticeTest, test_non_omni_selects_reeds_shepp)
{
  auto node = std::make_shared<nav2::LifecycleNode>("test");
  std::string pkg_share_dir = nav2::get_package_share_directory("nav2_smac_planner");
  std::string filePath =
    pkg_share_dir +
    "/sample_primitives/5cm_resolution/0.5m_turning_radius/ackermann" +
    "/output.json";

  nav2_smac_planner::SearchInfo info;
  info.minimum_turning_radius = 0.5;
  info.non_straight_penalty = 1;
  info.change_penalty = 1;
  info.reverse_penalty = 1;
  info.cost_penalty = 1;
  info.retrospective_penalty = 0.0;
  info.analytic_expansion_ratio = 1;
  info.lattice_filepath = filePath;
  info.cache_obstacle_heuristic = true;
  info.allow_reverse_expansion = true;

  nav2_smac_planner::AStarAlgorithm<nav2_smac_planner::NodeLattice> a_star(
    nav2_smac_planner::MotionModel::STATE_LATTICE, info);
  int max_iterations = 10000;
  int terminal_checking_interval = 5000;
  double max_planning_time = 120.0;
  unsigned int angle_quantization = 16;

  a_star.initialize(
    false, max_iterations,
    std::numeric_limits<int>::max(), terminal_checking_interval,
    max_planning_time, 401, angle_quantization);

  nav2_costmap_2d::Costmap2D costmapA(100, 100, 0.05, 0.0, 0.0, 0);
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>();
  costmap_ros->on_configure(rclcpp_lifecycle::State());
  auto costmap = costmap_ros->getCostmap();
  *costmap = costmapA;

  std::unique_ptr<nav2_smac_planner::GridCollisionChecker> checker =
    std::make_unique<nav2_smac_planner::GridCollisionChecker>(
    costmap_ros, 72, node);
  checker->setFootprint(nav2_costmap_2d::Footprint(), true, 0.0);
  a_star.setCollisionChecker(checker.get());
  auto ctx = a_star.getContext();

  // Verify non-omni (ackermann with reverse) selects Reeds-Shepp
  EXPECT_EQ(
    ctx->motion_table.motion_model,
    nav2_smac_planner::MotionModel::REEDS_SHEPP);
  EXPECT_NE(
    dynamic_cast<ompl::base::ReedsSheppStateSpace *>(
      ctx->motion_table.state_space.get()),
    nullptr);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);

  rclcpp::init(0, nullptr);

  int result = RUN_ALL_TESTS();

  rclcpp::shutdown();

  return result;
}
