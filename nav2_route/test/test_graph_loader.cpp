// Copyright (c) 2025, Joshua Wallace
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

#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "gtest/gtest.h"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/parameter_value.hpp"
#include "rclcpp/rate.hpp"
#include "rclcpp/utilities.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav2_ros_common/node_utils.hpp"
#include "nav2_ros_common/rate.hpp"
#include "nav2_route/graph_loader.hpp"
#include "nav2_ros_common/transform_manager.hpp"


using namespace nav2_route; //NOLINT

TEST(GraphLoader, test_invalid_plugin)
{
  auto node = std::make_shared<nav2::LifecycleNode>("graph_loader_test");
  auto transform_manager = nav2::create_transform_manager(node);
  std::string frame = "map";

  nav2::declare_parameter_if_not_declared(
    node, "graph_filepath", rclcpp::ParameterValue(
      nav2::get_package_share_directory("nav2_route") +
      "/graphs/aws_graph.geojson"));

  // Set dummy parameter
  std::string default_plugin = "nav2_route::Dummy";
  nav2::declare_parameter_if_not_declared(
    node, "graph_file_loader", rclcpp::ParameterValue(default_plugin));

  EXPECT_THROW(GraphLoader graph_loader(node, transform_manager, frame),
    pluginlib::PluginlibException);
}

TEST(GraphLoader, test_api)
{
  auto node = std::make_shared<nav2::LifecycleNode>("graph_loader_test");
  auto transform_manager = nav2::create_transform_manager(node);
  std::string frame = "map";

  nav2::declare_parameter_if_not_declared(
    node, "graph_filepath", rclcpp::ParameterValue(
      nav2::get_package_share_directory("nav2_route") +
      "/graphs/aws_graph.geojson"));

  GraphLoader graph_loader(node, transform_manager, frame);

  Graph graph;
  GraphToIDMap graph_to_id_map;
  std::string filepath;
  EXPECT_TRUE(graph_loader.loadGraphFromParameter(graph, graph_to_id_map));
  EXPECT_FALSE(graph_loader.loadGraphFromFile(graph, graph_to_id_map, filepath));
}

TEST(GraphLoader, test_transformation_api)
{
  auto node = std::make_shared<nav2::LifecycleNode>("graph_loader_test");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  auto transform_manager = nav2::create_transform_manager(node);

  std::string frame = "map";

  nav2::declare_parameter_if_not_declared(
    node, "graph_filepath", rclcpp::ParameterValue(
      nav2::get_package_share_directory("nav2_route") +
      "/graphs/aws_graph.geojson"));

  GraphLoader graph_loader(node, transform_manager, frame);

  // Test with a file that now works
  Graph graph;
  GraphToIDMap graph_to_id_map;
  std::string filepath;
  filepath =
    nav2::get_package_share_directory("nav2_route") +
    "/graphs/aws_graph.geojson";
  EXPECT_TRUE(graph_loader.loadGraphFromFile(graph, graph_to_id_map, filepath));

  // Test with another frame, should transform
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = "map_test";
  transform.header.stamp = node->now();
  transform.transform.rotation.w = 1.0;
  transform.transform.translation.x = 1.0;
  transform_manager->sendStaticTransform(transform);
  rclcpp::WallRate(1).sleep();
  transform_manager->sendStaticTransform(transform);
  executor.spin_all(std::chrono::milliseconds(50));

  graph[0].coords.frame_id = "map_test";
  EXPECT_EQ(graph[0].coords.frame_id, "map_test");
  double or_coord = graph[0].coords.x;
  EXPECT_TRUE(graph_loader.transformGraph(graph));
  EXPECT_EQ(graph[0].coords.frame_id, "map");
  EXPECT_NE(graph[0].coords.x, or_coord);

  // Test failing to do so because no frame exists
  graph[0].coords.frame_id = "map_test2";
  EXPECT_EQ(graph[0].coords.frame_id, "map_test2");
  or_coord = graph[0].coords.x;
  EXPECT_FALSE(graph_loader.transformGraph(graph));
  EXPECT_EQ(graph[0].coords.frame_id, "map_test2");
  EXPECT_EQ(graph[0].coords.x, or_coord);
}

TEST(GraphLoader, test_waits_for_transform)
{
  auto node = std::make_shared<nav2::LifecycleNode>("graph_loader_wait_test");
  auto transform_manager = nav2::create_transform_manager(node);
  GraphLoader graph_loader(node, transform_manager, "map");

  Graph graph(1);
  graph[0].coords.frame_id = "graph_frame";
  graph[0].coords.x = 2.0;

  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = "graph_frame";
  transform.transform.translation.x = 1.0;

  // Deliver TF after the lookup starts, without depending on DDS discovery timing.
  std::thread delivery([&]() {
      std::this_thread::sleep_for(std::chrono::milliseconds(250));
      EXPECT_TRUE(transform_manager->getRawBuffer()->setTransform(transform, "test", true));
    });
  EXPECT_TRUE(graph_loader.transformGraph(graph));
  delivery.join();

  EXPECT_EQ(graph[0].coords.frame_id, "map");
  EXPECT_FLOAT_EQ(graph[0].coords.x, 3.0);
}

TEST(GraphLoader, test_transformation_api2)
{
  auto node = std::make_shared<nav2::LifecycleNode>("graph_loader_test");
  auto transform_manager = nav2::create_transform_manager(node);

  std::string frame = "map";

  nav2::declare_parameter_if_not_declared(
    node, "graph_filepath", rclcpp::ParameterValue(
      nav2::get_package_share_directory("nav2_route") +
      "/test/test_graphs/no_frame.json"));

  GraphLoader graph_loader(node, transform_manager, frame);

  // Test with a file that has unknown frames that cannot be transformed
  Graph graph;
  GraphToIDMap graph_to_id_map;
  EXPECT_FALSE(graph_loader.loadGraphFromParameter(graph, graph_to_id_map));
  std::string filepath = nav2::get_package_share_directory("nav2_route") +
    "/test/test_graphs/no_frame.json";
  EXPECT_FALSE(graph_loader.loadGraphFromFile(graph, graph_to_id_map, filepath));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
