// Copyright (c) 2021 Wyca Robotics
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

#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/parameter.hpp"
#include "rclcpp/parameter_client.hpp"
#include "rclcpp/utilities.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_ros_common/transform_manager.hpp"

class DynParamTestNode
{
public:
  DynParamTestNode() {}
  ~DynParamTestNode() {}
};

TEST(DynParamTestNode, testDynParamsSet)
{
  auto node = std::make_shared<nav2::LifecycleNode>("dyn_param_tester");
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("test_costmap");
  rclcpp::executors::SingleThreadedExecutor node_executor;
  node_executor.add_node(node->get_node_base_interface());
  rclcpp::executors::SingleThreadedExecutor costmap_executor;
  costmap_executor.add_node(costmap->get_node_base_interface());
  costmap->on_configure(rclcpp_lifecycle::State());

  // Set tf between default global_frame and robot_base_frame in order not to block in on_activate
  nav2::TransformManager::SharedPtr transform_manager_ =
    nav2::create_transform_manager(node, false);
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = node->get_clock()->now();
  t.header.frame_id = "map";
  t.child_frame_id = "base_link";
  transform_manager_->sendTransform(t);
  t.header.frame_id = "map";
  t.child_frame_id = "test_frame";
  transform_manager_->sendTransform(t);

  costmap->on_activate(rclcpp_lifecycle::State());

  auto parameter_client = std::make_shared<rclcpp::AsyncParametersClient>(
    costmap->get_node_base_interface(), costmap->get_node_topics_interface(),
    costmap->get_node_graph_interface(),
    costmap->get_node_services_interface());

  auto results1 = parameter_client->set_parameters_atomically(
  {
    rclcpp::Parameter("robot_radius", 1.234),
    rclcpp::Parameter("footprint_padding", 2.345),
    rclcpp::Parameter("transform_tolerance", 3.456),
    rclcpp::Parameter("publish_frequency", 4.567),
    rclcpp::Parameter("resolution", 5.678),
    rclcpp::Parameter("origin_x", 6.789),
    rclcpp::Parameter("origin_y", 7.891),
    rclcpp::Parameter("width", 2),
    rclcpp::Parameter("height", 3),
    rclcpp::Parameter(
      "footprint",
      "[[-0.325, -0.325], [-0.325, 0.325], [0.325, 0.325], [0.46, 0.0], [0.325, -0.325]]"),
    rclcpp::Parameter("robot_base_frame", "test_frame"),
  });

  // Try setting robot_base_frame to an invalid frame, should be rejected
  auto results2 = parameter_client->set_parameters_atomically(
  {
    rclcpp::Parameter("robot_base_frame", "wrong_test_frame"),
  });

  node_executor.spin_all(std::chrono::milliseconds(50));
  costmap_executor.spin_all(std::chrono::milliseconds(50));

  EXPECT_EQ(costmap->get_parameter("robot_radius").as_double(), 1.234);
  EXPECT_EQ(costmap->get_parameter("footprint_padding").as_double(), 2.345);
  EXPECT_EQ(costmap->get_parameter("transform_tolerance").as_double(), 3.456);
  EXPECT_EQ(costmap->get_parameter("publish_frequency").as_double(), 4.567);
  EXPECT_EQ(costmap->get_parameter("resolution").as_double(), 5.678);
  EXPECT_EQ(costmap->get_parameter("origin_x").as_double(), 6.789);
  EXPECT_EQ(costmap->get_parameter("origin_y").as_double(), 7.891);
  EXPECT_EQ(costmap->get_parameter("width").as_int(), 2);
  EXPECT_EQ(costmap->get_parameter("height").as_int(), 3);
  EXPECT_EQ(
    costmap->get_parameter("footprint").as_string(),
    "[[-0.325, -0.325], [-0.325, 0.325], [0.325, 0.325], [0.46, 0.0], [0.325, -0.325]]");
  EXPECT_EQ(costmap->get_parameter("robot_base_frame").as_string(), "test_frame");

  // Try setting publish frequency to 0, should be rejected
  auto results3 = parameter_client->set_parameters_atomically(
  {
    rclcpp::Parameter("publish_frequency", 0.0),
  });

  node_executor.spin_all(std::chrono::milliseconds(50));
  costmap_executor.spin_all(std::chrono::milliseconds(50));

  EXPECT_EQ(costmap->get_parameter("publish_frequency").as_double(), 4.567);

  // Try setting robot_radius to a negative value, should be rejected
  auto results4 = parameter_client->set_parameters_atomically(
  {
    rclcpp::Parameter("robot_radius", -1.0),
  });

  node_executor.spin_all(std::chrono::milliseconds(50));
  costmap_executor.spin_all(std::chrono::milliseconds(50));

  EXPECT_EQ(costmap->get_parameter("robot_radius").as_double(), 1.234);

  // Try setting width and height to 0, should be rejected
  auto results5 = parameter_client->set_parameters_atomically(
  {
    rclcpp::Parameter("width", 0),
    rclcpp::Parameter("height", 0),
  });

  node_executor.spin_all(std::chrono::milliseconds(50));
  costmap_executor.spin_all(std::chrono::milliseconds(50));

  EXPECT_EQ(costmap->get_parameter("width").as_int(), 2);
  EXPECT_EQ(costmap->get_parameter("height").as_int(), 3);

  costmap->on_deactivate(rclcpp_lifecycle::State());
  costmap->on_cleanup(rclcpp_lifecycle::State());
  costmap->on_shutdown(rclcpp_lifecycle::State());
}

TEST(DynParamTestNode, testDynFootprintReplacesRadius)
{
  auto node = std::make_shared<nav2::LifecycleNode>("dyn_footprint_tester");
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("test_footprint_costmap");
  costmap->on_configure(rclcpp_lifecycle::State());

  nav2::TransformManager::SharedPtr transform_manager_ =
    nav2::create_transform_manager(node, false);
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = node->get_clock()->now();
  t.header.frame_id = "map";
  t.child_frame_id = "base_link";
  transform_manager_->sendTransform(t);

  costmap->on_activate(rclcpp_lifecycle::State());

  // No footprint configured, so the robot radius is used
  ASSERT_TRUE(costmap->getUseRadius());

  const std::string footprint =
    "[[-0.325, -0.325], [-0.325, 0.325], [0.325, 0.325], [0.46, 0.0], [0.325, -0.325]]";
  ASSERT_TRUE(costmap->set_parameter(rclcpp::Parameter("footprint", footprint)).successful);
  EXPECT_FALSE(costmap->getUseRadius());
  EXPECT_EQ(costmap->getUnpaddedRobotFootprint().size(), 5u);

  // Setting the radius afterwards switches back to it
  ASSERT_TRUE(costmap->set_parameter(rclcpp::Parameter("robot_radius", 0.5)).successful);
  EXPECT_TRUE(costmap->getUseRadius());
  EXPECT_EQ(
    costmap->getUnpaddedRobotFootprint().size(),
    nav2_costmap_2d::makeFootprintFromRadius(0.5).size());

  // And the footprint again replaces it
  ASSERT_TRUE(costmap->set_parameter(rclcpp::Parameter("footprint", footprint)).successful);
  EXPECT_FALSE(costmap->getUseRadius());
  EXPECT_EQ(costmap->getUnpaddedRobotFootprint().size(), 5u);

  costmap->on_deactivate(rclcpp_lifecycle::State());
  costmap->on_cleanup(rclcpp_lifecycle::State());
  costmap->on_shutdown(rclcpp_lifecycle::State());
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);

  rclcpp::init(0, nullptr);

  int result = RUN_ALL_TESTS();

  rclcpp::shutdown();

  return result;
}
