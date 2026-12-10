// Copyright (c) 2020 Samsung Research Russia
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

#include <gtest/gtest.h>

#include <string>
#include <memory>

#include "rclcpp/exceptions.hpp"
#include "rclcpp/parameter_value.hpp"
#include "rclcpp/utilities.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_ros_common/transform_manager.hpp"

class LayerWrapper : public nav2_costmap_2d::Layer
{
  void reset() {}
  void updateBounds(double, double, double, double *, double *, double *, double *) {}
  void updateCosts(nav2_costmap_2d::Costmap2D &, int, int, int, int) {}
  bool isClearable() {return false;}
};

TEST(DeclareParameter, useValidParameter)
{
  LayerWrapper layer;
  nav2::LifecycleNode::SharedPtr node =
    std::make_shared<nav2::LifecycleNode>("test_node");
  nav2::TransformManager transform_manager(node, false);
  nav2_costmap_2d::LayeredCostmap layers("frame", false, false);

  layer.initialize(&layers, "test_layer", &transform_manager, node, nullptr);

  node->declare_parameter("test_layer.test1", rclcpp::ParameterValue("test_val1"));
  try {
    std::string val = node->get_parameter("test_layer.test1").as_string();
    EXPECT_EQ(val, "test_val1");
  } catch (rclcpp::exceptions::ParameterNotDeclaredException & ex) {
    FAIL() << "test_layer.test1 parameter is not set";
  }
}

TEST(DeclareParameter, useInvalidParameter)
{
  LayerWrapper layer;
  nav2::LifecycleNode::SharedPtr node =
    std::make_shared<nav2::LifecycleNode>("test_node");
  nav2::TransformManager transform_manager(node, false);
  nav2_costmap_2d::LayeredCostmap layers("frame", false, false);

  layer.initialize(&layers, "test_layer", &transform_manager, node, nullptr);

  node->declare_parameter("test_layer.test2", rclcpp::PARAMETER_STRING);
  try {
    std::string val = node->get_parameter("test_layer.test2").as_string();
    FAIL() << "Incorrectly handling test_layer.test2 parameter which was not set";
  } catch (rclcpp::exceptions::ParameterUninitializedException & ex) {
    SUCCEED();
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);

  rclcpp::init(0, nullptr);

  int result = RUN_ALL_TESTS();

  rclcpp::shutdown();

  return result;
}
