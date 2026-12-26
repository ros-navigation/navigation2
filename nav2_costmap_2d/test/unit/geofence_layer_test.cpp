// Copyright (c) 2026, Aniruddh Yelluri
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

#include <latch>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/geofence_layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav2_ros_common/transform_manager.hpp"

class TestableGeofenceLayer : public nav2_costmap_2d::GeofenceLayer
{
public:
  using GeofenceLayer::setFenceCallback;

  void matchSize() override
  {
    GeofenceLayer::matchSize();
    ++resize_count;
  }

  unsigned int resize_count{0};
};

std::shared_ptr<nav2_msgs::srv::SetFence::Request> makeFenceRequest(
  const std::string & frame_id,
  const std::vector<std::pair<float, float>> & vertices)
{
  auto request = std::make_shared<nav2_msgs::srv::SetFence::Request>();
  request->fence.header.frame_id = frame_id;
  for (const auto & [x, y] : vertices) {
    geometry_msgs::msg::Point32 point;
    point.x = x;
    point.y = y;
    request->fence.polygon.points.push_back(point);
  }
  return request;
}

class GeofenceLayerTest : public ::testing::Test
{
protected:
  GeofenceLayerTest()
  : layers_("map", false, false)
  {
    node_ = std::make_shared<nav2::LifecycleNode>("geofence_layer_test");
    node_->declare_parameter("transform_tolerance", 0.0);
    layers_.resizeMap(10, 10, 1.0, 0.0, 0.0);
    transform_manager_ = nav2::create_transform_manager(node_, false);
    geofence_ = std::make_shared<TestableGeofenceLayer>();
    layers_.addPlugin(geofence_);
    geofence_->initialize(&layers_, "geofence", transform_manager_.get(), node_, nullptr);
    geofence_->activate();
  }

  void TearDown() override
  {
    geofence_->deactivate();
  }

  void setFence(const std::vector<std::pair<float, float>> & vertices)
  {
    auto response = std::make_shared<nav2_msgs::srv::SetFence::Response>();
    geofence_->setFenceCallback(makeFenceRequest("map", vertices), response);
    ASSERT_TRUE(response->success) << response->message;
  }

  void updateMap()
  {
    layers_.updateMap(5.0, 5.0, 0.0);
  }

  nav2_costmap_2d::Costmap2D * costmap()
  {
    return layers_.getCostmap();
  }

  std::shared_ptr<nav2::LifecycleNode> node_;
  nav2::TransformManager::SharedPtr transform_manager_;
  nav2_costmap_2d::LayeredCostmap layers_;
  std::shared_ptr<TestableGeofenceLayer> geofence_;
};

TEST_F(GeofenceLayerTest, LeavesCostmapUnchangedWithoutFence)
{
  EXPECT_TRUE(geofence_->isCurrent());
  updateMap();
  EXPECT_EQ(costmap()->getCost(4, 4), nav2_costmap_2d::FREE_SPACE);
}

TEST_F(GeofenceLayerTest, SnapsOutwardAndPreservesResolution)
{
  layers_.resizeMap(10, 10, 0.5, 0.0, 0.0);
  setFence({{-1.25f, -0.25f}, {4.25f, 0}, {0, 2.5f}});
  EXPECT_EQ(costmap()->getSizeInCellsX(), 10u);
  EXPECT_FALSE(geofence_->isCurrent());
  updateMap();
  EXPECT_TRUE(geofence_->isCurrent());
  EXPECT_DOUBLE_EQ(costmap()->getOriginX(), -1.5);
  EXPECT_DOUBLE_EQ(costmap()->getOriginY(), -0.5);
  EXPECT_DOUBLE_EQ(costmap()->getResolution(), 0.5);
  EXPECT_EQ(costmap()->getSizeInCellsX(), 12u);
  EXPECT_EQ(costmap()->getSizeInCellsY(), 6u);
  EXPECT_EQ(costmap()->getCost(0, 0), nav2_costmap_2d::FREE_SPACE);
}

TEST_F(GeofenceLayerTest, ResizesOnlyWhenGeometryChanges)
{
  setFence({{0, 0}, {20, 0}, {0, 20}});
  updateMap();
  EXPECT_EQ(costmap()->getSizeInCellsX(), 20u);
  setFence({{2, 2}, {8, 2}, {8, 8}});
  updateMap();
  EXPECT_EQ(costmap()->getSizeInCellsX(), 6u);
  setFence({{3, 2}, {9, 2}, {9, 8}});
  updateMap();
  EXPECT_DOUBLE_EQ(costmap()->getOriginX(), 3.0);
  EXPECT_EQ(geofence_->resize_count, 3u);

  setFence({{3, 2}, {9, 8}, {3, 8}});
  updateMap();
  updateMap();
  EXPECT_EQ(geofence_->resize_count, 3u);
  EXPECT_TRUE(geofence_->isCurrent());
}

TEST_F(GeofenceLayerTest, KeepsLatestValidRequest)
{
  setFence({{0, 0}, {20, 0}, {0, 20}});
  setFence({{1, 1}, {7, 1}, {7, 7}});
  const float nan = std::numeric_limits<float>::quiet_NaN();
  for (const auto & request : {
    makeFenceRequest("map", {}),
    makeFenceRequest("map", {{0, 0}, {1, 1}}),
    makeFenceRequest("map", {{0, 1}, {0, 2}, {0, 3}}),
    makeFenceRequest("map", {{0, 0}, {nan, 1}, {1, 0}}),
    makeFenceRequest("map", {{0, 0}, {20000, 0}, {0, 20000}}),
    makeFenceRequest("missing", {{0, 0}, {1, 0}, {0, 1}})})
  {
    auto response = std::make_shared<nav2_msgs::srv::SetFence::Response>();
    geofence_->setFenceCallback(request, response);
    EXPECT_FALSE(response->success);
    EXPECT_FALSE(response->message.empty());
  }
  updateMap();
  EXPECT_EQ(geofence_->resize_count, 1u);
  EXPECT_EQ(costmap()->getSizeInCellsX(), 6u);
  EXPECT_DOUBLE_EQ(costmap()->getOriginX(), 1.0);
}

TEST_F(GeofenceLayerTest, UsesResolutionAtUpdateTime)
{
  setFence({{0, 0}, {6, 0}, {0, 6}});
  layers_.resizeMap(10, 10, 0.25, 0.0, 0.0);
  updateMap();
  EXPECT_EQ(costmap()->getSizeInCellsX(), 24u);
  EXPECT_EQ(costmap()->getSizeInCellsY(), 24u);
  EXPECT_DOUBLE_EQ(costmap()->getResolution(), 0.25);
}

TEST_F(GeofenceLayerTest, ReappliesServiceFenceAtNewResolution)
{
  const rclcpp::Parameter polygon("geofence.fence_polygon", "[[0,0],[8,0],[0,8]]");
  ASSERT_TRUE(node_->set_parameter(polygon).successful);
  updateMap();
  setFence({{1, 2}, {7, 2}, {1, 6}});
  updateMap();
  ASSERT_EQ(costmap()->getSizeInCellsX(), 6u);
  ASSERT_FALSE(layers_.isSizeLocked());

  layers_.resizeMap(10, 14, 0.5, -1.0, -2.0);
  EXPECT_FALSE(geofence_->isCurrent());
  updateMap();
  EXPECT_EQ(costmap()->getSizeInCellsX(), 12u);
  EXPECT_EQ(costmap()->getSizeInCellsY(), 8u);
  EXPECT_DOUBLE_EQ(costmap()->getOriginX(), 1.0);
  EXPECT_DOUBLE_EQ(costmap()->getOriginY(), 2.0);
  EXPECT_DOUBLE_EQ(costmap()->getResolution(), 0.5);
  EXPECT_TRUE(geofence_->isCurrent());

  const auto count = geofence_->resize_count;
  updateMap();
  EXPECT_EQ(geofence_->resize_count, count);
}

TEST_F(GeofenceLayerTest, RecoversAfterResolutionExceedsBudget)
{
  setFence({{0, 0}, {100, 0}, {0, 100}});
  updateMap();
  ASSERT_EQ(costmap()->getSizeInCellsX(), 100u);
  layers_.resizeMap(10, 10, 0.01, 0.0, 0.0);
  updateMap();
  EXPECT_EQ(costmap()->getSizeInCellsX(), 10u);
  EXPECT_TRUE(geofence_->isCurrent());

  layers_.resizeMap(10, 10, 0.5, 0.0, 0.0);
  updateMap();
  EXPECT_EQ(costmap()->getSizeInCellsX(), 200u);
}

TEST_F(GeofenceLayerTest, IgnoresOneUlpOriginDifference)
{
  layers_.resizeMap(10, 10, 0.1, 0.3, 0.0);
  setFence({{0.31f, 0}, {1.29f, 0}, {0.31f, 1}});
  updateMap();
  EXPECT_EQ(geofence_->resize_count, 1u);
}

TEST_F(GeofenceLayerTest, RespectsSizeLock)
{
  setFence({{0, 0}, {20, 0}, {0, 20}});
  layers_.resizeMap(10, 10, 1.0, 0.0, 0.0, true);
  updateMap();
  EXPECT_TRUE(layers_.isSizeLocked());
  EXPECT_EQ(costmap()->getSizeInCellsX(), 10u);
  auto response = std::make_shared<nav2_msgs::srv::SetFence::Response>();
  geofence_->setFenceCallback(makeFenceRequest("map", {{0, 0}, {20, 0}, {0, 20}}), response);
  EXPECT_FALSE(response->success);
}

TEST_F(GeofenceLayerTest, ValidatesDynamicPolygonBeforeApplying)
{
  const std::string name = "geofence.fence_polygon";
  EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter(name, "[[1,1],[8,1],[8,8]]")).successful);
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter(name, "[]")).successful);
  updateMap();
  EXPECT_EQ(costmap()->getSizeInCellsX(), 7u);
  EXPECT_FALSE(layers_.isSizeLocked());
  EXPECT_FALSE(geofence_->isClearable());
  geofence_->reset();
  updateMap();
  EXPECT_EQ(geofence_->resize_count, 1u);
}

TEST_F(GeofenceLayerTest, ParameterVetoPreservesPendingRequest)
{
  geofence_->deactivate();
  bool veto_called = false;
  auto veto = node_->add_on_set_parameters_callback(
    [&veto_called](const std::vector<rclcpp::Parameter> &) {
      veto_called = true;
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = false;
      return result;
    });
  geofence_->activate();
  setFence({{0, 0}, {6, 0}, {0, 6}});
  const std::string name = "geofence.fence_polygon";
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter(name, "[]")).successful);
  EXPECT_FALSE(veto_called);
  const rclcpp::Parameter polygon(name, "[[0,0],[8,0],[0,8]]");
  EXPECT_FALSE(node_->set_parameter(polygon).successful);
  EXPECT_TRUE(veto_called);
  node_->remove_on_set_parameters_callback(veto.get());
  updateMap();
  EXPECT_EQ(costmap()->getSizeInCellsX(), 6u);
}

TEST_F(GeofenceLayerTest, DisablingPreservesPendingBounds)
{
  setFence({{0, 0}, {20, 0}, {0, 20}});
  EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter("geofence.enabled", false)).successful);
  auto response = std::make_shared<nav2_msgs::srv::SetFence::Response>();
  geofence_->setFenceCallback(makeFenceRequest("map", {{1, 1}, {6, 1}, {1, 6}}), response);
  EXPECT_FALSE(response->success);
  EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter("geofence.enabled", true)).successful);
  updateMap();
  EXPECT_EQ(costmap()->getSizeInCellsX(), 20u);
  EXPECT_TRUE(geofence_->isCurrent());
}

TEST_F(GeofenceLayerTest, DefersExternalResizeWhileDisabled)
{
  setFence({{1, 1}, {7, 1}, {1, 7}});
  updateMap();
  ASSERT_EQ(costmap()->getSizeInCellsX(), 6u);

  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("geofence.enabled", false)).successful);
  layers_.resizeMap(20, 20, 0.5, 0.0, 0.0);
  updateMap();
  EXPECT_EQ(costmap()->getSizeInCellsX(), 20u);
  EXPECT_TRUE(geofence_->isCurrent());

  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("geofence.enabled", true)).successful);
  updateMap();
  EXPECT_EQ(costmap()->getSizeInCellsX(), 12u);
  EXPECT_DOUBLE_EQ(costmap()->getOriginX(), 1.0);
  EXPECT_DOUBLE_EQ(costmap()->getResolution(), 0.5);
}

TEST_F(GeofenceLayerTest, UsesGlobalFrameTransform)
{
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.header.stamp = node_->now();
  transform.child_frame_id = "base_link";
  transform.transform.translation.x = 2.0;
  transform.transform.translation.y = 2.0;
  transform.transform.rotation.w = 1.0;
  ASSERT_TRUE(transform_manager_->getRawBuffer()->setTransform(transform, "test", false));

  auto request = makeFenceRequest("base_link", {{0, 0}, {4, 0}, {4, 4}, {0, 4}});
  auto response = std::make_shared<nav2_msgs::srv::SetFence::Response>();
  request->fence.header.stamp = transform.header.stamp;
  ++transform.header.stamp.sec;
  transform.transform.translation.x = 5.0;
  ASSERT_TRUE(transform_manager_->getRawBuffer()->setTransform(transform, "test", false));
  geofence_->setFenceCallback(request, response);
  ASSERT_TRUE(response->success) << response->message;
  updateMap();
  EXPECT_DOUBLE_EQ(costmap()->getOriginX(), 2.0);
  EXPECT_DOUBLE_EQ(costmap()->getOriginY(), 2.0);
  EXPECT_EQ(costmap()->getSizeInCellsX(), 4u);

  request->fence.header.stamp = builtin_interfaces::msg::Time{};
  geofence_->setFenceCallback(request, response);
  ASSERT_TRUE(response->success);
  updateMap();
  EXPECT_DOUBLE_EQ(costmap()->getOriginX(), 5.0);
}

TEST_F(GeofenceLayerTest, AppliesServiceRequestOnNextUpdate)
{
  using namespace std::chrono_literals;
  auto client_node = std::make_shared<rclcpp::Node>("geofence_client");
  auto client = client_node->create_client<nav2_msgs::srv::SetFence>("geofence/set_fence");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_->get_node_base_interface());
  executor.add_node(client_node);
  ASSERT_TRUE(client->wait_for_service(5s));
  auto request = makeFenceRequest("map", {{1, 1}, {7, 1}, {1, 7}});
  geofence_->deactivate();
  auto inactive = client->async_send_request(request);
  ASSERT_EQ(executor.spin_until_future_complete(inactive, 5s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_FALSE(inactive.get()->success);
  geofence_->activate();
  auto future = client->async_send_request(request);
  ASSERT_EQ(executor.spin_until_future_complete(future, 5s), rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_TRUE(future.get()->success);
  EXPECT_EQ(costmap()->getSizeInCellsX(), 10u);
  updateMap();
  EXPECT_EQ(costmap()->getSizeInCellsX(), 6u);
}

TEST_F(GeofenceLayerTest, DeactivationPreservesAcceptedFence)
{
  setFence({{1, 1}, {7, 1}, {1, 7}});
  geofence_->deactivate();
  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("geofence.enabled", false)).successful);
  EXPECT_TRUE(geofence_->isCurrent());
  auto response = std::make_shared<nav2_msgs::srv::SetFence::Response>();
  geofence_->setFenceCallback(makeFenceRequest("map", {{0, 0}, {5, 0}, {0, 5}}), response);
  EXPECT_FALSE(response->success);
  geofence_->activate();
  EXPECT_FALSE(geofence_->isEnabled());
  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("geofence.enabled", true)).successful);
  updateMap();
  EXPECT_EQ(costmap()->getSizeInCellsX(), 6u);
  setFence({{0, 0}, {8, 0}, {0, 8}});
  updateMap();
  EXPECT_EQ(costmap()->getSizeInCellsX(), 8u);
}

TEST_F(GeofenceLayerTest, KeepsPreviousFenceAfterInvalidInactiveChange)
{
  setFence({{1, 1}, {7, 1}, {1, 7}});
  updateMap();
  for (const auto * polygon : {"[]", "[[0,0],[5000,0],[0,5000]]"}) {
    SCOPED_TRACE(polygon);
    geofence_->deactivate();
    const rclcpp::Parameter invalid("geofence.fence_polygon", polygon);
    ASSERT_TRUE(node_->set_parameter(invalid).successful);
    ASSERT_NO_THROW(geofence_->activate());
    layers_.resizeMap(10, 10, 1.0, 0.0, 0.0);
    updateMap();
    EXPECT_EQ(costmap()->getSizeInCellsX(), 6u);
    EXPECT_DOUBLE_EQ(costmap()->getOriginX(), 1.0);
    EXPECT_FALSE(node_->set_parameter(invalid).successful);
  }
}

TEST_F(GeofenceLayerTest, IgnoresInvalidInactiveChangeWithoutFence)
{
  geofence_->deactivate();
  const std::string name = "geofence.fence_polygon";
  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter(name, "[]")).successful);
  ASSERT_NO_THROW(geofence_->activate());
  updateMap();
  EXPECT_EQ(geofence_->resize_count, 0u);
  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter(name, "[[0,0],[7,0],[0,7]]")).successful);
  updateMap();
  EXPECT_EQ(costmap()->getSizeInCellsX(), 7u);
}

TEST_F(GeofenceLayerTest, ReloadsPolygonChangedWhileInactive)
{
  geofence_->deactivate();
  const rclcpp::Parameter polygon("geofence.fence_polygon", "[[1,1],[8,1],[1,8]]");
  EXPECT_TRUE(node_->set_parameter(polygon).successful);
  geofence_->activate();
  updateMap();
  EXPECT_EQ(costmap()->getSizeInCellsX(), 7u);
  setFence({{0, 0}, {6, 0}, {0, 6}});
  updateMap();
  geofence_->deactivate();
  geofence_->activate();
  updateMap();
  EXPECT_EQ(costmap()->getSizeInCellsX(), 6u);
}

TEST_F(GeofenceLayerTest, ValidatesEnabledAndPolygonTogether)
{
  const rclcpp::Parameter polygon("geofence.fence_polygon", "[[0,0],[8,0],[0,8]]");
  const rclcpp::Parameter disable("geofence.enabled", false);
  const rclcpp::Parameter enable("geofence.enabled", true);
  ASSERT_TRUE(node_->set_parameters_atomically({polygon, disable}).successful);
  updateMap();
  EXPECT_TRUE(geofence_->isCurrent());
  EXPECT_EQ(geofence_->resize_count, 0u);
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("geofence.fence_polygon", "[]")).successful);
  ASSERT_TRUE(node_->set_parameter(enable).successful);
  updateMap();
  EXPECT_EQ(costmap()->getSizeInCellsX(), 8u);
}

TEST_F(GeofenceLayerTest, RoundsOutwardAcrossCellEdges)
{
  const float below = std::nextafter(1.0f, 0.0f);
  const float above = std::nextafter(7.0f, 8.0f);
  setFence({{below, 1}, {above, 1}, {1, 7}});
  updateMap();
  EXPECT_DOUBLE_EQ(costmap()->getOriginX(), 0.0);
  EXPECT_EQ(costmap()->getSizeInCellsX(), 8u);
  EXPECT_EQ(costmap()->getSizeInCellsY(), 6u);
}

TEST_F(GeofenceLayerTest, UsesHalfOpenGridAtDecimalResolution)
{
  layers_.resizeMap(10, 10, 0.1, 0.0, 0.0);
  setFence({{0, 0}, {0.3f, 0}, {0, 0.5f}});
  updateMap();
  // Point32 stores 0.3f slightly above the third grid line.
  EXPECT_EQ(costmap()->getSizeInCellsX(), 4u);
  EXPECT_EQ(costmap()->getSizeInCellsY(), 5u);
  unsigned int x, y;
  EXPECT_TRUE(costmap()->worldToMap(0.3f, 0.4, x, y));
  EXPECT_FALSE(costmap()->worldToMap(0.0, 0.5, x, y));
}

TEST_F(GeofenceLayerTest, RejectsRequestsOverGridBudget)
{
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("geofence.max_cells", 1)).successful);
  auto response = std::make_shared<nav2_msgs::srv::SetFence::Response>();
  geofence_->setFenceCallback(makeFenceRequest("map", {{0, 0}, {4097, 0}, {0, 4096}}), response);
  EXPECT_FALSE(response->success);
  EXPECT_TRUE(geofence_->isCurrent());
}

TEST_F(GeofenceLayerTest, AcceptsRequestsDuringUpdates)
{
  std::latch start(2);
  auto writer = std::async(std::launch::async, [this, &start]() {
        start.arrive_and_wait();
        bool accepted = true;
        for (int i = 0; i < 100; ++i) {
          auto response = std::make_shared<nav2_msgs::srv::SetFence::Response>();
          const float end = 8.0f + i % 2;
          geofence_->setFenceCallback(
            makeFenceRequest("map", {{0, 0}, {end, 0}, {0, end}}), response);
          accepted &= response->success;
        }
        return accepted;
    });
  start.arrive_and_wait();
  for (int i = 0; i < 100; ++i) {
    updateMap();
    EXPECT_EQ(costmap()->getSizeInCellsX(), costmap()->getSizeInCellsY());
  }
  ASSERT_TRUE(writer.get());
  updateMap();
  EXPECT_TRUE(geofence_->isCurrent());
  EXPECT_EQ(costmap()->getSizeInCellsX(), 9u);
}

class TestCostLayer : public nav2_costmap_2d::Layer
{
public:
  void reset() override {}
  bool isClearable() override {return false;}
  void updateBounds(double, double, double, double *, double *, double *, double *) override {}

  void updateCosts(nav2_costmap_2d::Costmap2D & grid, int x0, int y0, int xn, int yn) override
  {
    EXPECT_EQ(x0, 0);
    EXPECT_EQ(y0, 0);
    ASSERT_EQ(xn, 8);
    ASSERT_EQ(yn, 6);
    grid.setCost(7, 5, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
};

TEST_F(GeofenceLayerTest, PreservesUnknownSpaceAndUpdatesFollowingLayer)
{
  nav2_costmap_2d::LayeredCostmap layers("map", false, true);
  layers.resizeMap(10, 10, 1.0, 0.0, 0.0);
  auto sizing = std::make_shared<TestableGeofenceLayer>();
  auto obstacle = std::make_shared<TestCostLayer>();
  layers.addPlugin(sizing);
  sizing->initialize(&layers, "sizing", transform_manager_.get(), node_, nullptr);
  sizing->activate();
  layers.addPlugin(obstacle);
  obstacle->initialize(&layers, "obstacle", transform_manager_.get(), node_, nullptr);
  auto response = std::make_shared<nav2_msgs::srv::SetFence::Response>();
  sizing->setFenceCallback(makeFenceRequest("map", {{0, 0}, {8, 0}, {0, 6}}), response);
  ASSERT_TRUE(response->success);
  layers.updateMap(1.0, 1.0, 0.0);
  EXPECT_EQ(layers.getCostmap()->getCost(0, 0), nav2_costmap_2d::NO_INFORMATION);
  EXPECT_EQ(layers.getCostmap()->getCost(7, 5), nav2_costmap_2d::LETHAL_OBSTACLE);
  layers.getCostmap()->setCost(1, 1, nav2_costmap_2d::LETHAL_OBSTACLE);
  sizing->setFenceCallback(makeFenceRequest("map", {{0, 0}, {8, 0}, {0, 6}}), response);
  ASSERT_TRUE(response->success);
  layers.updateMap(1.0, 1.0, 0.0);
  EXPECT_EQ(layers.getCostmap()->getCost(1, 1), nav2_costmap_2d::LETHAL_OBSTACLE);
  sizing->deactivate();
}

TEST_F(GeofenceLayerTest, RejectsSizingAfterAnotherPlugin)
{
  auto layer = std::make_shared<TestableGeofenceLayer>();
  layers_.addPlugin(layer);
  EXPECT_THROW(
    layer->initialize(&layers_, "second", transform_manager_.get(), node_, nullptr),
    std::runtime_error);
}

TEST(GeofenceLayerSizeTest, RejectsRollingCostmap)
{
  auto node = std::make_shared<nav2::LifecycleNode>("geofence_rolling_test");
  node->declare_parameter("transform_tolerance", 0.0);
  nav2_costmap_2d::LayeredCostmap layers("map", true, false);
  auto transform_manager = nav2::create_transform_manager(node, false);
  auto layer = std::make_shared<TestableGeofenceLayer>();
  layers.addPlugin(layer);
  EXPECT_THROW(
    layer->initialize(&layers, "geofence", transform_manager.get(), node, nullptr),
    std::runtime_error);
}

class GeofenceStartupTest : public ::testing::TestWithParam<bool> {};

TEST_P(GeofenceStartupTest, AppliesStartupFenceOnceEnabled)
{
  auto node = std::make_shared<nav2::LifecycleNode>("geofence_startup_test");
  node->declare_parameter("transform_tolerance", 0.0);
  node->declare_parameter("geofence.enabled", GetParam());
  node->declare_parameter("geofence.max_cells", 25);
  node->declare_parameter("geofence.fence_polygon", "[[2,2],[7,2],[7,7],[2,7]]");
  nav2_costmap_2d::LayeredCostmap layers("map", false, false);
  layers.resizeMap(10, 10, 1.0, 0.0, 0.0);
  auto transform_manager = nav2::create_transform_manager(node, false);
  auto layer = std::make_shared<TestableGeofenceLayer>();
  layers.addPlugin(layer);
  layer->initialize(&layers, "geofence", transform_manager.get(), node, nullptr);
  layer->activate();
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("geofence.max_cells", 30)).successful);
  layers.updateMap(0.0, 0.0, 0.0);
  if (!GetParam()) {
    EXPECT_EQ(layers.getCostmap()->getSizeInCellsX(), 10u);
    EXPECT_TRUE(layer->isCurrent());
    ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("geofence.enabled", true)).successful);
    layers.updateMap(0.0, 0.0, 0.0);
  }
  EXPECT_DOUBLE_EQ(layers.getCostmap()->getOriginX(), 2.0);
  EXPECT_EQ(layers.getCostmap()->getSizeInCellsX(), 5u);
  auto response = std::make_shared<nav2_msgs::srv::SetFence::Response>();
  layer->setFenceCallback(makeFenceRequest("map", {{0, 0}, {6, 0}, {0, 5}}), response);
  EXPECT_FALSE(response->success);
  layer->deactivate();
}

INSTANTIATE_TEST_SUITE_P(Enabled, GeofenceStartupTest, ::testing::Bool());

TEST_F(GeofenceLayerTest, RejectsInvalidCellBudget)
{
  node_->declare_parameter("limited.max_cells", 0);
  nav2_costmap_2d::LayeredCostmap layers("map", false, false);
  auto layer = std::make_shared<TestableGeofenceLayer>();
  layers.addPlugin(layer);
  EXPECT_THROW(
    layer->initialize(&layers, "limited", transform_manager_.get(), node_, nullptr),
    std::runtime_error);
}

TEST(GeofenceLayerStartupTest, ThrowsForInvalidFenceParameter)
{
  auto node = std::make_shared<nav2::LifecycleNode>("geofence_invalid_test");
  node->declare_parameter("transform_tolerance", 0.0);
  node->declare_parameter("geofence.fence_polygon", "not_a_valid_polygon");
  nav2_costmap_2d::LayeredCostmap layers("map", false, false);
  layers.resizeMap(10, 10, 1.0, 0.0, 0.0);
  auto transform_manager = nav2::create_transform_manager(node, false);
  auto layer = std::make_shared<TestableGeofenceLayer>();
  layers.addPlugin(layer);
  EXPECT_THROW(
    layer->initialize(&layers, "geofence", transform_manager.get(), node, nullptr),
    std::runtime_error);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
