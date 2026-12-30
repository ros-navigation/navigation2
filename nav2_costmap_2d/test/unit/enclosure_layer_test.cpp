// Copyright (c) 2026 Lautaro Petrigh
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
#include <utility>
#include <vector>

#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "nav2_costmap_2d/enclosure_layer.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"

// setGeofence() is protected so reaching it like this saves me an executor.
class TestEnclosureLayer : public nav2_costmap_2d::EnclosureLayer
{
public:
  using EnclosureLayer::setGeofence;
};

class EnclosureLayerTest : public ::testing::Test
{
protected:
  // A 10x10 m non-rolling costmap at 1 m/pix, origin at (0, 0)
  void init(
    const std::string & geofence, int max_extent_cells = 16000000,
    double extent_padding = 0.0, bool rolling = false)
  {
    node_ = std::make_shared<nav2::LifecycleNode>("enclosure_layer_test");
    node_->declare_parameter("enclosure.geofence", geofence);
    node_->declare_parameter("enclosure.max_extent_cells", max_extent_cells);
    node_->declare_parameter("enclosure.extent_padding", extent_padding);
    transform_manager_ = std::make_shared<nav2::TransformManager>(node_, false);
    // "geofence_frame" sits 10 m along x from the costmap's global frame
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "map";
    transform.child_frame_id = "geofence_frame";
    transform.transform.translation.x = 10.0;
    transform.transform.rotation.w = 1.0;
    transform_manager_->getRawBuffer()->setTransform(transform, "test", true);
    layers_ = std::make_shared<nav2_costmap_2d::LayeredCostmap>("map", rolling, true);
    layers_->resizeMap(10, 10, 1.0, 0.0, 0.0);
    layer_ = std::make_shared<TestEnclosureLayer>();
    layers_->addPlugin(layer_);
    layer_->initialize(layers_.get(), "enclosure", transform_manager_.get(), node_, nullptr);
    layer_->activate();
  }

  void TearDown() override
  {
    if (layer_) {
      layer_->deactivate();
    }
    if (node_) {
      node_->shutdown();
    }
  }

  nav2::LifecycleNode::SharedPtr node_;
  std::shared_ptr<nav2::TransformManager> transform_manager_;
  std::shared_ptr<nav2_costmap_2d::LayeredCostmap> layers_;
  std::shared_ptr<TestEnclosureLayer> layer_;
};

TEST_F(EnclosureLayerTest, GeofenceIsAppliedOnTheFirstUpdateAndNotBefore)
{
  init("[[1.0, 1.0], [5.0, 1.0], [5.0, 4.0], [1.0, 4.0]]");

  auto * master = layers_->getCostmap();
  EXPECT_EQ(master->getSizeInCellsX(), 10u);
  EXPECT_EQ(master->getSizeInCellsY(), 10u);

  layers_->updateMap(0.0, 0.0, 0.0);

  master = layers_->getCostmap();
  EXPECT_EQ(master->getSizeInCellsX(), 4u);
  EXPECT_EQ(master->getSizeInCellsY(), 3u);
  EXPECT_DOUBLE_EQ(master->getOriginX(), 1.0);
  EXPECT_DOUBLE_EQ(master->getOriginY(), 1.0);
  EXPECT_TRUE(layers_->isSizeLocked());
}

TEST_F(EnclosureLayerTest, PaddingGrowsTheExtentAndKeepsTheOriginAligned)
{
  init("[[1.0, 1.0], [5.0, 1.0], [5.0, 4.0], [1.0, 4.0]]", 16000000, 0.5);

  layers_->updateMap(0.0, 0.0, 0.0);

  auto * master = layers_->getCostmap();
  EXPECT_DOUBLE_EQ(master->getOriginX(), 0.0);
  EXPECT_DOUBLE_EQ(master->getOriginY(), 0.0);
  EXPECT_EQ(master->getSizeInCellsX(), 6u);
  EXPECT_EQ(master->getSizeInCellsY(), 5u);
}

TEST_F(EnclosureLayerTest, ExtentLargerThanMaxExtentCellsIsRejected)
{
  init("[[0.0, 0.0], [20.0, 0.0], [20.0, 20.0], [0.0, 20.0]]", 100);

  layers_->updateMap(0.0, 0.0, 0.0);

  auto * master = layers_->getCostmap();
  EXPECT_EQ(master->getSizeInCellsX(), 10u);
  EXPECT_EQ(master->getSizeInCellsY(), 10u);
  EXPECT_FALSE(layers_->isSizeLocked());
}

TEST_F(EnclosureLayerTest, ExtentSmallerThanOneCellIsRejected)
{
  init("[[1.0, 1.0], [1.2, 1.0], [1.2, 1.2]]");

  layers_->updateMap(0.0, 0.0, 0.0);

  auto * master = layers_->getCostmap();
  EXPECT_EQ(master->getSizeInCellsX(), 10u);
  EXPECT_EQ(master->getSizeInCellsY(), 10u);
}

TEST_F(EnclosureLayerTest, MalformedGeofenceIsRejected)
{
  init("[[1.0, 1.0], [5.0, 1.0]]");  // fewer than three points

  layers_->updateMap(0.0, 0.0, 0.0);

  auto * master = layers_->getCostmap();
  EXPECT_EQ(master->getSizeInCellsX(), 10u);
  EXPECT_EQ(master->getSizeInCellsY(), 10u);
}

// Another layer takes the master back after the geofence was applied. The layer warns but
// stops Costmap2DROS::waitUntilCurrent() time out and fail every planning request.
TEST_F(EnclosureLayerTest, CompetingResizeIsReportedButDoesNotMakeTheLayerStale)
{
  init("[[1.0, 1.0], [5.0, 1.0], [5.0, 4.0], [1.0, 4.0]]");
  layers_->updateMap(0.0, 0.0, 0.0);
  ASSERT_EQ(layers_->getCostmap()->getSizeInCellsX(), 4u);

  // updateCosts() is called directly: this layer contributes no bounds so with no
  // other plugin in the stack updateMap() computes an empty window and skips the
  // whole updateCosts() pass.
  auto * master = layers_->getCostmap();
  layer_->updateCosts(*master, 0, 0, master->getSizeInCellsX(), master->getSizeInCellsY());
  ASSERT_TRUE(layer_->isCurrent());

  // Stand in for the static layer processing a republished map
  layers_->resizeMap(8, 8, 1.0, 0.0, 0.0, true);
  layers_->updateMap(0.0, 0.0, 0.0);

  master = layers_->getCostmap();
  EXPECT_EQ(master->getSizeInCellsX(), 8u);
  EXPECT_EQ(master->getSizeInCellsY(), 8u);

  layer_->updateCosts(*master, 0, 0, master->getSizeInCellsX(), master->getSizeInCellsY());
  EXPECT_TRUE(layer_->isCurrent());
}

TEST_F(EnclosureLayerTest, GeofenceParameterIsDynamic)
{
  init("[[1.0, 1.0], [5.0, 1.0], [5.0, 4.0], [1.0, 4.0]]");
  layers_->updateMap(0.0, 0.0, 0.0);
  ASSERT_EQ(layers_->getCostmap()->getSizeInCellsX(), 4u);

  auto results = node_->set_parameters(
    {rclcpp::Parameter("enclosure.geofence", "[[0.0, 0.0], [2.0, 0.0], [2.0, 3.0], [0.0, 3.0]]")});
  ASSERT_EQ(results.size(), 1u);
  EXPECT_TRUE(results[0].successful);

  layers_->updateMap(0.0, 0.0, 0.0);
  auto * master = layers_->getCostmap();
  EXPECT_EQ(master->getSizeInCellsX(), 2u);
  EXPECT_EQ(master->getSizeInCellsY(), 3u);
  EXPECT_DOUBLE_EQ(master->getOriginX(), 0.0);
}

TEST_F(EnclosureLayerTest, UnusableGeofenceParameterIsRejected)
{
  init("[[1.0, 1.0], [5.0, 1.0], [5.0, 4.0], [1.0, 4.0]]");

  auto results = node_->set_parameters(
    {rclcpp::Parameter("enclosure.geofence", "[[0.0, 0.0], [2.0, 0.0]]")});
  ASSERT_EQ(results.size(), 1u);
  EXPECT_FALSE(results[0].successful);

  results = node_->set_parameters({rclcpp::Parameter("enclosure.extent_padding", -1.0)});
  ASSERT_EQ(results.size(), 1u);
  EXPECT_FALSE(results[0].successful);
}

// Padding only enters the extent when a geofence is applied,
// so changing it has to re-apply the geofence already in hand.
TEST_F(EnclosureLayerTest, ChangingPaddingReappliesTheGeofenceInHand)
{
  init("[[1.0, 1.0], [5.0, 1.0], [5.0, 4.0], [1.0, 4.0]]");
  layers_->updateMap(0.0, 0.0, 0.0);
  ASSERT_EQ(layers_->getCostmap()->getSizeInCellsX(), 4u);

  auto results = node_->set_parameters({rclcpp::Parameter("enclosure.extent_padding", 1.0)});
  ASSERT_EQ(results.size(), 1u);
  ASSERT_TRUE(results[0].successful);

  layers_->updateMap(0.0, 0.0, 0.0);
  auto * master = layers_->getCostmap();
  EXPECT_EQ(master->getSizeInCellsX(), 6u);
  EXPECT_EQ(master->getSizeInCellsY(), 5u);
  EXPECT_DOUBLE_EQ(master->getOriginX(), 0.0);
}

// The service takes a PolygonStamped in any frame TF can resolve.
TEST_F(EnclosureLayerTest, ServiceGeofenceIsTransformedIntoTheGlobalFrame)
{
  init("");

  geometry_msgs::msg::PolygonStamped geofence;
  geofence.header.frame_id = "geofence_frame";
  for (const auto & xy : {std::make_pair(1.0f, 1.0f), std::make_pair(5.0f, 1.0f),
      std::make_pair(5.0f, 4.0f), std::make_pair(1.0f, 4.0f)})
  {
    geometry_msgs::msg::Point32 point;
    point.x = xy.first;
    point.y = xy.second;
    geofence.polygon.points.push_back(point);
  }

  std::string message;
  EXPECT_TRUE(layer_->setGeofence(geofence, message));

  layers_->updateMap(0.0, 0.0, 0.0);
  auto * master = layers_->getCostmap();
  EXPECT_EQ(master->getSizeInCellsX(), 4u);
  EXPECT_EQ(master->getSizeInCellsY(), 3u);
  // 10 m of "geofence_frame" offset carried into the costmap's global frame
  EXPECT_DOUBLE_EQ(master->getOriginX(), 11.0);
  EXPECT_DOUBLE_EQ(master->getOriginY(), 1.0);
}

TEST_F(EnclosureLayerTest, ServiceGeofenceInAnUnknownFrameIsRejected)
{
  init("");

  geometry_msgs::msg::PolygonStamped geofence;
  geofence.header.frame_id = "no_such_frame";
  geometry_msgs::msg::Point32 point;
  geofence.polygon.points.assign(3, point);

  std::string message;
  EXPECT_FALSE(layer_->setGeofence(geofence, message));
  EXPECT_FALSE(message.empty());
}

TEST_F(EnclosureLayerTest, MaxExtentCellsIsDynamicButMustStayPositive)
{
  init("[[1.0, 1.0], [5.0, 1.0], [5.0, 4.0], [1.0, 4.0]]");

  auto results = node_->set_parameters({rclcpp::Parameter("enclosure.max_extent_cells", 500)});
  ASSERT_EQ(results.size(), 1u);
  EXPECT_TRUE(results[0].successful);

  results = node_->set_parameters({rclcpp::Parameter("enclosure.max_extent_cells", 0)});
  ASSERT_EQ(results.size(), 1u);
  EXPECT_FALSE(results[0].successful);
}

TEST_F(EnclosureLayerTest, RollingCostmapIsNotFatalAndGeofencesAreRefused)
{
  ASSERT_NO_THROW(init("[[1.0, 1.0], [5.0, 1.0], [5.0, 4.0], [1.0, 4.0]]", 16000000, 0.0, true));

  layers_->updateMap(5.0, 5.0, 0.0);
  EXPECT_EQ(layers_->getCostmap()->getSizeInCellsX(), 10u);
  EXPECT_FALSE(layers_->isSizeLocked());

  geometry_msgs::msg::PolygonStamped geofence;
  geofence.header.frame_id = "map";
  geometry_msgs::msg::Point32 point;
  geofence.polygon.points.assign(3, point);

  std::string message;
  EXPECT_FALSE(layer_->setGeofence(geofence, message));
  EXPECT_NE(message.find("rolling"), std::string::npos);
}

TEST(ZoneExtentTest, MatchesComparesResolutionAsWellAsSizeAndOrigin)
{
  const nav2_costmap_2d::EnclosureLayer::ZoneExtent extent{1.0, 1.0, 4u, 3u, 1.0};

  const nav2_costmap_2d::Costmap2D same(4, 3, 1.0, 1.0, 1.0);
  EXPECT_TRUE(extent.matches(same));

  const nav2_costmap_2d::Costmap2D rescaled(4, 3, 0.5, 1.0, 1.0);
  EXPECT_FALSE(extent.matches(rescaled));

  const nav2_costmap_2d::Costmap2D moved(4, 3, 1.0, 2.0, 1.0);
  EXPECT_FALSE(extent.matches(moved));

  const nav2_costmap_2d::Costmap2D resized(8, 3, 1.0, 1.0, 1.0);
  EXPECT_FALSE(extent.matches(resized));
}

TEST(ZoneExtentTest, MatchesToleratesFloatingPointDriftInTheOrigin)
{
  const nav2_costmap_2d::EnclosureLayer::ZoneExtent extent{1.0, 1.0, 4u, 3u, 1.0};

  const nav2_costmap_2d::Costmap2D drifted(4, 3, 1.0, 1.0 + 1e-9, 1.0);
  EXPECT_TRUE(extent.matches(drifted));
}

TEST_F(EnclosureLayerTest, NoExtentIsClaimedBeforeTheFirstResize)
{
  init("[[1.0, 1.0], [5.0, 1.0], [5.0, 4.0], [1.0, 4.0]]");

  // The geofence is accepted but not yet applied, so nothing is claimed.
  EXPECT_FALSE(layers_->isSizeLocked());

  layers_->updateMap(0.0, 0.0, 0.0);
  EXPECT_TRUE(layers_->isSizeLocked());

  // reset() drops the claim and re-arms the geofence for the next cycle.
  layer_->reset();
  EXPECT_FALSE(layer_->isCurrent());

  layers_->updateMap(0.0, 0.0, 0.0);
  auto * master = layers_->getCostmap();
  EXPECT_EQ(master->getSizeInCellsX(), 4u);
  EXPECT_EQ(master->getSizeInCellsY(), 3u);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
