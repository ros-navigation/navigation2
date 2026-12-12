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
#include <chrono>
#include <vector>
#include <functional>

#include "rclcpp/duration.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/parameter.hpp"
#include "rclcpp/parameter_value.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp/utilities.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav2_ros_common/transform_manager.hpp"
#include "nav2_util/occ_grid_values.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav2_msgs/msg/costmap_filter_info.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/costmap_filters/keepout_filter.hpp"

using namespace std::chrono_literals;

static const char FILTER_NAME[]{"keepout_filter"};
static const char INFO_TOPIC[]{"costmap_filter_info"};
static const char MASK_TOPIC[]{"mask"};

class InfoPublisher : public rclcpp::Node
{
public:
  InfoPublisher(double base, double multiplier)
  : Node("costmap_filter_info_pub")
  {
    publisher_ = this->create_publisher<nav2_msgs::msg::CostmapFilterInfo>(
      INFO_TOPIC, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());

    std::unique_ptr<nav2_msgs::msg::CostmapFilterInfo> msg =
      std::make_unique<nav2_msgs::msg::CostmapFilterInfo>();
    msg->type = 0;
    msg->filter_mask_topic = MASK_TOPIC;
    msg->base = static_cast<float>(base);
    msg->multiplier = static_cast<float>(multiplier);

    publisher_->publish(std::move(msg));
  }

  ~InfoPublisher()
  {
    publisher_.reset();
  }

private:
  rclcpp::Publisher<nav2_msgs::msg::CostmapFilterInfo>::SharedPtr publisher_;
};  // InfoPublisher

class MaskPublisher : public rclcpp::Node
{
public:
  explicit MaskPublisher(const nav_msgs::msg::OccupancyGrid & mask)
  : Node("mask_pub")
  {
    publisher_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
      MASK_TOPIC,
      rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());

    publisher_->publish(mask);
  }

  ~MaskPublisher()
  {
    publisher_.reset();
  }

private:
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr publisher_;
};  // MaskPublisher

class TestKeepoutFilter : public nav2_costmap_2d::KeepoutFilter
{
public:
  bool isPoseLethal() const
  {
    return is_pose_lethal_;
  }
};

struct Point
{
  unsigned int x, y;
};

class TestNode : public ::testing::Test
{
public:
  TestNode() {}

  ~TestNode() {}

protected:
  void createMaps(unsigned char master_value, int8_t mask_value, const std::string & mask_frame);
  void publishMaps();
  void rePublishInfo(double base, double multiplier);
  void rePublishMask();
  void waitSome(const std::chrono::nanoseconds & duration);
  void createKeepoutFilter(const std::string & global_frame, bool override_lethal_cost = false);
  void createTFBroadcaster(const std::string & mask_frame, const std::string & global_frame);
  void verifyMasterGrid(unsigned char free_value, unsigned char keepout_value);
  void testStandardScenario(unsigned char free_value, unsigned char keepout_value);
  void testFramesScenario(unsigned char free_value, unsigned char keepout_value);
  void reset();

  std::shared_ptr<TestKeepoutFilter> keepout_filter_;
  std::shared_ptr<nav2_costmap_2d::Costmap2D> master_grid_;
  std::unique_ptr<nav2_costmap_2d::LayeredCostmap> layered_costmap_;

  std::vector<Point> keepout_points_;

private:
  nav2::LifecycleNode::SharedPtr node_;

  nav2::TransformManager::SharedPtr transform_manager_;
  std::unique_ptr<geometry_msgs::msg::TransformStamped> transform_;

  std::shared_ptr<nav_msgs::msg::OccupancyGrid> mask_;

  std::shared_ptr<InfoPublisher> info_publisher_;
  std::shared_ptr<MaskPublisher> mask_publisher_;
};

void TestNode::createMaps(
  unsigned char master_value, int8_t mask_value, const std::string & mask_frame)
{
  // Make map and mask put as follows:
  //
  //  map             (10,10)
  //   *----------------*
  //   |   mask (6,6)   |
  //   |    *-----*     |
  //   |    |/////|     |
  //   |    |/////|     |
  //   |    *-----*     |
  //   |  (3,3)         |
  //   *----------------*
  // (0,0)

  const double resolution = 1.0;

  // Create master_grid_
  unsigned int width = 10;
  unsigned int height = 10;
  master_grid_ = std::make_shared<nav2_costmap_2d::Costmap2D>(
    width, height, resolution, 0.0, 0.0, master_value);

  // Create mask_
  width = 3;
  height = 3;
  mask_ = std::make_shared<nav_msgs::msg::OccupancyGrid>();
  mask_->info.resolution = resolution;
  mask_->header.frame_id = mask_frame;
  mask_->info.width = width;
  mask_->info.height = height;
  mask_->info.origin.position.x = 3.0;
  mask_->info.origin.position.y = 3.0;
  mask_->info.origin.position.z = 0.0;
  mask_->info.origin.orientation.x = 0.0;
  mask_->info.origin.orientation.y = 0.0;
  mask_->info.origin.orientation.z = 0.0;
  mask_->info.origin.orientation.w = 1.0;
  mask_->data.resize(width * height, mask_value);
}

void TestNode::publishMaps()
{
  info_publisher_ = std::make_shared<InfoPublisher>(0.0, 1.0);
  mask_publisher_ = std::make_shared<MaskPublisher>(*mask_);
}

void TestNode::rePublishInfo(double base, double multiplier)
{
  info_publisher_.reset();
  info_publisher_ = std::make_shared<InfoPublisher>(base, multiplier);
  // Allow both CostmapFilterInfo and filter mask subscribers
  // to receive a new message
  waitSome(100ms);
}

void TestNode::rePublishMask()
{
  mask_publisher_.reset();
  mask_publisher_ = std::make_shared<MaskPublisher>(*mask_);
  // Allow filter mask subscriber to receive a new message
  waitSome(100ms);
}

void TestNode::waitSome(const std::chrono::nanoseconds & duration)
{
  rclcpp::Time start_time = node_->now();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_->get_node_base_interface());
  while (rclcpp::ok() && node_->now() - start_time <= rclcpp::Duration(duration)) {
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
  }
}

void TestNode::createKeepoutFilter(const std::string & global_frame, bool override_lethal_cost)
{
  node_ = std::make_shared<nav2::LifecycleNode>("test_node");
  transform_manager_ = nav2::create_transform_manager(node_);

  layered_costmap_ = std::make_unique<nav2_costmap_2d::LayeredCostmap>(
    global_frame, false, false);

  node_->declare_parameter(
    std::string(FILTER_NAME) + ".transform_tolerance", rclcpp::ParameterValue(0.5));
  node_->set_parameter(
    rclcpp::Parameter(std::string(FILTER_NAME) + ".transform_tolerance", 0.5));
  node_->declare_parameter(
    std::string(FILTER_NAME) + ".filter_info_topic", rclcpp::ParameterValue(INFO_TOPIC));
  node_->set_parameter(
    rclcpp::Parameter(std::string(FILTER_NAME) + ".filter_info_topic", INFO_TOPIC));
  node_->declare_parameter(
    std::string(FILTER_NAME) + ".override_lethal_cost",
    rclcpp::ParameterValue(override_lethal_cost));
  node_->set_parameter(
    rclcpp::Parameter(
      std::string(FILTER_NAME) + ".override_lethal_cost", override_lethal_cost));

  keepout_filter_ = std::make_shared<TestKeepoutFilter>();
  keepout_filter_->initialize(
    layered_costmap_.get(), std::string(FILTER_NAME), transform_manager_.get(), node_, nullptr);
  keepout_filter_->initializeFilter(INFO_TOPIC);

  // Wait until mask will be received by KeepoutFilter
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_->get_node_base_interface());
  while (!keepout_filter_->isActive()) {
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
  }
}

void TestNode::createTFBroadcaster(const std::string & mask_frame, const std::string & global_frame)
{
  transform_ = std::make_unique<geometry_msgs::msg::TransformStamped>();
  transform_->header.frame_id = mask_frame;
  transform_->child_frame_id = global_frame;

  transform_->header.stamp = node_->now();
  transform_->transform.translation.x = 1.0;
  transform_->transform.translation.y = 1.0;
  transform_->transform.translation.z = 0.0;
  transform_->transform.rotation.x = 0.0;
  transform_->transform.rotation.y = 0.0;
  transform_->transform.rotation.z = 0.0;
  transform_->transform.rotation.w = 1.0;

  transform_manager_->sendTransform(*transform_);

  // Allow transform_manager_ to be filled by listener
  waitSome(100ms);
}

void TestNode::verifyMasterGrid(unsigned char free_value, unsigned char keepout_value)
{
  unsigned int x, y;
  bool is_checked;

  for (y = 0; y < master_grid_->getSizeInCellsY(); y++) {
    for (x = 0; x < master_grid_->getSizeInCellsX(); x++) {
      is_checked = false;
      for (std::vector<Point>::iterator it = keepout_points_.begin();
        it != keepout_points_.end(); it++)
      {
        if (x == it->x && y == it->y) {
          EXPECT_EQ(master_grid_->getCost(x, y), keepout_value);
          is_checked = true;
          break;
        }
      }
      if (!is_checked) {
        EXPECT_EQ(master_grid_->getCost(x, y), free_value);
      }
    }
  }
}

void TestNode::testStandardScenario(unsigned char free_value, unsigned char keepout_value)
{
  geometry_msgs::msg::Pose pose;
  // Intersection window: added 4 points
  keepout_filter_->process(*master_grid_, 2, 2, 5, 5, pose);
  keepout_points_.push_back(Point{3, 3});
  keepout_points_.push_back(Point{3, 4});
  keepout_points_.push_back(Point{4, 3});
  keepout_points_.push_back(Point{4, 4});
  verifyMasterGrid(free_value, keepout_value);
  // Two windows outside on the horizontal/vertical edge: no new points added
  keepout_filter_->process(*master_grid_, 3, 6, 5, 7, pose);
  keepout_filter_->process(*master_grid_, 6, 3, 7, 5, pose);
  verifyMasterGrid(free_value, keepout_value);
  // Corner window: added 1 point
  keepout_filter_->process(*master_grid_, 5, 5, 6, 6, pose);
  keepout_points_.push_back(Point{5, 5});
  verifyMasterGrid(free_value, keepout_value);
  // Outside windows: no new points added
  keepout_filter_->process(*master_grid_, 0, 0, 2, 2, pose);
  keepout_filter_->process(*master_grid_, 0, 7, 2, 9, pose);
  keepout_filter_->process(*master_grid_, 7, 0, 9, 2, pose);
  keepout_filter_->process(*master_grid_, 7, 7, 9, 9, pose);
  verifyMasterGrid(free_value, keepout_value);
}


void TestNode::testFramesScenario(unsigned char free_value, unsigned char keepout_value)
{
  geometry_msgs::msg::Pose pose;
  // Intersection window: added all 9 points because of map->odom frame shift
  keepout_filter_->process(*master_grid_, 2, 2, 5, 5, pose);
  keepout_points_.push_back(Point{2, 2});
  keepout_points_.push_back(Point{2, 3});
  keepout_points_.push_back(Point{2, 4});
  keepout_points_.push_back(Point{3, 2});
  keepout_points_.push_back(Point{3, 3});
  keepout_points_.push_back(Point{3, 4});
  keepout_points_.push_back(Point{4, 2});
  keepout_points_.push_back(Point{4, 3});
  keepout_points_.push_back(Point{4, 4});
  verifyMasterGrid(free_value, keepout_value);
}

void TestNode::reset()
{
  mask_.reset();
  master_grid_.reset();
  info_publisher_.reset();
  mask_publisher_.reset();
  keepout_filter_.reset();
  layered_costmap_.reset();
  node_.reset();
  transform_.reset();
  transform_manager_.reset();
  keepout_points_.clear();
}

TEST_F(TestNode, testFreeMasterLethalKeepout)
{
  // Initialize test system
  createMaps(nav2_costmap_2d::FREE_SPACE, nav2_util::OCC_GRID_OCCUPIED, "map");
  publishMaps();
  createKeepoutFilter("map");

  // Test KeepoutFilter
  testStandardScenario(nav2_costmap_2d::FREE_SPACE, nav2_costmap_2d::LETHAL_OBSTACLE);

  // Clean-up
  keepout_filter_->resetFilter();
  reset();
}

TEST_F(TestNode, testUnknownMasterNonLethalKeepout)
{
  // Initialize test system
  createMaps(
    nav2_costmap_2d::NO_INFORMATION,
    (nav2_util::OCC_GRID_OCCUPIED - nav2_util::OCC_GRID_FREE) / 2,
    "map");
  publishMaps();
  createKeepoutFilter("map");

  // Test KeepoutFilter
  testStandardScenario(
    nav2_costmap_2d::NO_INFORMATION,
    (nav2_costmap_2d::LETHAL_OBSTACLE - nav2_costmap_2d::FREE_SPACE) / 2);

  // Clean-up
  keepout_filter_->resetFilter();
  reset();
}

TEST_F(TestNode, testFreeKeepout)
{
  // Initialize test system
  createMaps(nav2_costmap_2d::FREE_SPACE, nav2_util::OCC_GRID_FREE, "map");
  publishMaps();
  createKeepoutFilter("map");

  // Test KeepoutFilter
  geometry_msgs::msg::Pose pose;
  // Check whole area window
  keepout_filter_->process(*master_grid_, 0, 0, 10, 10, pose);
  // There should be no one point appeared on master_grid_ after process()
  verifyMasterGrid(nav2_costmap_2d::FREE_SPACE, nav2_costmap_2d::LETHAL_OBSTACLE);

  // Clean-up
  keepout_filter_->resetFilter();
  reset();
}

TEST_F(TestNode, testUnknownKeepout)
{
  // Initialize test system
  createMaps(nav2_costmap_2d::FREE_SPACE, nav2_util::OCC_GRID_UNKNOWN, "map");
  publishMaps();
  createKeepoutFilter("map");

  // Test KeepoutFilter
  geometry_msgs::msg::Pose pose;
  // Check whole area window
  keepout_filter_->process(*master_grid_, 0, 0, 10, 10, pose);
  // There should be no one point appeared on master_grid_ after process()
  verifyMasterGrid(nav2_costmap_2d::FREE_SPACE, nav2_costmap_2d::LETHAL_OBSTACLE);

  // Clean-up
  keepout_filter_->resetFilter();
  reset();
}

TEST_F(TestNode, testInfoRePublish)
{
  // Initialize test system
  createMaps(nav2_costmap_2d::FREE_SPACE, nav2_util::OCC_GRID_OCCUPIED, "map");
  publishMaps();
  createKeepoutFilter("map");

  // Re-publish filter info (with incorrect base and multiplier)
  // and test that everything is working after
  rePublishInfo(0.1, 0.2);

  // Test KeepoutFilter
  testStandardScenario(nav2_costmap_2d::FREE_SPACE, nav2_costmap_2d::LETHAL_OBSTACLE);

  // Clean-up
  keepout_filter_->resetFilter();
  reset();
}

TEST_F(TestNode, testMaskRePublish)
{
  // Initialize test system
  createMaps(nav2_costmap_2d::FREE_SPACE, nav2_util::OCC_GRID_OCCUPIED, "map");
  publishMaps();
  createKeepoutFilter("map");

  // Re-publish filter mask and test that everything is working after
  rePublishMask();

  // Test KeepoutFilter
  testStandardScenario(nav2_costmap_2d::FREE_SPACE, nav2_costmap_2d::LETHAL_OBSTACLE);

  // Clean-up
  keepout_filter_->resetFilter();
  reset();
}

TEST_F(TestNode, testDifferentFrames)
{
  // Initialize test system
  createMaps(nav2_costmap_2d::FREE_SPACE, nav2_util::OCC_GRID_OCCUPIED, "map");
  publishMaps();
  createKeepoutFilter("odom");
  createTFBroadcaster("map", "odom");

  // Test KeepoutFilter
  testFramesScenario(nav2_costmap_2d::FREE_SPACE, nav2_costmap_2d::LETHAL_OBSTACLE);

  // Clean-up
  keepout_filter_->resetFilter();
  reset();
}


class KeepoutFilterTFTestable : public nav2_costmap_2d::KeepoutFilter
{
public:
  using KeepoutFilter::maskCallback;
};

TEST(KeepoutFilterTF, FreshnessAndLethalOverride)
{
  auto node = std::make_shared<nav2::LifecycleNode>("tf_test");
  node->declare_parameter(std::string(FILTER_NAME) + ".filter_info_topic", INFO_TOPIC);
  node->declare_parameter(std::string(FILTER_NAME) + ".transform_staleness_threshold", 0.5);
  auto transform_manager = nav2::create_transform_manager(node);
  nav2_costmap_2d::LayeredCostmap layers("odom", false, false);
  layers.resizeMap(4, 1, 1.0, 0.0, 0.0);

  // Small footprint that stays within a single cell around the robot pose
  std::vector<geometry_msgs::msg::Point> footprint(4);
  footprint[0].x = -0.1;
  footprint[0].y = -0.1;
  footprint[1].x = -0.1;
  footprint[1].y = 0.1;
  footprint[2].x = 0.1;
  footprint[2].y = 0.1;
  footprint[3].x = 0.1;
  footprint[3].y = -0.1;
  layers.setFootprint(footprint);

  auto mask = std::make_shared<nav_msgs::msg::OccupancyGrid>();
  mask->header.frame_id = "map";
  mask->info.width = 4;
  mask->info.height = 1;
  mask->info.resolution = 1.0;
  mask->info.origin.orientation.w = 1.0;
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = "odom";
  transform.transform.rotation.w = 1.0;
  transform.header.stamp = node->now() - rclcpp::Duration::from_seconds(5.0);
  ASSERT_TRUE(transform_manager->getRawBuffer()->setTransform(transform, "test", false));
  geometry_msgs::msg::Pose pose;
  pose.position.x = 0.5;
  pose.position.y = 0.5;
  pose.orientation.w = 1.0;
  nav2_costmap_2d::Costmap2D grid(4, 1, 1.0, 0.0, 0.0, 0);
  node->declare_parameter(std::string(FILTER_NAME) + ".override_lethal_cost", true);
  KeepoutFilterTFTestable filter;
  filter.initialize(&layers, FILTER_NAME, transform_manager.get(), node, nullptr);
  filter.initializeFilter(INFO_TOPIC);
  mask->data = {100, 0, 0, 0};
  filter.maskCallback(mask);
  filter.process(grid, 0, 0, 4, 1, pose);
  EXPECT_EQ(grid.getCost(0, 0), 0);  // Stale TF does not apply the mask.

  transform.header.stamp = node->now();
  ASSERT_TRUE(transform_manager->getRawBuffer()->setTransform(transform, "test", false));
  double min_x = 0.0, min_y = 0.0, max_x = 4.0, max_y = 1.0;
  filter.updateBounds(0.5, 0.5, 0.0, &min_x, &min_y, &max_x, &max_y);
  filter.process(grid, 0, 0, 4, 1, pose);  // Consume the new mask update.
  EXPECT_EQ(grid.getCost(0, 0), nav2_costmap_2d::LETHAL_OBSTACLE);
  grid.resetMap(0, 0, 4, 1);
  filter.updateBounds(0.5, 0.5, 0.0, &min_x, &min_y, &max_x, &max_y);

  filter.process(grid, 0, 0, 4, 1, pose);
  EXPECT_EQ(grid.getCost(0, 0), nav2_costmap_2d::MAX_NON_OBSTACLE);
  EXPECT_EQ(grid.getCost(1, 0), 0);

  // The next update uses the changed transform for both pose and mask checks.
  transform.header.stamp = node->now() + rclcpp::Duration::from_seconds(0.01);
  transform.transform.translation.x = -1.0;
  ASSERT_TRUE(transform_manager->getRawBuffer()->setTransform(transform, "test", false));
  grid.resetMap(0, 0, 4, 1);
  filter.updateBounds(0.5, 0.5, 0.0, &min_x, &min_y, &max_x, &max_y);
  filter.process(grid, 0, 0, 4, 1, pose);
  EXPECT_EQ(grid.getCost(0, 0), 0);
  EXPECT_EQ(grid.getCost(1, 0), nav2_costmap_2d::LETHAL_OBSTACLE);

  // Static transforms remain valid regardless of their original timestamp.
  transform_manager->getRawBuffer()->clear();
  transform.header.stamp = node->now() - rclcpp::Duration::from_seconds(5.0);
  transform.transform.translation.x = 0.0;
  ASSERT_TRUE(transform_manager->getRawBuffer()->setTransform(transform, "test", true));
  grid.resetMap(0, 0, 4, 1);
  filter.process(grid, 0, 0, 4, 1, pose);
  EXPECT_EQ(grid.getCost(0, 0), nav2_costmap_2d::LETHAL_OBSTACLE);
  // A new mask is applied in its own frame, without retaining lethal override state.
  filter.updateBounds(0.5, 0.5, 0.0, &min_x, &min_y, &max_x, &max_y);
  mask = std::make_shared<nav_msgs::msg::OccupancyGrid>(*mask);
  mask->header.frame_id = "odom";
  mask->data = {0, 100, 0, 0};
  filter.maskCallback(mask);
  grid.resetMap(0, 0, 4, 1);
  // Consume the mask update, then refresh the lethal-override state from the new mask.
  filter.updateBounds(0.5, 0.5, 0.0, &min_x, &min_y, &max_x, &max_y);
  filter.updateBounds(0.5, 0.5, 0.0, &min_x, &min_y, &max_x, &max_y);
  filter.process(grid, 0, 0, 4, 1, pose);
  EXPECT_EQ(grid.getCost(0, 0), 0);
  EXPECT_EQ(grid.getCost(1, 0), nav2_costmap_2d::LETHAL_OBSTACLE);
  filter.resetFilter();
}

// [AI generated] This test was generated by AI and reviewed by the author
TEST_F(TestNode, testOverrideLethalCostWithLethalFootprint)
{
  createMaps(nav2_costmap_2d::FREE_SPACE, nav2_util::OCC_GRID_OCCUPIED, "map");
  publishMaps();
  createKeepoutFilter("map", true);
  std::vector<geometry_msgs::msg::Point> footprint(4);
  footprint[0].x = -0.4;
  footprint[0].y = -0.4;
  footprint[1].x = -0.4;
  footprint[1].y = 0.4;
  footprint[2].x = 0.4;
  footprint[2].y = 0.4;
  footprint[3].x = 0.4;
  footprint[3].y = -0.4;
  layered_costmap_->setFootprint(footprint);

  double min_x = 0.0;
  double min_y = 0.0;
  double max_x = 1.0;
  double max_y = 1.0;
  keepout_filter_->updateBounds(4.0, 4.0, 0.0, &min_x, &min_y, &max_x, &max_y);
  keepout_filter_->updateBounds(4.0, 4.0, 0.0, &min_x, &min_y, &max_x, &max_y);

  EXPECT_TRUE(keepout_filter_->isPoseLethal());

  keepout_filter_->resetFilter();
  reset();
}

// [AI generated] This test was generated by AI and reviewed by the author
TEST_F(TestNode, testOverrideLethalCostOutsideMaskWithCrossingFootprint)
{
  createMaps(nav2_costmap_2d::FREE_SPACE, nav2_util::OCC_GRID_OCCUPIED, "map");
  publishMaps();
  createKeepoutFilter("map", true);
  std::vector<geometry_msgs::msg::Point> footprint(4);
  footprint[0].x = -1.0;
  footprint[0].y = -0.5;
  footprint[1].x = -1.0;
  footprint[1].y = 0.5;
  footprint[2].x = 1.0;
  footprint[2].y = 0.5;
  footprint[3].x = 1.0;
  footprint[3].y = -0.5;
  layered_costmap_->setFootprint(footprint);

  double min_x = 0.0;
  double min_y = 0.0;
  double max_x = 1.0;
  double max_y = 1.0;
  keepout_filter_->updateBounds(2.5, 4.0, 0.0, &min_x, &min_y, &max_x, &max_y);
  keepout_filter_->updateBounds(2.5, 4.0, 0.0, &min_x, &min_y, &max_x, &max_y);

  EXPECT_FALSE(keepout_filter_->isPoseLethal());

  keepout_filter_->resetFilter();
  reset();
}

TEST(KeepoutFilterMask, RejectsShortData)
{
  auto node = std::make_shared<nav2::LifecycleNode>("short_mask_test");
  node->declare_parameter(std::string(FILTER_NAME) + ".filter_info_topic", INFO_TOPIC);
  auto tf_manager = nav2::create_transform_manager(node);
  nav2_costmap_2d::LayeredCostmap layers("map", false, false);
  KeepoutFilterTFTestable filter;
  filter.initialize(&layers, FILTER_NAME, tf_manager.get(), node, nullptr);
  filter.initializeFilter(INFO_TOPIC);

  auto mask = std::make_shared<nav_msgs::msg::OccupancyGrid>();
  mask->header.frame_id = "map";
  mask->info.resolution = 1.0;
  mask->info.width = 10;
  mask->info.height = 10;
  mask->data.resize(99);  // one short of 10x10

  filter.maskCallback(mask);
  EXPECT_FALSE(filter.isActive());

  mask->data.resize(100);
  filter.maskCallback(mask);
  EXPECT_TRUE(filter.isActive());
  filter.resetFilter();
}

int main(int argc, char ** argv)
{
  // Initialize the system
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);

  // Actual testing
  bool test_result = RUN_ALL_TESTS();

  // Shutdown
  rclcpp::shutdown();

  return test_result;
}
