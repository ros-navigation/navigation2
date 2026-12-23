// Copyright (c) 2026 Pritam Paul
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

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <thread>
#include <vector>

#include "nav2_msgs/msg/voxel_grid.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

using namespace std::chrono_literals;

class Costmap2DCloudTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node_ = rclcpp::Node::make_shared("costmap_2d_cloud_tester");
    executor_.add_node(node_);
    pub_ = node_->create_publisher<nav2_msgs::msg::VoxelGrid>(
      "voxel_grid", nav2::qos::StandardTopicQoS());
    marked_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
      "voxel_marked_cloud", nav2::qos::StandardTopicQoS(),
      [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
        last_marked_ = msg;
        marked_count_.fetch_add(1);
      });
    unknown_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
      "voxel_unknown_cloud", nav2::qos::StandardTopicQoS(),
      [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
        last_unknown_ = msg;
        unknown_count_.fetch_add(1);
      });
  }

  bool waitForDiscovery(std::chrono::milliseconds timeout = 5000ms)
  {
    auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < timeout) {
      executor_.spin_some();
      if (
        pub_->get_subscription_count() > 0 &&
        marked_sub_->get_publisher_count() > 0 &&
        unknown_sub_->get_publisher_count() > 0)
      {
        return true;
      }
      std::this_thread::sleep_for(20ms);
    }
    return false;
  }

  void spinFor(std::chrono::milliseconds duration)
  {
    auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < duration) {
      executor_.spin_some();
      std::this_thread::sleep_for(10ms);
    }
  }

  bool waitForClouds(int expected_count, std::chrono::milliseconds timeout = 5000ms)
  {
    auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < timeout) {
      executor_.spin_some();
      if (marked_count_.load() >= expected_count && unknown_count_.load() >= expected_count) {
        return true;
      }
      std::this_thread::sleep_for(10ms);
    }
    return false;
  }

  nav2_msgs::msg::VoxelGrid makeGrid(
    uint32_t sx, uint32_t sy, uint32_t sz, std::vector<uint32_t> data)
  {
    nav2_msgs::msg::VoxelGrid msg;
    msg.header.frame_id = "map";
    msg.resolutions.x = 1.0;
    msg.resolutions.y = 1.0;
    msg.resolutions.z = 1.0;
    msg.size_x = sx;
    msg.size_y = sy;
    msg.size_z = sz;
    msg.data = std::move(data);
    return msg;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<nav2_msgs::msg::VoxelGrid>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr marked_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr unknown_sub_;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr last_marked_;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr last_unknown_;
  std::atomic<int> marked_count_{0};
  std::atomic<int> unknown_count_{0};
};

TEST_F(Costmap2DCloudTest, RejectsMalformedAndProcessesValidVoxelGrid)
{
  ASSERT_TRUE(waitForDiscovery());

  pub_->publish(makeGrid(2, 2, 16, {}));
  pub_->publish(makeGrid(100, 100, 16, {1u}));
  pub_->publish(makeGrid(0x10000u, 0x10000u, 1, {1u}));
  pub_->publish(makeGrid(1, 1, 17, {1u}));

  spinFor(300ms);
  EXPECT_EQ(marked_count_.load(), 0);
  EXPECT_EQ(unknown_count_.load(), 0);

  pub_->publish(makeGrid(2, 2, 16, {0u, 0u, 0u, (1u << 16) | 1u}));
  ASSERT_TRUE(waitForClouds(1));
  EXPECT_EQ(marked_count_.load(), 1);
  EXPECT_EQ(unknown_count_.load(), 1);
  ASSERT_NE(last_marked_, nullptr);
  ASSERT_NE(last_unknown_, nullptr);
  EXPECT_EQ(last_marked_->width, 1u);
  EXPECT_EQ(last_unknown_->width, 0u);

  sensor_msgs::PointCloud2ConstIterator<float> iter_x(*last_marked_, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(*last_marked_, "y");
  sensor_msgs::PointCloud2ConstIterator<float> iter_z(*last_marked_, "z");
  EXPECT_FLOAT_EQ(*iter_x, 1.5f);
  EXPECT_FLOAT_EQ(*iter_y, 1.5f);
  EXPECT_FLOAT_EQ(*iter_z, 0.5f);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
