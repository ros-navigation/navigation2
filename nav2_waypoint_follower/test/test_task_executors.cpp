// Copyright (c) 2021, Samsung Research America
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

#include <math.h>
#include <condition_variable>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>
#include <utility>
#include <thread>

#include "gtest/gtest.h"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/parameter.hpp"
#include "rclcpp/rate.hpp"
#include "rclcpp/utilities.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav2_ros_common/rate.hpp"
#include "nav2_waypoint_follower/plugins/photo_at_waypoint.hpp"
#include "nav2_waypoint_follower/plugins/wait_at_waypoint.hpp"
#include "nav2_waypoint_follower/plugins/input_at_waypoint.hpp"

TEST(WaypointFollowerTest, WaitAtWaypoint)
{
  auto node = std::make_shared<nav2::LifecycleNode>("testWaypointNode");

  node->declare_parameter("WAW.waypoint_pause_duration", 50);

  std::unique_ptr<nav2_waypoint_follower::WaitAtWaypoint> waw(
    new nav2_waypoint_follower::WaitAtWaypoint
  );
  waw->initialize(node, std::string("WAW"));

  auto start_time = node->now();

  // should wait 50ms
  geometry_msgs::msg::PoseStamped pose;
  waw->processAtWaypoint(pose, 0);

  auto end_time = node->now();

  EXPECT_NEAR((end_time - start_time).seconds(), 0.05, 0.01);

  waw.reset(new nav2_waypoint_follower::WaitAtWaypoint);
  node->set_parameter(rclcpp::Parameter("WAW.enabled", false));
  waw->initialize(node, std::string("WAW"));

  // plugin is not enabled, should exit
  EXPECT_TRUE(waw->processAtWaypoint(pose, 0));
}

TEST(WaypointFollowerTest, InputAtWaypoint)
{
  auto node = std::make_shared<nav2::LifecycleNode>("testWaypointNode");
  node->declare_parameter("IAW.timeout", 1.5);
  auto pub = node->create_publisher<std_msgs::msg::Empty>("input_at_waypoint/input");
  pub->on_activate();
  rclcpp::executors::SingleThreadedExecutor executor;
  auto publish_message =
    [&]() -> void
    {
      rclcpp::WallRate(5).sleep();
      auto msg = std::make_unique<std_msgs::msg::Empty>();
      pub->publish(std::move(msg));
      executor.spin_some();
    };

  std::unique_ptr<nav2_waypoint_follower::InputAtWaypoint> iaw(
    new nav2_waypoint_follower::InputAtWaypoint
  );
  iaw->initialize(node, std::string("IAW"));
  executor.add_node(node->shared_from_this()->get_node_base_interface());

  auto start_time = node->now();

  // no input, should timeout
  geometry_msgs::msg::PoseStamped pose;
  EXPECT_FALSE(iaw->processAtWaypoint(pose, 0));

  auto end_time = node->now();

  EXPECT_NEAR((end_time - start_time).seconds(), 1.5, 0.1);

  // has input now, should work
  std::thread t1(publish_message);
  EXPECT_TRUE(iaw->processAtWaypoint(pose, 0));
  t1.join();

  iaw.reset(new nav2_waypoint_follower::InputAtWaypoint);
  node->set_parameter(rclcpp::Parameter("IAW.enabled", false));
  iaw->initialize(node, std::string("IAW"));

  // plugin is not enabled, should exit
  EXPECT_TRUE(iaw->processAtWaypoint(pose, 0));
}

TEST(WaypointFollowerTest, PhotoAtWaypoint)
{
  auto node = std::make_shared<nav2::LifecycleNode>("testWaypointNode");
  auto pub = node->create_publisher<sensor_msgs::msg::Image>("/camera/color/image_raw");
  pub->on_activate();
  rclcpp::executors::SingleThreadedExecutor executor;
  std::condition_variable cv;
  std::mutex mtx;
  std::unique_lock<std::mutex> lck(mtx, std::defer_lock);
  bool data_published = false;
  auto publish_message =
    [&]() -> void
    {
      rclcpp::WallRate(5).sleep();
      auto msg = std::make_unique<sensor_msgs::msg::Image>();
      // fill image msg data.
      msg->encoding = "rgb8";
      msg->height = 240;
      msg->width = 320;
      msg->step = 960;
      auto size = msg->height * msg->width * 3;
      msg->data.reserve(size);
      int fake_data = 0;
      for (size_t i = 0; i < size; i++) {
        msg->data.push_back(fake_data++);
      }
      pub->publish(std::move(msg));
      executor.spin_some();
      lck.lock();
      data_published = true;
      cv.notify_one();
      lck.unlock();
    };

  std::unique_ptr<nav2_waypoint_follower::PhotoAtWaypoint> paw(
    new nav2_waypoint_follower::PhotoAtWaypoint
  );
  paw->initialize(node, std::string("PAW"));
  executor.add_node(node->shared_from_this()->get_node_base_interface());

  // no images, throws because can't write
  geometry_msgs::msg::PoseStamped pose;
  EXPECT_FALSE(paw->processAtWaypoint(pose, 0));

  std::thread t1(publish_message);
  cv.wait(lck);
  // has image now, since we force waiting until image is published
  EXPECT_TRUE(paw->processAtWaypoint(pose, 0));
  t1.join();

  paw.reset(new nav2_waypoint_follower::PhotoAtWaypoint);
  node->set_parameter(rclcpp::Parameter("PAW.enabled", false));
  paw->initialize(node, std::string("PAW"));

  // plugin is not enabled, should exit
  EXPECT_TRUE(paw->processAtWaypoint(pose, 0));
}

TEST(WaypointFollowerTest, PhotoAtWaypointCreatesNestedSaveDir)
{
  const auto root = std::filesystem::temp_directory_path() / "nav2_photo_nested_test";
  const auto save_dir = root / "parent" / "images";
  std::filesystem::remove_all(root);

  auto node = std::make_shared<nav2::LifecycleNode>("testPhotoNestedNode");
  node->declare_parameter("PAW.save_dir", save_dir.string());

  nav2_waypoint_follower::PhotoAtWaypoint paw;
  paw.initialize(node, std::string("PAW"));
  EXPECT_TRUE(std::filesystem::is_directory(save_dir));

  std::filesystem::remove_all(root);
}

TEST(WaypointFollowerTest, PhotoAtWaypointReportsFailedSave)
{
  const auto save_dir = std::filesystem::temp_directory_path() / "nav2_photo_save_test";
  std::filesystem::remove_all(save_dir);

  auto node = std::make_shared<nav2::LifecycleNode>("testPhotoSaveNode");
  node->declare_parameter("PAW.save_dir", save_dir.string());
  node->declare_parameter("PAW.image_topic", std::string("photo_save_test/image"));
  auto pub = node->create_publisher<sensor_msgs::msg::Image>("photo_save_test/image");
  pub->on_activate();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());

  nav2_waypoint_follower::PhotoAtWaypoint paw;
  paw.initialize(node, std::string("PAW"));

  sensor_msgs::msg::Image msg;
  msg.encoding = "rgb8";
  msg.height = 2;
  msg.width = 2;
  msg.step = 6;
  msg.data.assign(12, 100);

  // Once an image is received, the photo is saved
  geometry_msgs::msg::PoseStamped pose;
  bool saved = false;
  rclcpp::WallRate r(20);
  for (int i = 0; i < 100 && !saved; ++i) {
    pub->publish(msg);
    r.sleep();
    executor.spin_some();
    saved = paw.processAtWaypoint(pose, 0);
  }
  ASSERT_TRUE(saved);
  EXPECT_TRUE(std::filesystem::exists(save_dir / "0_0.png"));

  // The photo cannot be saved anymore, this must not be reported as a success
  std::filesystem::remove_all(save_dir);
  EXPECT_FALSE(paw.processAtWaypoint(pose, 0));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);

  rclcpp::init(0, nullptr);

  int result = RUN_ALL_TESTS();

  rclcpp::shutdown();

  return result;
}
