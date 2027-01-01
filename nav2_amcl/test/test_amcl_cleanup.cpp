// Copyright (c) 2027 Navigation2 Contributors
//
// This library is free software; you can redistribute it and/or
// modify it under the terms of the GNU Lesser General Public
// License as published by the Free Software Foundation; either
// version 2.1 of the License, or (at your option) any later version.
//
// This library is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
// Lesser General Public License for more details.
//
// You should have received a copy of the GNU Lesser General Public
// License along with this library; if not, write to the Free Software
// Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA 02111-1307 USA

#include <chrono>
#include <condition_variable>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include "gtest/gtest.h"
#include "nav2_amcl/amcl_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/static_transform_broadcaster.h"

using namespace std::chrono_literals;

namespace
{

class RosContext
{
public:
  RosContext() {rclcpp::init(0, nullptr);}
  ~RosContext() {rclcpp::shutdown();}
};

class CallbackGate
{
public:
  void block()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    entered_ = true;
    condition_.notify_all();
    condition_.wait_for(lock, 10s, [this]() {return released_;});
  }

  bool waitForCallback()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    return condition_.wait_for(lock, 5s, [this]() {return entered_;});
  }

  void release()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    released_ = true;
    condition_.notify_all();
  }

private:
  std::mutex mutex_;
  std::condition_variable condition_;
  bool entered_{false};
  bool released_{false};
};

class ReleaseOnExit
{
public:
  explicit ReleaseOnExit(std::shared_ptr<CallbackGate> gate)
  : gate_(std::move(gate)) {}

  ~ReleaseOnExit() {gate_->release();}

private:
  std::shared_ptr<CallbackGate> gate_;
};

class TestAmclNode : public nav2_amcl::AmclNode
{
public:
  TestAmclNode()
  {
    set_parameter(rclcpp::Parameter("scan_topic", "amcl_cleanup_test_scan"));
    set_parameter(rclcpp::Parameter("map_topic", "amcl_cleanup_test_map"));
  }

  void supplyEmptyMap() {map_ = map_alloc();}
  rclcpp::Node::SharedPtr helper() {return rclcpp_node_;}
  std::shared_ptr<tf2_ros::Buffer> buffer() {return tf_buffer_;}

  std::weak_ptr<int> filterLifetime()
  {
    // Observe filter destruction without accessing it from a blocked callback.
    auto resource = std::make_shared<int>(1);
    laser_scan_filter_->registerCallback(
      [resource](sensor_msgs::msg::LaserScan::ConstSharedPtr) {(void)resource;});
    return resource;
  }

  void trackCleanup(std::shared_ptr<std::promise<void>> started)
  {
    cleanup_started_ = std::move(started);
  }

  nav2_util::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override
  {
    if (cleanup_started_) {
      cleanup_started_->set_value();
      cleanup_started_.reset();
    }
    return nav2_amcl::AmclNode::on_cleanup(state);
  }

private:
  std::shared_ptr<std::promise<void>> cleanup_started_;
};

class TfCallback
{
public:
  TfCallback(std::shared_ptr<tf2_ros::Buffer> buffer, std::shared_ptr<CallbackGate> gate)
  : buffer_(std::move(buffer)), node_(std::make_shared<rclcpp::Node>("amcl_cleanup_tf_sender")),
    broadcaster_(node_)
  {
    future_ = buffer_->waitForTransform(
      "cleanup_odom", "cleanup_sensor", tf2::TimePointZero, tf2::durationFromSec(5.0),
      [gate](const tf2_ros::TransformStampedFuture & result) {
        try {
          result.get();
        } catch (const tf2::TransformException &) {
          return;
        }
        gate->block();
      });

    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = node_->now();
    transform.header.frame_id = "cleanup_odom";
    transform.child_frame_id = "cleanup_sensor";
    transform.transform.rotation.w = 1.0;
    broadcaster_.sendTransform(transform);
  }

private:
  // Retain the buffer independently so the callback cannot access a freed buffer.
  std::shared_ptr<tf2_ros::Buffer> buffer_;
  rclcpp::Node::SharedPtr node_;
  tf2_ros::StaticTransformBroadcaster broadcaster_;
  tf2_ros::TransformStampedFuture future_;
};

void expectCleanupWaits(
  const std::shared_ptr<TestAmclNode> & node, const std::shared_ptr<CallbackGate> & gate,
  const std::weak_ptr<int> & resource)
{
  auto started = std::make_shared<std::promise<void>>();
  auto cleanup_started = started->get_future();
  node->trackCleanup(started);
  auto cleanup = std::async(std::launch::async, [node]() {return node->cleanup().label();});

  EXPECT_EQ(cleanup_started.wait_for(5s), std::future_status::ready);
  EXPECT_EQ(cleanup.wait_for(150ms), std::future_status::timeout);
  EXPECT_FALSE(resource.expired());

  gate->release();
  EXPECT_EQ(cleanup.wait_for(5s), std::future_status::ready);
  EXPECT_EQ(cleanup.get(), "unconfigured");
  EXPECT_TRUE(resource.expired());
}

}  // namespace

TEST(AmclCleanup, KeepsFilterAliveWhileTfCallbackFinishes)
{
  RosContext context;
  auto node = std::make_shared<TestAmclNode>();
  ASSERT_EQ(node->configure().label(), "inactive");
  node->supplyEmptyMap();
  auto lifetime = node->filterLifetime();
  ASSERT_FALSE(lifetime.expired());

  auto gate = std::make_shared<CallbackGate>();
  ReleaseOnExit release(gate);
  TfCallback callback(node->buffer(), gate);
  const bool callback_started = gate->waitForCallback();
  ASSERT_TRUE(callback_started);
  expectCleanupWaits(node, gate, lifetime);
}

TEST(AmclCleanup, KeepsFilterAliveWhileHelperCallbackFinishesAndRestartsHelper)
{
  RosContext context;
  auto node = std::make_shared<TestAmclNode>();
  ASSERT_EQ(node->configure().label(), "inactive");
  node->supplyEmptyMap();
  auto lifetime = node->filterLifetime();
  ASSERT_FALSE(lifetime.expired());

  auto gate = std::make_shared<CallbackGate>();
  ReleaseOnExit release(gate);
  rclcpp::TimerBase::SharedPtr timer = node->helper()->create_wall_timer(
    10ms, [gate]() {gate->block();});
  const bool callback_started = gate->waitForCallback();
  ASSERT_TRUE(callback_started);
  expectCleanupWaits(node, gate, lifetime);
  timer->cancel();
  timer.reset();

  ASSERT_EQ(node->configure().label(), "inactive");
  node->supplyEmptyMap();
  auto restarted = std::make_shared<CallbackGate>();
  restarted->release();
  timer = node->helper()->create_wall_timer(10ms, [restarted]() {restarted->block();});
  const bool helper_restarted = restarted->waitForCallback();
  EXPECT_TRUE(helper_restarted);
  EXPECT_EQ(node->cleanup().label(), "unconfigured");
  timer->cancel();
}
