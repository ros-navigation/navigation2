// Copyright (c) 2026 Open Navigation LLC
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

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <thread>

#include "gtest/gtest.h"
#include "nav2_ros_common/node_thread.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class NodeThreadTester : public nav2::NodeThread
{
public:
  using nav2::NodeThread::NodeThread;
  rclcpp::Executor::SharedPtr getExecutor() {return executor_;}
};

// Destroy the thread, but don't let the test hang when it doesn't stop
bool stops(std::unique_ptr<NodeThreadTester> thread)
{
  auto executor = thread->getExecutor();
  auto destroyed = std::async(std::launch::async, [&thread]() {thread.reset();});
  if (destroyed.wait_for(10s) == std::future_status::ready) {
    return true;
  }
  executor->cancel();
  return false;
}

TEST(NodeThreadTest, StopsRightAfterCreationWithExecutor)
{
  for (int i = 0; i < 1000; ++i) {
    auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    ASSERT_TRUE(stops(std::make_unique<NodeThreadTester>(executor))) << "round " << i;
  }
}

TEST(NodeThreadTest, StopsRightAfterCreationWithNode)
{
  auto node = std::make_shared<rclcpp::Node>("node_thread_test");
  for (int i = 0; i < 1000; ++i) {
    ASSERT_TRUE(stops(std::make_unique<NodeThreadTester>(node))) << "round " << i;
  }
}

// An early stop must not carry over to the next thread that uses the executor
TEST(NodeThreadTest, ReusesExecutorAfterEarlyStop)
{
  auto node = std::make_shared<rclcpp::Node>("node_thread_test");
  for (int i = 0; i < 200; ++i) {
    auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor->add_node(node);
    ASSERT_TRUE(stops(std::make_unique<NodeThreadTester>(executor))) << "round " << i;

    std::promise<void> called;
    auto timer = node->create_wall_timer(
      1ms, [&called](rclcpp::TimerBase & self) {
        self.cancel();
        called.set_value();
      });
    auto thread = std::make_unique<NodeThreadTester>(executor);
    EXPECT_EQ(called.get_future().wait_for(5s), std::future_status::ready) << "round " << i;
    ASSERT_TRUE(stops(std::move(thread))) << "round " << i;
    ASSERT_FALSE(HasFailure());
    executor->remove_node(node);
  }
}

TEST(NodeThreadTest, StopsDuringCallback)
{
  auto node = std::make_shared<rclcpp::Node>("node_thread_test");
  std::promise<void> started;
  std::atomic<bool> finished{false};
  auto timer = node->create_wall_timer(
    1ms, [&]() {
      if (!finished) {
        started.set_value();
        std::this_thread::sleep_for(200ms);
        finished = true;
      }
    });
  auto thread = std::make_unique<NodeThreadTester>(node);
  ASSERT_EQ(started.get_future().wait_for(10s), std::future_status::ready);
  EXPECT_TRUE(stops(std::move(thread)));
  EXPECT_TRUE(finished);
}

TEST(NodeThreadTest, StopsAfterShutdown)
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  rclcpp::ExecutorOptions options;
  options.context = context;
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>(options);
  auto thread = std::make_unique<NodeThreadTester>(executor);
  context->shutdown("test");
  EXPECT_TRUE(stops(std::move(thread)));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
