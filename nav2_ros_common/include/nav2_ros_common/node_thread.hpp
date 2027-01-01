// Copyright (c) 2019 Intel Corporation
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

#ifndef NAV2_ROS_COMMON__NODE_THREAD_HPP_
#define NAV2_ROS_COMMON__NODE_THREAD_HPP_

#include <future>
#include <memory>
#include <thread>

#include "rclcpp/executor.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/node_interfaces/node_base_interface.hpp"
#include "rclcpp/version.h"

namespace nav2
{
/**
 * @class nav2::NodeThread
 * @brief A background thread to process node/executor callbacks
 */
class NodeThread
{
public:
  /**
   * @brief A background thread to process node callbacks constructor
   * @param node_base Interface to Node to spin in thread
   */
  explicit NodeThread(
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base)
  : node_(node_base)
  {
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    thread_ = std::make_unique<std::thread>(
      [&]()
      {
        executor_->add_node(node_);
        spin();
        executor_->remove_node(node_);
      });
  }

  /**
   * @brief A background thread to process executor's callbacks constructor
   * @param executor Interface to executor to spin in thread
   */
  explicit NodeThread(
    rclcpp::executors::SingleThreadedExecutor::SharedPtr executor)
  : executor_(executor)
  {
    thread_ = std::make_unique<std::thread>(
      [&]() {
        spin();
      });
  }

  /**
   * @brief A background thread to process node callbacks constructor
   * @param node Node pointer to spin in thread
   */
  template<typename NodeT>
  explicit NodeThread(NodeT node)
  : NodeThread(node->get_node_base_interface())
  {}

  /**
   * @brief A destructor
   */
  ~NodeThread()
  {
    // Set the future before cancel(), because cancel() wakes up spin() to check it
    stop_.set_value();
    executor_->cancel();
    thread_->join();
  }

protected:
  /**
   * @brief Spin until the destructor asks to stop
   */
  void spin()
  {
    // Before rclcpp 33.1.0, a cancel() sent before the executor starts spinning is lost,
    // see https://github.com/ros2/rclcpp/issues/3172
#if RCLCPP_VERSION_GTE(33, 1, 0)
    executor_->spin();
#else
    executor_->spin_until_future_complete(stop_.get_future());
#endif
  }

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_;
  std::promise<void> stop_;
  std::unique_ptr<std::thread> thread_;
  rclcpp::Executor::SharedPtr executor_;
};

}  // namespace nav2

#endif  // NAV2_ROS_COMMON__NODE_THREAD_HPP_
