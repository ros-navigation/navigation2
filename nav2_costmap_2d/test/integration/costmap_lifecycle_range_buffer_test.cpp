// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <chrono>
#include <cstddef>
#include <mutex>
#include <memory>
#include <thread>
#include <vector>

#include "gtest/gtest.h"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/range_sensor_layer.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/executors.hpp"
#include "rclcpp/node_options.hpp"
#include "sensor_msgs/msg/range.hpp"

using namespace std::chrono_literals;

namespace nav2_costmap_2d
{
class RangeSensorLayerBufferTestAccess
{
public:
  static std::size_t pendingMessages(RangeSensorLayer & layer)
  {
    std::lock_guard<std::mutex> lock(layer.range_message_mutex_);
    return layer.range_msgs_buffer_.size();
  }

  static std::size_t subscriptionCount(const RangeSensorLayer & layer)
  {
    return layer.range_subs_.size();
  }
};
}  // namespace nav2_costmap_2d

TEST(CostmapLifecycleRangeBuffer, DoesNotAccumulateWhileParentIsInactive)
{
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({
      {"global_frame", "map"},
      {"robot_base_frame", "map"},
      {"initial_transform_timeout", 0.0},
      {"update_frequency", 1.0},
      {"publish_frequency", 0.0},
      {"plugins", std::vector<std::string>{"range_layer"}},
      {"range_layer.plugin", "nav2_costmap_2d::RangeSensorLayer"},
      {"range_layer.topics", std::vector<std::string>{"/range_lifecycle_probe"}},
      {"range_layer.input_sensor_type", "ALL"},
    });

    auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>(options);
    auto publisher_node = std::make_shared<rclcpp::Node>("range_lifecycle_probe_publisher");
    auto publisher = publisher_node->create_publisher<sensor_msgs::msg::Range>(
      "/range_lifecycle_probe", rclcpp::SensorDataQoS());

    ASSERT_EQ(
      costmap->configure().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(
      costmap->activate().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

    auto layer = std::static_pointer_cast<nav2_costmap_2d::RangeSensorLayer>(
      costmap->getLayeredCostmap()->getPlugins()->at(0));
    ASSERT_EQ(nav2_costmap_2d::RangeSensorLayerBufferTestAccess::subscriptionCount(*layer), 1u);

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(costmap->get_node_base_interface());
    executor.add_node(publisher_node);
    std::thread executor_thread([&executor]() {executor.spin();});

    EXPECT_EQ(
      costmap->deactivate().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

    for (int i = 0; i < 2000; ++i) {
      sensor_msgs::msg::Range msg;
      msg.header.stamp = publisher_node->now();
      msg.header.frame_id = "map";
      msg.radiation_type = sensor_msgs::msg::Range::INFRARED;
      msg.field_of_view = 0.1f;
      msg.min_range = 0.05f;
      msg.max_range = 5.0f;
      msg.range = 1.0f;
      publisher->publish(msg);
      std::this_thread::sleep_for(1ms);
    }

    std::this_thread::sleep_for(200ms);
    EXPECT_EQ(nav2_costmap_2d::RangeSensorLayerBufferTestAccess::subscriptionCount(*layer), 1u);
    EXPECT_EQ(nav2_costmap_2d::RangeSensorLayerBufferTestAccess::pendingMessages(*layer), 0u);

    EXPECT_EQ(
      costmap->activate().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    std::this_thread::sleep_for(100ms);
    EXPECT_EQ(nav2_costmap_2d::RangeSensorLayerBufferTestAccess::subscriptionCount(*layer), 1u);

    costmap->deactivate();
    executor.cancel();
    executor_thread.join();
    costmap->cleanup();
    costmap->shutdown();
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(0, nullptr);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
