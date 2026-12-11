/*
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2017, Locus Robotics
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the copyright holder nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 */

#include <chrono>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "nav2_controller/plugins/simple_progress_checker.hpp"
#include "nav2_controller/plugins/pose_progress_checker.hpp"
#include "nav2_controller/plugins/composite_progress_checker.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "rclcpp/parameter_client.hpp"

using nav2_controller::SimpleProgressChecker;
using nav2_controller::PoseProgressChecker;
using nav2_controller::CompositeProgressChecker;

class TestLifecycleNode : public nav2::LifecycleNode
{
public:
  explicit TestLifecycleNode(const std::string & name)
  : nav2::LifecycleNode(name)
  {
  }

  nav2::CallbackReturn on_configure(const rclcpp_lifecycle::State &)
  {
    return nav2::CallbackReturn::SUCCESS;
  }

  nav2::CallbackReturn on_activate(const rclcpp_lifecycle::State &)
  {
    return nav2::CallbackReturn::SUCCESS;
  }

  nav2::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &)
  {
    return nav2::CallbackReturn::SUCCESS;
  }

  nav2::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &)
  {
    return nav2::CallbackReturn::SUCCESS;
  }

  nav2::CallbackReturn onShutdown(const rclcpp_lifecycle::State &)
  {
    return nav2::CallbackReturn::SUCCESS;
  }

  nav2::CallbackReturn onError(const rclcpp_lifecycle::State &)
  {
    return nav2::CallbackReturn::SUCCESS;
  }
};

bool checkMacro(
  nav2_core::ProgressChecker & pc,
  double x0, double y0, double theta0,
  double x1, double y1, double theta1,
  int delay)
{
  pc.reset();
  geometry_msgs::msg::PoseStamped pose0, pose1;
  pose0.pose.position.x = x0;
  pose0.pose.position.y = y0;
  pose0.pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(theta0);
  pose1.pose.position.x = x1;
  pose1.pose.position.y = y1;
  pose1.pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(theta1);
  EXPECT_TRUE(pc.check(pose0));
  rclcpp::sleep_for(std::chrono::milliseconds(delay));
  return pc.check(pose1);
}

// Feeds the progress checker one pose per period, given as (x, theta) by pose_at(step).
// Returns the number of poses checked before the first failed check, or steps if none failed.
int checkSequence(
  nav2_core::ProgressChecker & pc,
  const std::function<std::pair<double, double>(int)> & pose_at,
  int steps, int period_ms)
{
  pc.reset();
  for (int i = 0; i < steps; i++) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = pose_at(i).first;
    pose.pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(pose_at(i).second);
    if (!pc.check(pose)) {
      return i;
    }
    rclcpp::sleep_for(std::chrono::milliseconds(period_ms));
  }
  return steps;
}

TEST(SimpleProgressChecker, progress_checker_reset)
{
  auto x = std::make_shared<TestLifecycleNode>("progress_checker");

  nav2_core::ProgressChecker * pc = new SimpleProgressChecker;
  pc->reset();
  delete pc;
  EXPECT_TRUE(true);
}

TEST(SimpleProgressChecker, unit_tests)
{
  auto x = std::make_shared<TestLifecycleNode>("progress_checker");

  SimpleProgressChecker pc;
  pc.initialize(x, "nav2_controller");

  double time_allowance = 0.1;
  int half_time_allowance_ms = static_cast<int>(time_allowance * 0.5 * 1000);
  int twice_time_allowance_ms = static_cast<int>(time_allowance * 2.0 * 1000);

  auto rec_param = std::make_shared<rclcpp::AsyncParametersClient>(
    x->get_node_base_interface(), x->get_node_topics_interface(),
    x->get_node_graph_interface(),
    x->get_node_services_interface());

  auto results = rec_param->set_parameters_atomically(
    {rclcpp::Parameter("nav2_controller.movement_time_allowance", time_allowance)});

  rclcpp::spin_until_future_complete(
    x->get_node_base_interface(),
    results);

  EXPECT_EQ(
    x->get_parameter("nav2_controller.movement_time_allowance").as_double(),
    time_allowance);

  // BELOW time allowance (set to time_allowance)
  // no movement
  EXPECT_TRUE(checkMacro(pc, 0, 0, 0, 0, 0, 0, half_time_allowance_ms));
  // translation below required_movement_radius (default 0.5)
  EXPECT_TRUE(checkMacro(pc, 0, 0, 0, 0.25, 0, 0, half_time_allowance_ms));
  EXPECT_TRUE(checkMacro(pc, 0, 0, 0, 0, 0.25, 0, half_time_allowance_ms));
  // translation above required_movement_radius (default 0.5)
  EXPECT_TRUE(checkMacro(pc, 0, 0, 0, 1, 0, 0, half_time_allowance_ms));
  EXPECT_TRUE(checkMacro(pc, 0, 0, 0, 0, 1, 0, half_time_allowance_ms));

  // ABOVE time allowance (set to time_allowance)
  // no movement
  EXPECT_FALSE(checkMacro(pc, 0, 0, 0, 0, 0, 0, twice_time_allowance_ms));
  // translation below required_movement_radius (default 0.5)
  EXPECT_FALSE(checkMacro(pc, 0, 0, 0, 0.25, 0, 0, twice_time_allowance_ms));
  EXPECT_FALSE(checkMacro(pc, 0, 0, 0, 0, 0.25, 0, twice_time_allowance_ms));
  // translation above required_movement_radius (default 0.5)
  EXPECT_TRUE(checkMacro(pc, 0, 0, 0, 1, 0, 0, twice_time_allowance_ms));
  EXPECT_TRUE(checkMacro(pc, 0, 0, 0, 0, 1, 0, twice_time_allowance_ms));
}

TEST(SimpleProgressChecker, required_movement_radius) {
  auto lifecycle_node = std::make_shared<TestLifecycleNode>("progress_checker");

  SimpleProgressChecker progress_checker;
  progress_checker.initialize(lifecycle_node, "nav2_controller");

  auto parameters_client = std::make_shared<rclcpp::AsyncParametersClient>(
    lifecycle_node->get_node_base_interface(), lifecycle_node->get_node_topics_interface(),
    lifecycle_node->get_node_graph_interface(),
    lifecycle_node->get_node_services_interface());

  constexpr double radius = 0.25;
  constexpr double time_allowance = 0.05;
  constexpr double twice_time_allowance_ms = time_allowance * 2.0 * 1000;
  auto results = parameters_client->set_parameters_atomically(
    {rclcpp::Parameter("nav2_controller.required_movement_radius", radius),
      rclcpp::Parameter("nav2_controller.movement_time_allowance", time_allowance)});
  rclcpp::spin_until_future_complete(
    lifecycle_node->get_node_base_interface(),
    results);

  EXPECT_EQ(
    lifecycle_node->get_parameter("nav2_controller.required_movement_radius").as_double(),
    radius);

  // Test setting invalid values
  results = parameters_client->set_parameters_atomically(
    {rclcpp::Parameter("nav2_controller.required_movement_radius", -1.0)}
  );
  rclcpp::spin_until_future_complete(
    lifecycle_node->get_node_base_interface(),
    results);
  // Value should remain unchanged
  EXPECT_EQ(lifecycle_node->get_parameter("nav2_controller.required_movement_radius").as_double(),
    radius);

  // ABOVE time allowance (set to time_allowance)
  // no movement
  EXPECT_FALSE(checkMacro(progress_checker, 0, 0, 0, 0, 0, 0, twice_time_allowance_ms));
  // translation at required_movement_radius one axis
  EXPECT_FALSE(checkMacro(progress_checker, 0, 0, 0, radius, 0, 0, twice_time_allowance_ms));
  EXPECT_FALSE(checkMacro(progress_checker, 0, 0, 0, 0, radius, 0, twice_time_allowance_ms));
  auto axis = radius / std::sqrt(2);
  EXPECT_FALSE(checkMacro(progress_checker, 0, 0, 0, axis, axis, 0, twice_time_allowance_ms));
  // translation at required_movement_radius both axes

  // translation above required_movement_radius one axis
  auto above = radius + std::numeric_limits<double>::epsilon();
  EXPECT_TRUE(checkMacro(progress_checker, 0, 0, 0, above, 0, 0, twice_time_allowance_ms));
  EXPECT_TRUE(checkMacro(progress_checker, 0, 0, 0, 0, above, 0, twice_time_allowance_ms));
  // translation at required_movement_radius both axes
  auto above_axis = axis + std::numeric_limits<double>::epsilon();
  EXPECT_TRUE(
    checkMacro(progress_checker, 0, 0, 0, above_axis, above_axis, 0, twice_time_allowance_ms));
}

TEST(PoseProgressChecker, pose_progress_checker_reset)
{
  auto x = std::make_shared<TestLifecycleNode>("pose_progress_checker");

  PoseProgressChecker * rpc = new PoseProgressChecker;
  rpc->reset();
  delete rpc;
  EXPECT_TRUE(true);
}

TEST(PoseProgressChecker, unit_tests)
{
  auto x = std::make_shared<TestLifecycleNode>("pose_progress_checker");

  PoseProgressChecker rpc;
  rpc.initialize(x, "nav2_controller");

  double time_allowance = 0.1;
  int half_time_allowance_ms = static_cast<int>(time_allowance * 0.5 * 1000);
  int twice_time_allowance_ms = static_cast<int>(time_allowance * 2.0 * 1000);

  auto rec_param = std::make_shared<rclcpp::AsyncParametersClient>(
    x->get_node_base_interface(), x->get_node_topics_interface(),
    x->get_node_graph_interface(),
    x->get_node_services_interface());

  auto results = rec_param->set_parameters_atomically(
    {rclcpp::Parameter("nav2_controller.movement_time_allowance", time_allowance)});

  rclcpp::spin_until_future_complete(
    x->get_node_base_interface(),
    results);

  EXPECT_EQ(
    x->get_parameter("nav2_controller.movement_time_allowance").as_double(),
    time_allowance);

  // Test setting invalid values
  results = rec_param->set_parameters_atomically(
    {rclcpp::Parameter("nav2_controller.required_movement_angle", -1.0)}
  );
  rclcpp::spin_until_future_complete(
    x->get_node_base_interface(),
    results);
  // Value should remain unchanged
  EXPECT_EQ(x->get_parameter("nav2_controller.required_movement_angle").as_double(),
    0.5);

  // BELOW time allowance (set to time_allowance)
  // no movement
  EXPECT_TRUE(checkMacro(rpc, 0, 0, 0, 0, 0, 0, half_time_allowance_ms));
  // translation below required_movement_radius (default 0.5)
  EXPECT_TRUE(checkMacro(rpc, 0, 0, 0, 0.25, 0, 0, half_time_allowance_ms));
  EXPECT_TRUE(checkMacro(rpc, 0, 0, 0, 0, 0.25, 0, half_time_allowance_ms));
  // rotation below required_movement_angle (default 0.5)
  EXPECT_TRUE(checkMacro(rpc, 0, 0, 0, 0, 0, 0.25, half_time_allowance_ms));
  EXPECT_TRUE(checkMacro(rpc, 0, 0, 0, 0, 0, -0.25, half_time_allowance_ms));
  // translation above required_movement_radius (default 0.5)
  EXPECT_TRUE(checkMacro(rpc, 0, 0, 0, 1, 0, 0, half_time_allowance_ms));
  EXPECT_TRUE(checkMacro(rpc, 0, 0, 0, 0, 1, 0, half_time_allowance_ms));
  // rotation above required_movement_angle (default 0.5)
  EXPECT_TRUE(checkMacro(rpc, 0, 0, 0, 0, 0, 1, half_time_allowance_ms));
  EXPECT_TRUE(checkMacro(rpc, 0, 0, 0, 0, 0, -1, half_time_allowance_ms));

  // ABOVE time allowance (set to time_allowance)
  // no movement
  EXPECT_FALSE(checkMacro(rpc, 0, 0, 0, 0, 0, 0, twice_time_allowance_ms));
  // translation below required_movement_radius (default 0.5)
  EXPECT_FALSE(checkMacro(rpc, 0, 0, 0, 0.25, 0, 0, twice_time_allowance_ms));
  EXPECT_FALSE(checkMacro(rpc, 0, 0, 0, 0, 0.25, 0, twice_time_allowance_ms));
  // rotation below required_movement_angle (default 0.5)
  EXPECT_FALSE(checkMacro(rpc, 0, 0, 0, 0, 0, 0.25, twice_time_allowance_ms));
  EXPECT_FALSE(checkMacro(rpc, 0, 0, 0, 0, 0, -0.25, twice_time_allowance_ms));
  // translation above required_movement_radius (default 0.5)
  EXPECT_TRUE(checkMacro(rpc, 0, 0, 0, 1, 0, 0, twice_time_allowance_ms));
  EXPECT_TRUE(checkMacro(rpc, 0, 0, 0, 0, 1, 0, twice_time_allowance_ms));
  // rotation above required_movement_angle (default 0.5)
  EXPECT_TRUE(checkMacro(rpc, 0, 0, 0, 0, 0, 1, twice_time_allowance_ms));
  EXPECT_TRUE(checkMacro(rpc, 0, 0, 0, 0, 0, -1, twice_time_allowance_ms));
}

TEST(CompositeProgressChecker, composite_progress_checker_reset)
{
  auto x = std::make_shared<TestLifecycleNode>("composite_progress_checker");

  CompositeProgressChecker * cpc = new CompositeProgressChecker;
  cpc->reset();
  delete cpc;
  EXPECT_TRUE(true);
}

TEST(CompositeProgressChecker, invalid_configuration)
{
  auto x = std::make_shared<TestLifecycleNode>("composite_progress_checker");

  // No nested progress checker
  CompositeProgressChecker empty;
  EXPECT_THROW(empty.initialize(x, "empty"), std::runtime_error);

  // A nested progress checker without a plugin type
  x->declare_parameter("no_type.progress_checker_plugins", std::vector<std::string>{"nested"});
  CompositeProgressChecker no_type;
  EXPECT_THROW(no_type.initialize(x, "no_type"), pluginlib::PluginlibException);

  // A nested progress checker of a type that does not exist
  x->declare_parameter("bad_type.progress_checker_plugins", std::vector<std::string>{"nested"});
  x->declare_parameter("bad_type.nested.plugin", "nav2_controller::NoSuchProgressChecker");
  CompositeProgressChecker bad_type;
  EXPECT_THROW(bad_type.initialize(x, "bad_type"), pluginlib::PluginlibException);
}

TEST(CompositeProgressChecker, short_and_long_term)
{
  auto x = std::make_shared<TestLifecycleNode>("composite_progress_checker");

  double short_time_allowance = 0.1;
  double long_time_allowance = 0.5;
  int half_short_time_allowance_ms = static_cast<int>(short_time_allowance * 0.5 * 1000);
  int twice_short_time_allowance_ms = static_cast<int>(short_time_allowance * 2.0 * 1000);

  // A short-term check on the pose (required_movement_radius and required_movement_angle
  // at their default of 0.5) nested with a long-term check on the position only
  x->declare_parameter(
    "nav2_controller.progress_checker_plugins",
    std::vector<std::string>{"short_term", "long_term"});
  x->declare_parameter(
    "nav2_controller.short_term.plugin", "nav2_controller::PoseProgressChecker");
  x->declare_parameter("nav2_controller.short_term.movement_time_allowance", short_time_allowance);
  x->declare_parameter(
    "nav2_controller.long_term.plugin", "nav2_controller::SimpleProgressChecker");
  x->declare_parameter("nav2_controller.long_term.required_movement_radius", 3.0);
  x->declare_parameter("nav2_controller.long_term.movement_time_allowance", long_time_allowance);

  CompositeProgressChecker cpc;
  cpc.initialize(x, "nav2_controller");

  // Each nested progress checker has its own parameters
  EXPECT_EQ(
    x->get_parameter("nav2_controller.short_term.required_movement_radius").as_double(), 0.5);
  EXPECT_EQ(
    x->get_parameter("nav2_controller.short_term.required_movement_angle").as_double(), 0.5);
  EXPECT_EQ(
    x->get_parameter("nav2_controller.long_term.required_movement_radius").as_double(), 3.0);
  EXPECT_FALSE(x->has_parameter("nav2_controller.long_term.required_movement_angle"));

  // SHORT-TERM check, well below the long-term time allowance: same as a PoseProgressChecker
  // BELOW short-term time allowance
  // no movement
  EXPECT_TRUE(checkMacro(cpc, 0, 0, 0, 0, 0, 0, half_short_time_allowance_ms));
  // translation below short-term required_movement_radius
  EXPECT_TRUE(checkMacro(cpc, 0, 0, 0, 0.25, 0, 0, half_short_time_allowance_ms));
  // ABOVE short-term time allowance
  // no movement
  EXPECT_FALSE(checkMacro(cpc, 0, 0, 0, 0, 0, 0, twice_short_time_allowance_ms));
  // translation below short-term required_movement_radius
  EXPECT_FALSE(checkMacro(cpc, 0, 0, 0, 0.25, 0, 0, twice_short_time_allowance_ms));
  EXPECT_FALSE(checkMacro(cpc, 0, 0, 0, 0, 0.25, 0, twice_short_time_allowance_ms));
  // rotation below short-term required_movement_angle
  EXPECT_FALSE(checkMacro(cpc, 0, 0, 0, 0, 0, 0.25, twice_short_time_allowance_ms));
  // translation above short-term required_movement_radius
  EXPECT_TRUE(checkMacro(cpc, 0, 0, 0, 1, 0, 0, twice_short_time_allowance_ms));
  EXPECT_TRUE(checkMacro(cpc, 0, 0, 0, 0, 1, 0, twice_short_time_allowance_ms));
  // rotation above short-term required_movement_angle
  EXPECT_TRUE(checkMacro(cpc, 0, 0, 0, 0, 0, 1, twice_short_time_allowance_ms));
  EXPECT_TRUE(checkMacro(cpc, 0, 0, 0, 0, 0, -1, twice_short_time_allowance_ms));

  // LONG-TERM check, with a robot that always satisfies the short-term check
  const int steps = 20;
  const int period_ms = 50;
  const auto elapsed = [&](const rclcpp::Time & start) {return (x->now() - start).seconds();};

  // Back and forth by 1 m: above the short-term radius, below the long-term one.
  // Fails, and only once the long-term time allowance has elapsed.
  auto start = x->now();
  EXPECT_LT(
    checkSequence(cpc, [](int i) {return std::make_pair(i % 2 ? 1.0 : 0.0, 0.0);},
    steps, period_ms), steps);
  EXPECT_GT(elapsed(start), long_time_allowance);

  // Rotation on the spot: enough for the short-term check, but it is not long-term progress
  start = x->now();
  EXPECT_LT(
    checkSequence(cpc, [](int i) {return std::make_pair(0.0, 1.0 * i);},
    steps, period_ms), steps);
  EXPECT_GT(elapsed(start), long_time_allowance);

  // The failure does not outlive a reset
  cpc.reset();
  geometry_msgs::msg::PoseStamped pose;
  EXPECT_TRUE(cpc.check(pose));

  // Steady motion, 2 m per step: out of the long-term radius every other step
  EXPECT_EQ(
    checkSequence(cpc, [](int i) {return std::make_pair(2.0 * i, 0.0);},
    steps, period_ms), steps);

  // The parameters of a nested progress checker are dynamic. Back and forth by 1 m again,
  // with a long-term radius below that: long-term progress
  auto rec_param = std::make_shared<rclcpp::AsyncParametersClient>(
    x->get_node_base_interface(), x->get_node_topics_interface(),
    x->get_node_graph_interface(),
    x->get_node_services_interface());
  auto results = rec_param->set_parameters_atomically(
    {rclcpp::Parameter("nav2_controller.long_term.required_movement_radius", 0.75)});
  rclcpp::spin_until_future_complete(
    x->get_node_base_interface(),
    results);
  EXPECT_EQ(
    checkSequence(cpc, [](int i) {return std::make_pair(i % 2 ? 1.0 : 0.0, 0.0);},
    steps, period_ms), steps);

  // Initialized again (as on each activation of the controller server): same behaviour
  cpc.initialize(x, "nav2_controller");
  EXPECT_FALSE(checkMacro(cpc, 0, 0, 0, 0, 0, 0, twice_short_time_allowance_ms));
  EXPECT_TRUE(checkMacro(cpc, 0, 0, 0, 1, 0, 0, twice_short_time_allowance_ms));
}

TEST(CompositeProgressChecker, three_nested_progress_checkers)
{
  auto x = std::make_shared<TestLifecycleNode>("composite_progress_checker");

  // Two checks that a robot moving by 1 m per step satisfies (default radius of 0.5),
  // and a third one that it cannot satisfy
  x->declare_parameter(
    "two.progress_checker_plugins", std::vector<std::string>{"first", "second"});
  x->declare_parameter(
    "three.progress_checker_plugins", std::vector<std::string>{"first", "second", "third"});
  for (const std::string name : {"two.first", "two.second", "three.first", "three.second"}) {
    x->declare_parameter(name + ".plugin", "nav2_controller::SimpleProgressChecker");
  }
  x->declare_parameter("three.third.plugin", "nav2_controller::SimpleProgressChecker");
  x->declare_parameter("three.third.required_movement_radius", 100.0);
  x->declare_parameter("three.third.movement_time_allowance", 0.1);

  CompositeProgressChecker two, three;
  two.initialize(x, "two");
  three.initialize(x, "three");

  const int steps = 10;
  const int period_ms = 50;
  const auto forward = [](int i) {return std::make_pair(1.0 * i, 0.0);};
  EXPECT_EQ(checkSequence(two, forward, steps, period_ms), steps);
  EXPECT_LT(checkSequence(three, forward, steps, period_ms), steps);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);

  rclcpp::init(argc, argv);

  int result = RUN_ALL_TESTS();

  rclcpp::shutdown();

  return result;
}
