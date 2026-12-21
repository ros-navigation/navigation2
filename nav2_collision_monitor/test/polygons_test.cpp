// Copyright (c) 2022 Samsung R&D Institute Russia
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

#include <math.h>
#include <chrono>
#include <cmath>
#include <memory>
#include <utility>
#include <vector>
#include <string>
#include <limits>
#include <thread>
#include <unordered_map>

#include "rclcpp/duration.hpp"
#include "rclcpp/exceptions.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/parameter.hpp"
#include "rclcpp/parameter_value.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp/utilities.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "geometry_msgs/msg/point32.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"

#include "nav2_ros_common/transform_manager.hpp"

#include "nav2_collision_monitor/types.hpp"
#include "nav2_collision_monitor/polygon.hpp"
#include "nav2_collision_monitor/circle.hpp"

using namespace std::chrono_literals;

static constexpr double EPSILON = std::numeric_limits<float>::epsilon();

static const char BASE_FRAME_ID[]{"base_link"};
static const char BASE2_FRAME_ID[]{"base2_link"};
static const char FOOTPRINT_TOPIC[]{"footprint"};
static const char POLYGON_SUB_TOPIC[]{"polygon_sub"};
static const char POLYGON_PUB_TOPIC[]{"polygon_pub"};
static const char POLYGON_NAME[]{"TestPolygon"};
static const char CIRCLE_NAME[]{"TestCircle"};
static const char OBSERVATION_SOURCE_NAME[]{"source"};
static const std::vector<double> SQUARE_POLYGON {
  0.5, 0.5, 0.5, -0.5, -0.5, -0.5, -0.5, 0.5};
static const std::vector<double> ARBITRARY_POLYGON {
  1.0, 1.0, 1.0, 0.0, 2.0, 0.0, 2.0, -1.0, -1.0, -1.0, -1.0, 1.0};
static const char SQUARE_POLYGON_STR[]{
  "[[0.5, 0.5], [0.5, -0.5], [-0.5, -0.5], [-0.5, 0.5]]"};
static const char ARBITRARY_POLYGON_STR[]{
  "[[1.0, 1.0], [1.0, 0.0], [2.0, 0.0], [2.0, -1.0], [-1.0, -1.0], [-1.0, 1.0]]"};
static const char INCORRECT_POINTS_1_STR[]{
  "[[0.5, 0.5], [0.5, -0.5], [-0.5, -0.5]]"
};
static const char INCORRECT_POINTS_2_STR[]{
  "[[0.5, 0.5], [0.5, -0.5], [-0.5, -0.5], [-0.5, 0.5], [0]]"
};
static const char INVALID_POINTS_STR[]{
  "[[[0.5, 0.5], [0.5, -0.5], [-0.5, -0.5], [-0.5, 0.5], 0]]"
};
static const double CIRCLE_RADIUS{0.5};
static const int MIN_POINTS{2};
static const double SLOWDOWN_RATIO{0.7};
static const double LINEAR_LIMIT{0.4};
static const double ANGULAR_LIMIT{0.09};
static const double TIME_BEFORE_COLLISION{1.0};
static const double SIMULATION_TIME_STEP{0.01};
static const double TRANSFORM_TOLERANCE{0.1};

class TestNode : public nav2::LifecycleNode
{
public:
  TestNode()
  : nav2::LifecycleNode("test_node"), polygon_received_(nullptr)
  {}

  ~TestNode()
  {
    polygon_pub_.reset();
    footprint_pub_.reset();
  }

  nav2::CallbackReturn on_configure(const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    polygon_sub_ = this->create_subscription<geometry_msgs::msg::PolygonStamped>(
      POLYGON_PUB_TOPIC,
      std::bind(&TestNode::polygonCallback, this, std::placeholders::_1));
    return nav2::CallbackReturn::SUCCESS;
  }

  void publishPolygon(const std::string & frame_id, const bool is_correct)
  {
    polygon_pub_ = this->create_publisher<geometry_msgs::msg::PolygonStamped>(
      POLYGON_SUB_TOPIC, rclcpp::SystemDefaultsQoS());
    polygon_pub_->on_activate();

    std::unique_ptr<geometry_msgs::msg::PolygonStamped> msg =
      std::make_unique<geometry_msgs::msg::PolygonStamped>();

    unsigned int polygon_size;
    if (is_correct) {
      polygon_size = SQUARE_POLYGON.size();
    } else {
      polygon_size = 2;
    }

    msg->header.frame_id = frame_id;
    msg->header.stamp = this->now();

    geometry_msgs::msg::Point32 p;
    for (unsigned int i = 0; i < polygon_size; i = i + 2) {
      p.x = SQUARE_POLYGON[i];
      p.y = SQUARE_POLYGON[i + 1];
      msg->polygon.points.push_back(p);
    }

    polygon_pub_->publish(std::move(msg));
  }

  void publishRadius()
  {
    radius_pub_ = this->create_publisher<std_msgs::msg::Float32>(
      POLYGON_SUB_TOPIC, rclcpp::SystemDefaultsQoS());
    radius_pub_->on_activate();

    std::unique_ptr<std_msgs::msg::Float32> msg = std::make_unique<std_msgs::msg::Float32>();
    msg->data = CIRCLE_RADIUS;

    radius_pub_->publish(std::move(msg));
  }

  void publishFootprint(const std::string & frame_id = BASE_FRAME_ID)
  {
    footprint_pub_ = this->create_publisher<geometry_msgs::msg::PolygonStamped>(
      FOOTPRINT_TOPIC, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
    footprint_pub_->on_activate();

    std::unique_ptr<geometry_msgs::msg::PolygonStamped> msg =
      std::make_unique<geometry_msgs::msg::PolygonStamped>();

    msg->header.frame_id = frame_id;
    msg->header.stamp = this->now();

    geometry_msgs::msg::Point32 p;
    for (unsigned int i = 0; i < SQUARE_POLYGON.size(); i = i + 2) {
      p.x = SQUARE_POLYGON[i];
      p.y = SQUARE_POLYGON[i + 1];
      msg->polygon.points.push_back(p);
    }

    footprint_pub_->publish(std::move(msg));
  }

  void polygonCallback(geometry_msgs::msg::PolygonStamped::ConstSharedPtr msg)
  {
    polygon_received_ = msg;
  }

  geometry_msgs::msg::PolygonStamped::ConstSharedPtr getPolygonReceived()
  {
    return polygon_received_;
  }

private:
  nav2::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr polygon_pub_;
  nav2::Publisher<std_msgs::msg::Float32>::SharedPtr radius_pub_;
  nav2::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr
    footprint_pub_;
  nav2::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr polygon_sub_;

  geometry_msgs::msg::PolygonStamped::ConstSharedPtr polygon_received_;
};  // TestNode

class PolygonWrapper : public nav2_collision_monitor::Polygon
{
public:
  PolygonWrapper(
    const nav2::LifecycleNode::WeakPtr & node,
    const std::string & polygon_name,
    const nav2::TransformManager::SharedPtr transform_manager,
    const std::string & base_frame_id,
    double transform_tolerance)
  : nav2_collision_monitor::Polygon(
      node, polygon_name, transform_manager, base_frame_id, transform_tolerance)
  {
  }

  double getSimulationTimeStep() const
  {
    return simulation_time_step_;
  }

  double isVisualize() const
  {
    return visualize_;
  }
};  // PolygonWrapper

class CircleWrapper : public nav2_collision_monitor::Circle
{
public:
  CircleWrapper(
    const nav2::LifecycleNode::WeakPtr & node,
    const std::string & polygon_name,
    const nav2::TransformManager::SharedPtr transform_manager,
    const std::string & base_frame_id,
    double transform_tolerance)
  : nav2_collision_monitor::Circle(
      node, polygon_name, transform_manager, base_frame_id, transform_tolerance)
  {
  }

  double getRadius() const
  {
    return radius_;
  }

  double getRadiusSquared() const
  {
    return radius_squared_;
  }
};  // CircleWrapper

class Tester : public ::testing::Test
{
public:
  Tester();
  ~Tester();

protected:
  // Working with parameters
  void setCommonParameters(
    const std::string & polygon_name, const std::string & action_type,
    const std::vector<std::string> & observation_sources =
    std::vector<std::string>({OBSERVATION_SOURCE_NAME}),
    const std::vector<std::string> & sources_names = std::vector<std::string>());
  void setPolygonParameters(
    const char * points,
    const bool is_static);
  void setCircleParameters(const double radius, const bool is_static);
  bool checkUndeclaredParameter(const std::string & polygon_name, const std::string & param);
  // Creating routines
  void createPolygon(const std::string & action_type, const bool is_static);
  void createCircle(const std::string & action_type, const bool is_static);

  void sendTransforms(double shift);

  // Wait until polygon will be received
  bool waitPolygon(
    const std::chrono::nanoseconds & timeout,
    std::vector<nav2_collision_monitor::Point> & poly);

  geometry_msgs::msg::PolygonStamped::ConstSharedPtr waitPolygonReceived(
    const std::chrono::nanoseconds & timeout);

  // Wait until circle polygon radius will be received
  bool waitRadius(const std::chrono::nanoseconds & timeout);

  // Wait until footprint will be received
  bool waitFootprint(
    const std::chrono::nanoseconds & timeout,
    std::vector<nav2_collision_monitor::Point> & footprint);

  std::shared_ptr<TestNode> test_node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;

  std::shared_ptr<PolygonWrapper> polygon_;
  std::shared_ptr<CircleWrapper> circle_;

  nav2::TransformManager::SharedPtr transform_manager_;
};  // Tester

Tester::Tester()
{
  test_node_ = std::make_shared<TestNode>();
  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(test_node_->get_node_base_interface());
  test_node_->configure();
  test_node_->activate();

  transform_manager_ = nav2::create_transform_manager(test_node_);
}

Tester::~Tester()
{
  polygon_.reset();
  circle_.reset();

  test_node_->deactivate();
  test_node_->cleanup();
  test_node_.reset();

  transform_manager_.reset();
}

void Tester::setCommonParameters(
  const std::string & polygon_name, const std::string & action_type,
  const std::vector<std::string> & observation_sources,
  const std::vector<std::string> & sources_names)
{
  test_node_->declare_parameter(
    polygon_name + ".action_type", rclcpp::ParameterValue(action_type));

  test_node_->declare_parameter(
    polygon_name + ".min_points", rclcpp::ParameterValue(MIN_POINTS));

  test_node_->declare_parameter(
    polygon_name + ".slowdown_ratio", rclcpp::ParameterValue(SLOWDOWN_RATIO));

  test_node_->declare_parameter(
    polygon_name + ".linear_limit", rclcpp::ParameterValue(LINEAR_LIMIT));

  test_node_->declare_parameter(
    polygon_name + ".angular_limit", rclcpp::ParameterValue(ANGULAR_LIMIT));

  test_node_->declare_parameter(
    polygon_name + ".time_before_collision",
    rclcpp::ParameterValue(TIME_BEFORE_COLLISION));

  test_node_->declare_parameter(
    polygon_name + ".simulation_time_step", rclcpp::ParameterValue(SIMULATION_TIME_STEP));

  test_node_->declare_parameter(
    polygon_name + ".visualize", rclcpp::ParameterValue(true));

  test_node_->declare_parameter(
    polygon_name + ".polygon_pub_topic", rclcpp::ParameterValue(POLYGON_PUB_TOPIC));

  test_node_->declare_parameter(
    "observation_sources", rclcpp::ParameterValue(observation_sources));

  if (!sources_names.empty()) {
    test_node_->declare_parameter(
      polygon_name + ".sources_names", rclcpp::ParameterValue(sources_names));
  }
}

void Tester::setPolygonParameters(
  const char * points, const bool is_static)
{
  if (is_static) {
    test_node_->declare_parameter(
      std::string(POLYGON_NAME) + ".points", rclcpp::ParameterValue(points));
  } else {
    test_node_->declare_parameter(
      std::string(POLYGON_NAME) + ".polygon_sub_topic", rclcpp::ParameterValue(POLYGON_SUB_TOPIC));

    test_node_->declare_parameter(
      std::string(POLYGON_NAME) + ".footprint_topic", rclcpp::ParameterValue(FOOTPRINT_TOPIC));
  }
}

void Tester::setCircleParameters(const double radius, const bool is_static)
{
  if (is_static) {
    test_node_->declare_parameter(
      std::string(CIRCLE_NAME) + ".radius", rclcpp::ParameterValue(radius));
  } else {
    test_node_->declare_parameter(
      std::string(CIRCLE_NAME) + ".polygon_sub_topic", rclcpp::ParameterValue(POLYGON_SUB_TOPIC));
  }
}

bool Tester::checkUndeclaredParameter(const std::string & polygon_name, const std::string & param)
{
  bool ret = false;

  // Check that parameter is not set after configuring
  try {
    test_node_->get_parameter(polygon_name + "." + param);
  } catch (std::exception & ex) {
    std::string message = ex.what();
    if (message.find("." + param) != std::string::npos &&
      message.find("is not initialized") != std::string::npos)
    {
      ret = true;
    }
  }
  return ret;
}

void Tester::createPolygon(const std::string & action_type, const bool is_static)
{
  setCommonParameters(POLYGON_NAME, action_type);
  setPolygonParameters(SQUARE_POLYGON_STR, is_static);

  polygon_ = std::make_shared<PolygonWrapper>(
    test_node_->weak_from_this(), POLYGON_NAME,
    transform_manager_, BASE_FRAME_ID, TRANSFORM_TOLERANCE);
  ASSERT_TRUE(polygon_->configure());
  polygon_->activate();
}

void Tester::createCircle(const std::string & action_type, const bool is_static)
{
  setCommonParameters(CIRCLE_NAME, action_type);
  setCircleParameters(CIRCLE_RADIUS, is_static);

  circle_ = std::make_shared<CircleWrapper>(
    test_node_->weak_from_this(), CIRCLE_NAME,
    transform_manager_, BASE_FRAME_ID, TRANSFORM_TOLERANCE);
  ASSERT_TRUE(circle_->configure());
  circle_->activate();
}

void Tester::sendTransforms(double shift)
{
  geometry_msgs::msg::TransformStamped transform;

  // base_frame -> base2_frame transform
  transform.header.frame_id = BASE_FRAME_ID;
  transform.child_frame_id = BASE2_FRAME_ID;

  transform.header.stamp = test_node_->now();
  transform.transform.translation.x = shift;
  transform.transform.translation.y = shift;
  transform.transform.translation.z = 0.0;
  transform.transform.rotation.x = 0.0;
  transform.transform.rotation.y = 0.0;
  transform.transform.rotation.z = 0.0;
  transform.transform.rotation.w = 1.0;

  transform_manager_->sendTransform(transform);
}

geometry_msgs::msg::PolygonStamped::ConstSharedPtr Tester::waitPolygonReceived(
  const std::chrono::nanoseconds & timeout)
{
  rclcpp::Time start_time = test_node_->now();
  while (rclcpp::ok() && test_node_->now() - start_time <= rclcpp::Duration(timeout)) {
    auto polygon = test_node_->getPolygonReceived();
    if (polygon) {
      return polygon;
    }
    executor_->spin_some();
    std::this_thread::sleep_for(10ms);
  }
  return nullptr;
}

bool Tester::waitPolygon(
  const std::chrono::nanoseconds & timeout,
  std::vector<nav2_collision_monitor::Point> & poly)
{
  rclcpp::Time start_time = test_node_->now();
  while (rclcpp::ok() && test_node_->now() - start_time <= rclcpp::Duration(timeout)) {
    polygon_->getPolygon(poly);
    if (poly.size() > 0) {
      return true;
    }
    executor_->spin_some();
    std::this_thread::sleep_for(10ms);
  }
  return false;
}

bool Tester::waitRadius(const std::chrono::nanoseconds & timeout)
{
  rclcpp::Time start_time = test_node_->now();
  while (rclcpp::ok() && test_node_->now() - start_time <= rclcpp::Duration(timeout)) {
    if (circle_->isShapeSet()) {
      return true;
    }
    executor_->spin_some();
    std::this_thread::sleep_for(10ms);
  }
  return false;
}

bool Tester::waitFootprint(
  const std::chrono::nanoseconds & timeout,
  std::vector<nav2_collision_monitor::Point> & footprint)
{
  rclcpp::Time start_time = test_node_->now();
  nav2_collision_monitor::Velocity vel{0.0, 0.0, 0.0};
  while (rclcpp::ok() && test_node_->now() - start_time <= rclcpp::Duration(timeout)) {
    polygon_->updatePolygon(vel);
    polygon_->getPolygon(footprint);
    if (footprint.size() > 0) {
      return true;
    }
    executor_->spin_some();
    std::this_thread::sleep_for(10ms);
  }
  return false;
}

TEST_F(Tester, testPolygonGetStopParameters)
{
  createPolygon("stop", true);

  // Check that common parameters set correctly
  EXPECT_EQ(polygon_->getName(), POLYGON_NAME);
  EXPECT_EQ(polygon_->getActionType(), nav2_collision_monitor::STOP);
  EXPECT_EQ(polygon_->getMinPoints(), MIN_POINTS);
  EXPECT_EQ(polygon_->isVisualize(), true);

  // Check that polygon set correctly
  std::vector<nav2_collision_monitor::Point> poly;
  polygon_->getPolygon(poly);
  ASSERT_EQ(poly.size(), 4u);
  EXPECT_NEAR(poly[0].x, SQUARE_POLYGON[0], EPSILON);
  EXPECT_NEAR(poly[0].y, SQUARE_POLYGON[1], EPSILON);
  EXPECT_NEAR(poly[1].x, SQUARE_POLYGON[2], EPSILON);
  EXPECT_NEAR(poly[1].y, SQUARE_POLYGON[3], EPSILON);
  EXPECT_NEAR(poly[2].x, SQUARE_POLYGON[4], EPSILON);
  EXPECT_NEAR(poly[2].y, SQUARE_POLYGON[5], EPSILON);
  EXPECT_NEAR(poly[3].x, SQUARE_POLYGON[6], EPSILON);
  EXPECT_NEAR(poly[3].y, SQUARE_POLYGON[7], EPSILON);
}

TEST_F(Tester, testPolygonGetSlowdownParameters)
{
  createPolygon("slowdown", true);

  // Check that common parameters set correctly
  EXPECT_EQ(polygon_->getName(), POLYGON_NAME);
  EXPECT_EQ(polygon_->getActionType(), nav2_collision_monitor::SLOWDOWN);
  EXPECT_EQ(polygon_->getMinPoints(), MIN_POINTS);
  EXPECT_EQ(polygon_->isVisualize(), true);
  // Check that slowdown_ratio is correct
  EXPECT_NEAR(polygon_->getSlowdownRatio(), SLOWDOWN_RATIO, EPSILON);
}

TEST_F(Tester, testPolygonGetLimitParameters)
{
  createPolygon("limit", true);

  // Check that common parameters set correctly
  EXPECT_EQ(polygon_->getName(), POLYGON_NAME);
  EXPECT_EQ(polygon_->getActionType(), nav2_collision_monitor::LIMIT);
  EXPECT_EQ(polygon_->getMinPoints(), MIN_POINTS);
  EXPECT_EQ(polygon_->isVisualize(), true);
  // Check that limit params are correct
  EXPECT_NEAR(polygon_->getLinearLimit(), LINEAR_LIMIT, EPSILON);
  EXPECT_NEAR(polygon_->getAngularLimit(), ANGULAR_LIMIT, EPSILON);
}

TEST_F(Tester, testPolygonGetApproachParameters)
{
  createPolygon("approach", true);

  // Check that common parameters set correctly
  EXPECT_EQ(polygon_->getName(), POLYGON_NAME);
  EXPECT_EQ(polygon_->getActionType(), nav2_collision_monitor::APPROACH);
  EXPECT_EQ(polygon_->getMinPoints(), MIN_POINTS);
  EXPECT_EQ(polygon_->isVisualize(), true);
  // Check that time_before_collision and simulation_time_step are correct
  EXPECT_NEAR(polygon_->getTimeBeforeCollision(), TIME_BEFORE_COLLISION, EPSILON);
  EXPECT_NEAR(polygon_->getSimulationTimeStep(), SIMULATION_TIME_STEP, EPSILON);
}

TEST_F(Tester, testCircleGetParameters)
{
  createCircle("approach", true);

  // Check that common parameters set correctly
  EXPECT_EQ(circle_->getName(), CIRCLE_NAME);
  EXPECT_EQ(circle_->getActionType(), nav2_collision_monitor::APPROACH);
  EXPECT_EQ(circle_->getMinPoints(), MIN_POINTS);

  // Check that Circle-specific parameters were set correctly
  EXPECT_NEAR(circle_->getRadius(), CIRCLE_RADIUS, EPSILON);
  EXPECT_NEAR(circle_->getRadiusSquared(), CIRCLE_RADIUS * CIRCLE_RADIUS, EPSILON);
}

TEST_F(Tester, testPolygonUndeclaredActionType)
{
  // "action_type" parameter is not initialized
  polygon_ = std::make_shared<PolygonWrapper>(
    test_node_->weak_from_this(), POLYGON_NAME,
    transform_manager_, BASE_FRAME_ID, TRANSFORM_TOLERANCE);
  ASSERT_FALSE(polygon_->configure());
  // Check that "action_type" parameter is not set after configuring
  ASSERT_TRUE(checkUndeclaredParameter(POLYGON_NAME, "action_type"));
}

TEST_F(Tester, testPolygonUndeclaredPoints)
{
  // "points" and "polygon_sub_topic" parameters are not initialized
  test_node_->declare_parameter(
    std::string(POLYGON_NAME) + ".action_type", rclcpp::ParameterValue("stop"));
  polygon_ = std::make_shared<PolygonWrapper>(
    test_node_->weak_from_this(), POLYGON_NAME,
    transform_manager_, BASE_FRAME_ID, TRANSFORM_TOLERANCE);
  ASSERT_FALSE(polygon_->configure());
  // Check that "points" and "polygon_sub_topic" parameters are not set after configuring
  ASSERT_TRUE(checkUndeclaredParameter(POLYGON_NAME, "points"));
  ASSERT_TRUE(checkUndeclaredParameter(POLYGON_NAME, "polygon_sub_topic"));
}

TEST_F(Tester, testPolygonIncorrectActionType)
{
  setCommonParameters(POLYGON_NAME, "incorrect_action_type");
  setPolygonParameters(SQUARE_POLYGON_STR, true);

  polygon_ = std::make_shared<PolygonWrapper>(
    test_node_->weak_from_this(), POLYGON_NAME,
    transform_manager_, BASE_FRAME_ID, TRANSFORM_TOLERANCE);
  ASSERT_FALSE(polygon_->configure());
}

TEST_F(Tester, testPolygonIncorrectPoints1)
{
  setCommonParameters(POLYGON_NAME, "stop");

  // Triangle points
  test_node_->declare_parameter(
    std::string(POLYGON_NAME) + ".points", rclcpp::ParameterValue(INCORRECT_POINTS_1_STR));

  polygon_ = std::make_shared<PolygonWrapper>(
    test_node_->weak_from_this(), POLYGON_NAME,
    transform_manager_, BASE_FRAME_ID, TRANSFORM_TOLERANCE);
  ASSERT_FALSE(polygon_->configure());
}

TEST_F(Tester, testPolygonIncorrectPoints2)
{
  setCommonParameters(POLYGON_NAME, "stop");

  // Odd number of elements
  test_node_->declare_parameter(
    std::string(POLYGON_NAME) + ".points", rclcpp::ParameterValue(INCORRECT_POINTS_2_STR));

  polygon_ = std::make_shared<PolygonWrapper>(
    test_node_->weak_from_this(), POLYGON_NAME,
    transform_manager_, BASE_FRAME_ID, TRANSFORM_TOLERANCE);
  ASSERT_FALSE(polygon_->configure());
}

// Testcase for deprecated "max_points" parameter
TEST_F(Tester, testPolygonMaxPoints)
{
  setCommonParameters(POLYGON_NAME, "stop");
  setPolygonParameters(SQUARE_POLYGON_STR, true);

  const int max_points = 5;
  test_node_->declare_parameter(
    std::string(POLYGON_NAME) + ".max_points", rclcpp::ParameterValue(max_points));

  polygon_ = std::make_shared<PolygonWrapper>(
    test_node_->weak_from_this(), POLYGON_NAME,
    transform_manager_, BASE_FRAME_ID, TRANSFORM_TOLERANCE);
  ASSERT_TRUE(polygon_->configure());
  EXPECT_EQ(polygon_->getMinPoints(), max_points + 1);
}

TEST_F(Tester, testCircleUndeclaredRadius)
{
  setCommonParameters(CIRCLE_NAME, "stop");

  circle_ = std::make_shared<CircleWrapper>(
    test_node_->weak_from_this(), CIRCLE_NAME,
    transform_manager_, BASE_FRAME_ID, TRANSFORM_TOLERANCE);
  ASSERT_FALSE(circle_->configure());

  // Check that "radius" and "polygon_sub_topic" parameters are not set after configuring
  ASSERT_TRUE(checkUndeclaredParameter(CIRCLE_NAME, "radius"));
  ASSERT_TRUE(checkUndeclaredParameter(CIRCLE_NAME, "polygon_sub_topic"));
}

TEST_F(Tester, testPolygonTopicUpdate)
{
  createPolygon("stop", false);

  std::vector<nav2_collision_monitor::Point> poly;
  polygon_->getPolygon(poly);
  ASSERT_FALSE(polygon_->isShapeSet());
  ASSERT_EQ(poly.size(), 0u);

  // Publish incorrect shape and check that polygon was not updated
  test_node_->publishPolygon(BASE_FRAME_ID, false);
  ASSERT_FALSE(waitPolygon(100ms, poly));
  ASSERT_FALSE(polygon_->isShapeSet());

  // Publish correct polygon and make sure that it was set correctly
  test_node_->publishPolygon(BASE_FRAME_ID, true);
  ASSERT_TRUE(waitPolygon(500ms, poly));
  ASSERT_TRUE(polygon_->isShapeSet());
  ASSERT_EQ(poly.size(), 4u);
  EXPECT_NEAR(poly[0].x, SQUARE_POLYGON[0], EPSILON);
  EXPECT_NEAR(poly[0].y, SQUARE_POLYGON[1], EPSILON);
  EXPECT_NEAR(poly[1].x, SQUARE_POLYGON[2], EPSILON);
  EXPECT_NEAR(poly[1].y, SQUARE_POLYGON[3], EPSILON);
  EXPECT_NEAR(poly[2].x, SQUARE_POLYGON[4], EPSILON);
  EXPECT_NEAR(poly[2].y, SQUARE_POLYGON[5], EPSILON);
  EXPECT_NEAR(poly[3].x, SQUARE_POLYGON[6], EPSILON);
  EXPECT_NEAR(poly[3].y, SQUARE_POLYGON[7], EPSILON);
}

TEST_F(Tester, testCircleTopicUpdate)
{
  createCircle("stop", false);
  ASSERT_FALSE(circle_->isShapeSet());

  // Publish radius and make sure that it was set correctly
  test_node_->publishRadius();
  ASSERT_TRUE(waitRadius(500ms));
  EXPECT_NEAR(circle_->getRadius(), CIRCLE_RADIUS, EPSILON);
  EXPECT_NEAR(circle_->getRadiusSquared(), CIRCLE_RADIUS * CIRCLE_RADIUS, EPSILON);
}

TEST_F(Tester, testPolygonTopicUpdateDifferentFrame)
{
  createPolygon("stop", false);
  sendTransforms(0.1);

  std::vector<nav2_collision_monitor::Point> poly;
  polygon_->getPolygon(poly);
  ASSERT_EQ(poly.size(), 0u);

  // Publish polygon in different frame and make sure that it was set correctly
  test_node_->publishPolygon(BASE2_FRAME_ID, true);
  ASSERT_TRUE(waitPolygon(500ms, poly));
  ASSERT_EQ(poly.size(), 4u);
  EXPECT_NEAR(poly[0].x, SQUARE_POLYGON[0] + 0.1, EPSILON);
  EXPECT_NEAR(poly[0].y, SQUARE_POLYGON[1] + 0.1, EPSILON);
  EXPECT_NEAR(poly[1].x, SQUARE_POLYGON[2] + 0.1, EPSILON);
  EXPECT_NEAR(poly[1].y, SQUARE_POLYGON[3] + 0.1, EPSILON);
  EXPECT_NEAR(poly[2].x, SQUARE_POLYGON[4] + 0.1, EPSILON);
  EXPECT_NEAR(poly[2].y, SQUARE_POLYGON[5] + 0.1, EPSILON);
  EXPECT_NEAR(poly[3].x, SQUARE_POLYGON[6] + 0.1, EPSILON);
  EXPECT_NEAR(poly[3].y, SQUARE_POLYGON[7] + 0.1, EPSILON);

  // Move BASE2_FRAME_ID to 0.2 m away from BASE_FRAME_ID
  sendTransforms(0.2);
  // sleep for a short time to make sure that the transform is published
  std::this_thread::sleep_for(50ms);
  // updatePolygon(vel) should update poly coordinates to correct ones in BASE_FRAME_ID
  nav2_collision_monitor::Velocity vel{0.0, 0.0, 0.0};
  polygon_->updatePolygon(vel);
  // Check that polygon coordinates were updated correctly
  ASSERT_TRUE(waitPolygon(500ms, poly));
  ASSERT_EQ(poly.size(), 4u);
  EXPECT_NEAR(poly[0].x, SQUARE_POLYGON[0] + 0.2, EPSILON);
  EXPECT_NEAR(poly[0].y, SQUARE_POLYGON[1] + 0.2, EPSILON);
  EXPECT_NEAR(poly[1].x, SQUARE_POLYGON[2] + 0.2, EPSILON);
  EXPECT_NEAR(poly[1].y, SQUARE_POLYGON[3] + 0.2, EPSILON);
  EXPECT_NEAR(poly[2].x, SQUARE_POLYGON[4] + 0.2, EPSILON);
  EXPECT_NEAR(poly[2].y, SQUARE_POLYGON[5] + 0.2, EPSILON);
  EXPECT_NEAR(poly[3].x, SQUARE_POLYGON[6] + 0.2, EPSILON);
  EXPECT_NEAR(poly[3].y, SQUARE_POLYGON[7] + 0.2, EPSILON);
}

TEST_F(Tester, testPolygonTopicUpdateIncorrectFrame)
{
  createPolygon("stop", false);
  sendTransforms(0.1);

  std::vector<nav2_collision_monitor::Point> poly;
  polygon_->getPolygon(poly);
  ASSERT_EQ(poly.size(), 0u);

  // Publish polygon in incorrect frame and check that polygon was not updated
  test_node_->publishPolygon("incorrect_frame", true);
  ASSERT_FALSE(waitPolygon(100ms, poly));
}

TEST_F(Tester, testPolygonFootprintUpdate)
{
  createPolygon("approach", false);

  std::vector<nav2_collision_monitor::Point> poly;
  polygon_->getPolygon(poly);
  ASSERT_FALSE(polygon_->isShapeSet());
  ASSERT_EQ(poly.size(), 0u);

  test_node_->publishFootprint();

  std::vector<nav2_collision_monitor::Point> footprint;
  ASSERT_TRUE(waitFootprint(500ms, footprint));

  ASSERT_TRUE(polygon_->isShapeSet());
  ASSERT_EQ(footprint.size(), 4u);
  EXPECT_NEAR(footprint[0].x, SQUARE_POLYGON[0], EPSILON);
  EXPECT_NEAR(footprint[0].y, SQUARE_POLYGON[1], EPSILON);
  EXPECT_NEAR(footprint[1].x, SQUARE_POLYGON[2], EPSILON);
  EXPECT_NEAR(footprint[1].y, SQUARE_POLYGON[3], EPSILON);
  EXPECT_NEAR(footprint[2].x, SQUARE_POLYGON[4], EPSILON);
  EXPECT_NEAR(footprint[2].y, SQUARE_POLYGON[5], EPSILON);
  EXPECT_NEAR(footprint[3].x, SQUARE_POLYGON[6], EPSILON);
  EXPECT_NEAR(footprint[3].y, SQUARE_POLYGON[7], EPSILON);
}

TEST_F(Tester, testPolygonFootprintUpdateIncorrectFrame)
{
  createPolygon("approach", false);

  // Footprint in a frame with no transform to base: shape must stay unset,
  // not fall back to the untransformed points
  test_node_->publishFootprint("incorrect_frame");

  std::vector<nav2_collision_monitor::Point> footprint;
  ASSERT_FALSE(waitFootprint(500ms, footprint));
  ASSERT_FALSE(polygon_->isShapeSet());
  ASSERT_EQ(footprint.size(), 0u);
}

TEST_F(Tester, testPolygonGetPointsInside)
{
  createPolygon("stop", true);

  std::vector<nav2_collision_monitor::Point> points;
  std::vector<nav2_collision_monitor::Point> triggering_points;

  // Out of boundaries points
  points.push_back({1.0, 0.0});
  points.push_back({0.0, 1.0});
  points.push_back({-1.0, 0.0});
  points.push_back({0.0, -1.0});
  ASSERT_EQ(polygon_->getPointsInside(points, {0.0, 0.0, 0.0}, triggering_points), 0);
  ASSERT_EQ(triggering_points.size(), 0u);

  // Add one point inside
  points.push_back({-0.1, 0.3});
  ASSERT_EQ(polygon_->getPointsInside(points, {0.0, 0.0, 0.0}, triggering_points), 1);
  ASSERT_EQ(triggering_points.size(), 1u);
  EXPECT_NEAR(triggering_points[0].x, -0.1, EPSILON);
  EXPECT_NEAR(triggering_points[0].y, 0.3, EPSILON);
}

TEST_F(Tester, testPolygonGetPointsInsideEdge)
{
  // Test for checking edge cases in raytracing algorithm.
  // All points are lie on the edge lines parallel to OX, where the raytracing takes place.
  setCommonParameters(POLYGON_NAME, "stop");
  setPolygonParameters(ARBITRARY_POLYGON_STR, true);

  polygon_ = std::make_shared<PolygonWrapper>(
    test_node_->weak_from_this(), POLYGON_NAME,
    transform_manager_, BASE_FRAME_ID, TRANSFORM_TOLERANCE);
  ASSERT_TRUE(polygon_->configure());

  std::vector<nav2_collision_monitor::Point> points;
  std::vector<nav2_collision_monitor::Point> triggering_points;

  // Out of boundaries points
  points.push_back({-2.0, -1.0});
  points.push_back({-2.0, 0.0});
  points.push_back({-2.0, 1.0});
  points.push_back({3.0, -1.0});
  points.push_back({3.0, 0.0});
  points.push_back({3.0, 1.0});
  ASSERT_EQ(polygon_->getPointsInside(points, {0.0, 0.0, 0.0}, triggering_points), 0);

  // Add one point inside
  points.push_back({0.0, 0.0});
  ASSERT_EQ(polygon_->getPointsInside(points, {0.0, 0.0, 0.0}, triggering_points), 1);
}

TEST_F(Tester, testCircleGetPointsInside)
{
  createCircle("stop", true);

  std::vector<nav2_collision_monitor::Point> points;
  std::vector<nav2_collision_monitor::Point> triggering_points;
  // Point out of radius
  points.push_back({1.0, 0.0});
  ASSERT_EQ(circle_->getPointsInside(points, {0.0, 0.0, 0.0}, triggering_points), 0);
  ASSERT_EQ(triggering_points.size(), 0u);

  // Add one point inside
  points.push_back({-0.1, 0.3});
  ASSERT_EQ(circle_->getPointsInside(points, {0.0, 0.0, 0.0}, triggering_points), 1);
  ASSERT_EQ(triggering_points.size(), 1u);
  EXPECT_NEAR(triggering_points[0].x, -0.1, EPSILON);
  EXPECT_NEAR(triggering_points[0].y, 0.3, EPSILON);
}

TEST_F(Tester, testPolygonGetPointsInsideAtPose)
{
  createPolygon("stop", true);

  // Square polygon moved 2 m forward, 1 m left and rotated by 45 degrees:
  // its corners are now on the axes of the moved frame, at SQUARE_POLYGON[0] * sqrt(2)
  const nav2_collision_monitor::Pose pose{2.0, 1.0, M_PI / 4.0};
  const double corner = SQUARE_POLYGON[0] * std::sqrt(2.0);

  std::vector<nav2_collision_monitor::Point> points;
  std::vector<nav2_collision_monitor::Point> triggering_points;

  // Inside the polygon at its initial pose, outside at the new one
  points.push_back({-0.1, 0.3});
  // Outside of the rotated polygon, but inside of the same polygon if it was not rotated
  points.push_back({2.0 + 0.9 * SQUARE_POLYGON[0], 1.0 + 0.9 * SQUARE_POLYGON[0]});
  ASSERT_EQ(polygon_->getPointsInside(points, pose, triggering_points), 0);
  ASSERT_EQ(triggering_points.size(), 0u);

  // Just inside the rotated corner: out of the polygon if it was not rotated
  points.push_back({2.0 + 0.9 * corner, 1.0, 7.5});
  ASSERT_EQ(polygon_->getPointsInside(points, pose, triggering_points), 1);
  ASSERT_EQ(triggering_points.size(), 1u);
  // Triggering point is reported untouched, in the initial frame
  EXPECT_NEAR(triggering_points[0].x, 2.0 + 0.9 * corner, EPSILON);
  EXPECT_NEAR(triggering_points[0].y, 1.0, EPSILON);
  EXPECT_NEAR(triggering_points[0].z, 7.5, EPSILON);
}

TEST_F(Tester, testCircleGetPointsInsideAtPose)
{
  createCircle("stop", true);

  const nav2_collision_monitor::Pose pose{2.0, 1.0, M_PI / 4.0};

  std::vector<nav2_collision_monitor::Point> points;
  std::vector<nav2_collision_monitor::Point> triggering_points;
  // Inside the circle at its initial pose, outside at the new one
  points.push_back({-0.1, 0.3});
  ASSERT_EQ(circle_->getPointsInside(points, pose, triggering_points), 0);
  ASSERT_EQ(triggering_points.size(), 0u);

  // Add one point inside the moved circle
  points.push_back({2.0 - 0.1, 1.0 + 0.3});
  ASSERT_EQ(circle_->getPointsInside(points, pose, triggering_points), 1);
  ASSERT_EQ(triggering_points.size(), 1u);
  EXPECT_NEAR(triggering_points[0].x, 2.0 - 0.1, EPSILON);
  EXPECT_NEAR(triggering_points[0].y, 1.0 + 0.3, EPSILON);
}

TEST_F(Tester, testPolygonGetCollisionTime)
{
  createPolygon("approach", false);

  // Set footprint for Polygon
  test_node_->publishFootprint();
  std::vector<nav2_collision_monitor::Point> footprint;
  ASSERT_TRUE(waitFootprint(500ms, footprint));
  ASSERT_EQ(footprint.size(), 4u);

  // Forward movement check
  nav2_collision_monitor::Velocity vel{0.5, 0.0, 0.0};  // 0.5 m/s forward movement
  // Two points 0.2 m ahead the footprint (0.5 m)
  std::unordered_map<std::string, std::vector<nav2_collision_monitor::Point>> points_map;
  std::vector<nav2_collision_monitor::Point> triggering_points;
  points_map.insert({OBSERVATION_SOURCE_NAME, {{0.7, -0.01}, {0.7, 0.01}}});
  // Collision is expected to be ~= 0.2 m / 0.5 m/s seconds
  EXPECT_NEAR(
    polygon_->getCollisionTime(points_map, vel, triggering_points), 0.4, SIMULATION_TIME_STEP);

  // Backward movement check
  vel = {-0.5, 0.0, 0.0};  // 0.5 m/s backward movement
  // Two points 0.2 m behind the footprint (0.5 m)
  points_map.clear();
  points_map.insert({OBSERVATION_SOURCE_NAME, {{-0.7, -0.01}, {-0.7, 0.01}}});
  // Collision is expected to be in ~= 0.2 m / 0.5 m/s seconds
  EXPECT_NEAR(
    polygon_->getCollisionTime(points_map, vel, triggering_points), 0.4, SIMULATION_TIME_STEP);

  // Sideway movement check
  vel = {0.0, 0.5, 0.0};  // 0.5 m/s sideway movement
  // Two points 0.1 m ahead the footprint (0.5 m)
  points_map.clear();
  points_map.insert({OBSERVATION_SOURCE_NAME, {{-0.01, 0.6}, {0.01, 0.6}}});
  // Collision is expected to be in ~= 0.1 m / 0.5 m/s seconds
  EXPECT_NEAR(
    polygon_->getCollisionTime(points_map, vel, triggering_points), 0.2, SIMULATION_TIME_STEP);

  // Rotation check
  vel = {0.0, 0.0, 1.0};  // 1.0 rad/s rotation
  //          ^ OX
  //          '
  //         x'x <- 2 collision points
  //          '
  //     ----------- <- robot footprint
  // OY  |    '    |
  // <...|....o....|...
  //     |    '    |
  //     -----------
  //          '
  points_map.clear();
  triggering_points.clear();
  points_map.insert({OBSERVATION_SOURCE_NAME, {{0.49, -0.01}, {0.49, 0.01}}});
  // Collision is expected to be in ~= 45 degrees * M_PI / (180 degrees * 1.0 rad/s) seconds
  double exp_res = 45 / 180 * M_PI;
  EXPECT_NEAR(polygon_->getCollisionTime(points_map, vel, triggering_points), exp_res, EPSILON);
  ASSERT_EQ(triggering_points.size(), 2u);
  EXPECT_NEAR(triggering_points[0].x, 0.49, EPSILON);
  EXPECT_NEAR(triggering_points[0].y, -0.01, EPSILON);
  EXPECT_NEAR(triggering_points[1].x, 0.49, EPSILON);
  EXPECT_NEAR(triggering_points[1].y, 0.01, EPSILON);

  // Two points are already inside footprint
  vel = {0.5, 0.0, 0.0};  // 0.5 m/s forward movement
  // Two points inside
  points_map.clear();
  triggering_points.clear();
  points_map.insert({OBSERVATION_SOURCE_NAME, {{0.1, -0.01}, {0.1, 0.01}}});
  // Collision already appeared: collision time should be 0
  EXPECT_NEAR(polygon_->getCollisionTime(points_map, vel, triggering_points), 0.0, EPSILON);
  ASSERT_EQ(triggering_points.size(), 2u);
  EXPECT_NEAR(triggering_points[0].x, 0.1, EPSILON);
  EXPECT_NEAR(triggering_points[0].y, -0.01, EPSILON);
  EXPECT_NEAR(triggering_points[1].x, 0.1, EPSILON);
  EXPECT_NEAR(triggering_points[1].y, 0.01, EPSILON);

  // All points are out of simulation prediction
  vel = {0.5, 0.0, 0.0};  // 0.5 m/s forward movement
  // Two points 0.6 m ahead the footprint (0.5 m)
  points_map.clear();
  triggering_points.clear();
  points_map.insert({OBSERVATION_SOURCE_NAME, {{1.1, -0.01}, {1.1, 0.01}}});
  // There is no collision: return value should be negative
  EXPECT_LT(polygon_->getCollisionTime(points_map, vel, triggering_points), 0.0);
  EXPECT_TRUE(triggering_points.empty());
}

TEST_F(Tester, testPolygonGetCollisionTimeFarPoints)
{
  createPolygon("approach", true);

  // Points far from the path of the robot do not hide the ones on it, whatever their order
  const nav2_collision_monitor::Velocity vel{0.5, 0.0, 0.0};  // 0.5 m/s forward movement
  std::unordered_map<std::string, std::vector<nav2_collision_monitor::Point>> points_map;
  std::vector<nav2_collision_monitor::Point> triggering_points;
  points_map.insert(
    {OBSERVATION_SOURCE_NAME, {{5.0, 0.0}, {0.7, -0.01}, {0.0, 5.0}, {0.7, 0.01}, {-5.0, -5.0}}});
  EXPECT_NEAR(
    polygon_->getCollisionTime(points_map, vel, triggering_points), 0.4, SIMULATION_TIME_STEP);
  ASSERT_EQ(triggering_points.size(), 2u);
  EXPECT_NEAR(triggering_points[0].x, 0.7, EPSILON);
  EXPECT_NEAR(triggering_points[0].y, -0.01, EPSILON);
  EXPECT_NEAR(triggering_points[1].x, 0.7, EPSILON);
  EXPECT_NEAR(triggering_points[1].y, 0.01, EPSILON);

  // Points next to the path of the polygon, but never inside of it
  points_map.clear();
  triggering_points.clear();
  points_map.insert({OBSERVATION_SOURCE_NAME, {{0.7, 0.51}, {0.9, -0.51}}});
  EXPECT_LT(polygon_->getCollisionTime(points_map, vel, triggering_points), 0.0);
  EXPECT_TRUE(triggering_points.empty());
}

TEST_F(Tester, testPolygonGetCollisionTimeOnlyCollisionStepPoints)
{
  createPolygon("approach", true);

  // One point inside the static polygon (fewer than MIN_POINTS), left behind as the robot moves,
  // and two points ahead of the robot that it reaches later
  const nav2_collision_monitor::Velocity vel{0.5, 0.0, 0.0};  // 0.5 m/s forward movement
  std::unordered_map<std::string, std::vector<nav2_collision_monitor::Point>> points_map;
  std::vector<nav2_collision_monitor::Point> triggering_points;
  points_map.insert({OBSERVATION_SOURCE_NAME, {{-0.45, 0.0}, {0.7, -0.01}, {0.7, 0.01}}});
  EXPECT_NEAR(
    polygon_->getCollisionTime(points_map, vel, triggering_points), 0.4, SIMULATION_TIME_STEP);
  // Only the points inside the polygon on the collision step are reported
  ASSERT_EQ(triggering_points.size(), 2u);
  EXPECT_NEAR(triggering_points[0].x, 0.7, EPSILON);
  EXPECT_NEAR(triggering_points[0].y, -0.01, EPSILON);
  EXPECT_NEAR(triggering_points[1].x, 0.7, EPSILON);
  EXPECT_NEAR(triggering_points[1].y, 0.01, EPSILON);
}

TEST_F(Tester, testCircleGetCollisionTime)
{
  createCircle("approach", true);

  // Two points 0.2 m ahead the circle (0.5 m), with points out of its path around
  const nav2_collision_monitor::Velocity vel{0.5, 0.0, 0.0};  // 0.5 m/s forward movement
  std::unordered_map<std::string, std::vector<nav2_collision_monitor::Point>> points_map;
  std::vector<nav2_collision_monitor::Point> triggering_points;
  points_map.insert(
    {OBSERVATION_SOURCE_NAME, {{5.0, 0.0}, {0.7, -0.01}, {0.0, 5.0}, {0.7, 0.01}}});
  // Collision is expected to be ~= 0.2 m / 0.5 m/s seconds
  EXPECT_NEAR(
    circle_->getCollisionTime(points_map, vel, triggering_points), 0.4, SIMULATION_TIME_STEP);
  ASSERT_EQ(triggering_points.size(), 2u);
  EXPECT_NEAR(triggering_points[0].x, 0.7, EPSILON);
  EXPECT_NEAR(triggering_points[1].x, 0.7, EPSILON);

  // Next to the path of the circle, but never inside of it
  points_map.clear();
  triggering_points.clear();
  points_map.insert({OBSERVATION_SOURCE_NAME, {{0.95, 0.45}, {0.95, -0.45}}});
  EXPECT_LT(circle_->getCollisionTime(points_map, vel, triggering_points), 0.0);
  EXPECT_TRUE(triggering_points.empty());
}

TEST_F(Tester, testPolygonPublish)
{
  createPolygon("stop", true);
  polygon_->publish();
  geometry_msgs::msg::PolygonStamped::ConstSharedPtr polygon_received = waitPolygonReceived(500ms);

  ASSERT_NE(polygon_received, nullptr);
  ASSERT_EQ(polygon_received->polygon.points.size(), 4u);
  EXPECT_NEAR(polygon_received->polygon.points[0].x, SQUARE_POLYGON[0], EPSILON);
  EXPECT_NEAR(polygon_received->polygon.points[0].y, SQUARE_POLYGON[1], EPSILON);
  EXPECT_NEAR(polygon_received->polygon.points[1].x, SQUARE_POLYGON[2], EPSILON);
  EXPECT_NEAR(polygon_received->polygon.points[1].y, SQUARE_POLYGON[3], EPSILON);
  EXPECT_NEAR(polygon_received->polygon.points[2].x, SQUARE_POLYGON[4], EPSILON);
  EXPECT_NEAR(polygon_received->polygon.points[2].y, SQUARE_POLYGON[5], EPSILON);
  EXPECT_NEAR(polygon_received->polygon.points[3].x, SQUARE_POLYGON[6], EPSILON);
  EXPECT_NEAR(polygon_received->polygon.points[3].y, SQUARE_POLYGON[7], EPSILON);

  polygon_->deactivate();
}

TEST_F(Tester, testPolygonDefaultVisualize)
{
  // Use default parameters, visualize should be false by-default
  test_node_->declare_parameter(
    std::string(POLYGON_NAME) + ".action_type", rclcpp::ParameterValue("stop"));
  std::vector<std::string> observation_sources = {OBSERVATION_SOURCE_NAME};
  test_node_->declare_parameter("observation_sources", rclcpp::ParameterValue(observation_sources));
  setPolygonParameters(SQUARE_POLYGON_STR, true);

  // Create new polygon
  polygon_ = std::make_shared<PolygonWrapper>(
    test_node_->weak_from_this(), POLYGON_NAME,
    transform_manager_, BASE_FRAME_ID, TRANSFORM_TOLERANCE);
  ASSERT_TRUE(polygon_->configure());
  polygon_->activate();

  // Try to publish polygon
  polygon_->publish();

  // Wait for polygon: it should not be published
  ASSERT_EQ(waitPolygonReceived(100ms), nullptr);
}

TEST_F(Tester, testPolygonInvalidPointsString)
{
  setCommonParameters(POLYGON_NAME, "stop");

  // Invalid points
  test_node_->declare_parameter(
    std::string(POLYGON_NAME) + ".points", rclcpp::ParameterValue(INVALID_POINTS_STR));

  polygon_ = std::make_shared<PolygonWrapper>(
    test_node_->weak_from_this(), POLYGON_NAME,
    transform_manager_, BASE_FRAME_ID, TRANSFORM_TOLERANCE);
  ASSERT_FALSE(polygon_->configure());
}

TEST_F(Tester, testPolygonSourceDefaultAssociation)
{
  // By default, a polygon uses all observation sources
  std::vector<std::string> all_sources = {"source_1", "source_2", "source_3"};
  setCommonParameters(POLYGON_NAME, "stop", all_sources);  // no polygon sources names specified
  setPolygonParameters(SQUARE_POLYGON_STR, true);
  polygon_ = std::make_shared<PolygonWrapper>(
    test_node_->weak_from_this(), POLYGON_NAME,
    transform_manager_, BASE_FRAME_ID, TRANSFORM_TOLERANCE);
  ASSERT_TRUE(polygon_->configure());
  ASSERT_EQ(polygon_->getSourcesNames(), all_sources);
}

TEST_F(Tester, testPolygonSourceInvalidAssociation)
{
  // If a source is not defined as observation source, polygon cannot use it: config should fail
  setCommonParameters(
    POLYGON_NAME, "stop", {"source_1", "source_2", "source_3"}, {"source_1", "source_4"});
  setPolygonParameters(SQUARE_POLYGON_STR, true);
  polygon_ = std::make_shared<PolygonWrapper>(
    test_node_->weak_from_this(), POLYGON_NAME,
    transform_manager_, BASE_FRAME_ID, TRANSFORM_TOLERANCE);
  ASSERT_FALSE(polygon_->configure());
}

TEST_F(Tester, testPolygonSourceAssociation)
{
  // Checks that, if declared, only the specific sources associated to polygon are saved
  std::vector<std::string> poly_sources = {"source_1", "source_3"};
  setCommonParameters(POLYGON_NAME, "stop", {"source_1", "source_2", "source_3"}, poly_sources);
  setPolygonParameters(SQUARE_POLYGON_STR, true);
  polygon_ = std::make_shared<PolygonWrapper>(
    test_node_->weak_from_this(), POLYGON_NAME,
    transform_manager_, BASE_FRAME_ID, TRANSFORM_TOLERANCE);
  ASSERT_TRUE(polygon_->configure());
  ASSERT_EQ(polygon_->getSourcesNames(), poly_sources);
}

TEST_F(Tester, testPolygonDebounceDefaultBehavior)
{
  createPolygon("stop", true);

  auto makePoints = [](int count) {
      std::vector<nav2_collision_monitor::Point> points;
      points.reserve(count);
      for (int i = 0; i < count; ++i) {
        points.push_back(nav2_collision_monitor::Point{0.0, 0.0});
      }
      std::unordered_map<std::string, std::vector<nav2_collision_monitor::Point>> points_map;
      points_map.insert({OBSERVATION_SOURCE_NAME, std::move(points)});
      return points_map;
    };

  std::vector<nav2_collision_monitor::Point> triggering_points;
  EXPECT_FALSE(polygon_->isTriggered(makePoints(MIN_POINTS - 1), triggering_points));
  EXPECT_TRUE(polygon_->isTriggered(makePoints(MIN_POINTS), triggering_points));
  EXPECT_FALSE(polygon_->isTriggered(makePoints(MIN_POINTS - 1), triggering_points));
}

TEST_F(Tester, testPolygonDebounceConsecutiveTriggerRelease)
{
  createPolygon("stop", true);

  auto results = test_node_->set_parameters({
    rclcpp::Parameter(std::string(POLYGON_NAME) + ".trigger_consecutive_points", 3),
    rclcpp::Parameter(std::string(POLYGON_NAME) + ".release_consecutive_points", 3)});
  ASSERT_EQ(results.size(), 2u);
  EXPECT_TRUE(results[0].successful);
  EXPECT_TRUE(results[1].successful);

  auto makePoints = [](int count) {
      std::vector<nav2_collision_monitor::Point> points;
      points.reserve(count);
      for (int i = 0; i < count; ++i) {
        points.push_back(nav2_collision_monitor::Point{0.0, 0.0});
      }
      std::unordered_map<std::string, std::vector<nav2_collision_monitor::Point>> points_map;
      points_map.insert({OBSERVATION_SOURCE_NAME, std::move(points)});
      return points_map;
    };

  std::vector<nav2_collision_monitor::Point> triggering_points;
  EXPECT_FALSE(polygon_->isTriggered(makePoints(MIN_POINTS), triggering_points));
  EXPECT_FALSE(polygon_->isTriggered(makePoints(MIN_POINTS), triggering_points));
  EXPECT_TRUE(polygon_->isTriggered(makePoints(MIN_POINTS), triggering_points));

  EXPECT_TRUE(polygon_->isTriggered(makePoints(MIN_POINTS - 1), triggering_points));
  EXPECT_TRUE(polygon_->isTriggered(makePoints(MIN_POINTS - 1), triggering_points));
  EXPECT_FALSE(polygon_->isTriggered(makePoints(MIN_POINTS - 1), triggering_points));
}

TEST_F(Tester, testPolygonDebounceRejectsInvalidConfiguredTriggerParameter)
{
  setCommonParameters(POLYGON_NAME, "stop");
  setPolygonParameters(SQUARE_POLYGON_STR, true);
  test_node_->declare_parameter(std::string(POLYGON_NAME) + ".trigger_consecutive_points", 0);

  polygon_ = std::make_shared<PolygonWrapper>(
    test_node_->weak_from_this(), POLYGON_NAME,
    transform_manager_, BASE_FRAME_ID, TRANSFORM_TOLERANCE);
  EXPECT_FALSE(polygon_->configure());
}

TEST_F(Tester, testPolygonDebounceRejectsInvalidConfiguredReleaseParameter)
{
  const std::string polygon_name = "TestPolygonInvalidRelease";
  setCommonParameters(polygon_name, "stop");
  test_node_->declare_parameter(
    polygon_name + ".points", rclcpp::ParameterValue(SQUARE_POLYGON_STR));
  test_node_->declare_parameter(polygon_name + ".release_consecutive_points", 0);

  polygon_ = std::make_shared<PolygonWrapper>(
    test_node_->weak_from_this(), polygon_name,
    transform_manager_, BASE_FRAME_ID, TRANSFORM_TOLERANCE);
  EXPECT_FALSE(polygon_->configure());
}

TEST_F(Tester, testPolygonDebounceRejectsInvalidDynamicParameters)
{
  createPolygon("stop", true);

  EXPECT_THROW(
    test_node_->set_parameters({
    rclcpp::Parameter(std::string(POLYGON_NAME) + ".trigger_consecutive_points", 0)}),
    rclcpp::exceptions::InvalidParameterValueException);

  EXPECT_THROW(
    test_node_->set_parameters({
    rclcpp::Parameter(std::string(POLYGON_NAME) + ".release_consecutive_points", 0)}),
    rclcpp::exceptions::InvalidParameterValueException);
}

TEST_F(Tester, testPolygonApproachDynamicParameters)
{
  createPolygon("approach", true);

  // Two points 0.2 m ahead of the polygon (0.5 m): collision expected in ~0.4 s at 0.5 m/s
  nav2_collision_monitor::Velocity vel{0.5, 0.0, 0.0};
  std::unordered_map<std::string, std::vector<nav2_collision_monitor::Point>> points_map;
  points_map.insert({OBSERVATION_SOURCE_NAME, {{0.7, -0.01}, {0.7, 0.01}}});
  std::vector<nav2_collision_monitor::Point> triggering_points;
  EXPECT_NEAR(
    polygon_->getCollisionTime(points_map, vel, triggering_points), 0.4, SIMULATION_TIME_STEP);

  // Shrink the approach horizon below the collision time: no collision is expected anymore
  auto results = test_node_->set_parameters({
    rclcpp::Parameter(std::string(POLYGON_NAME) + ".time_before_collision", 0.2),
    rclcpp::Parameter(std::string(POLYGON_NAME) + ".simulation_time_step", 0.02)});
  ASSERT_EQ(results.size(), 2u);
  EXPECT_TRUE(results[0].successful);
  EXPECT_TRUE(results[1].successful);
  EXPECT_NEAR(polygon_->getTimeBeforeCollision(), 0.2, EPSILON);
  EXPECT_NEAR(polygon_->getSimulationTimeStep(), 0.02, EPSILON);

  triggering_points.clear();
  EXPECT_LT(polygon_->getCollisionTime(points_map, vel, triggering_points), 0.0);
  EXPECT_TRUE(triggering_points.empty());
}

TEST_F(Tester, testPolygonApproachRejectsInvalidDynamicParameters)
{
  createPolygon("approach", true);

  for (const double value : {0.0, -1.0}) {
    auto results = test_node_->set_parameters({
      rclcpp::Parameter(std::string(POLYGON_NAME) + ".time_before_collision", value)});
    ASSERT_EQ(results.size(), 1u);
    EXPECT_FALSE(results[0].successful);

    results = test_node_->set_parameters({
      rclcpp::Parameter(std::string(POLYGON_NAME) + ".simulation_time_step", value)});
    ASSERT_EQ(results.size(), 1u);
    EXPECT_FALSE(results[0].successful);
  }

  // Rejected values must leave both the polygon and the node parameter untouched
  EXPECT_NEAR(polygon_->getTimeBeforeCollision(), TIME_BEFORE_COLLISION, EPSILON);
  EXPECT_NEAR(polygon_->getSimulationTimeStep(), SIMULATION_TIME_STEP, EPSILON);
  EXPECT_NEAR(
    test_node_->get_parameter(std::string(POLYGON_NAME) + ".time_before_collision").as_double(),
    TIME_BEFORE_COLLISION, EPSILON);
  EXPECT_NEAR(
    test_node_->get_parameter(std::string(POLYGON_NAME) + ".simulation_time_step").as_double(),
    SIMULATION_TIME_STEP, EPSILON);
}

TEST_F(Tester, testPolygonNonApproachRejectsApproachDynamicParameters)
{
  createPolygon("stop", true);

  auto results = test_node_->set_parameters({
    rclcpp::Parameter(std::string(POLYGON_NAME) + ".time_before_collision", 0.5),
    rclcpp::Parameter(std::string(POLYGON_NAME) + ".simulation_time_step", 0.05)});
  ASSERT_EQ(results.size(), 2u);
  EXPECT_FALSE(results[0].successful);
  EXPECT_FALSE(results[1].successful);
}

TEST_F(Tester, testPolygonGetCollisionTimeSimulation)
{
  using nav2_collision_monitor::Point;
  createPolygon("approach", true);

  const double dt = SIMULATION_TIME_STEP;
  auto collisionTime = [this](
    const nav2_collision_monitor::Velocity & vel, const std::vector<Point> & points,
    nav2_collision_monitor::ApproachSimulation * simulation) {
      std::unordered_map<std::string, std::vector<Point>> points_map;
      points_map.insert({OBSERVATION_SOURCE_NAME, points});
      std::vector<Point> triggering_points;
      return polygon_->getCollisionTime(points_map, vel, triggering_points, simulation);
    };
  const std::vector<Point> ahead{{0.7, -0.01}, {0.7, 0.01}};
  nav2_collision_monitor::ApproachSimulation simulation;

  // 1. Forward movement with collision at ~0.4s: same result with and without the output
  const double collision_time = collisionTime({0.5, 0.0, 0.0}, ahead, &simulation);
  EXPECT_NEAR(collision_time, 0.4, dt);
  EXPECT_NEAR(collisionTime({0.5, 0.0, 0.0}, ahead, nullptr), collision_time, EPSILON);
  EXPECT_NEAR(simulation.time_before_collision, TIME_BEFORE_COLLISION, EPSILON);
  EXPECT_NEAR(simulation.simulation_time_step, dt, EPSILON);
  // Pose on step k is shifted by (k + 1) * dt * v and the simulation stops on the collision step
  ASSERT_EQ(
    simulation.poses.size(), static_cast<size_t>(std::round(collision_time / dt)) + 1);
  EXPECT_NEAR(simulation.poses.front().x, 0.5 * dt, EPSILON);
  EXPECT_NEAR(simulation.poses.back().x, 0.5 * dt * simulation.poses.size(), EPSILON);
  EXPECT_NEAR(simulation.poses.back().y, 0.0, EPSILON);

  // 2. No collision: the whole horizon is simulated, previous content is replaced
  EXPECT_LT(collisionTime({0.5, 0.0, 0.0}, {{5.0, -0.01}, {5.0, 0.01}}, &simulation), 0.0);
  EXPECT_NEAR(
    static_cast<double>(simulation.poses.size()), TIME_BEFORE_COLLISION / dt + 1.0, 1.0);

  // 3. Rotation: the robot pose rotates by tw * dt on each step
  EXPECT_LT(collisionTime({0.0, 0.0, 1.0}, {}, &simulation), 0.0);
  ASSERT_FALSE(simulation.poses.empty());
  EXPECT_NEAR(simulation.poses.back().theta, simulation.poses.size() * dt * 1.0, EPSILON);

  // 4. Points already inside the static polygon: only the current robot pose
  EXPECT_NEAR(collisionTime({0.5, 0.0, 0.0}, {{0.0, -0.01}, {0.0, 0.01}}, &simulation), 0.0,
    EPSILON);
  ASSERT_EQ(simulation.poses.size(), 1u);
  EXPECT_NEAR(simulation.poses[0].x, 0.0, EPSILON);
  EXPECT_NEAR(simulation.poses[0].y, 0.0, EPSILON);
  EXPECT_NEAR(simulation.poses[0].theta, 0.0, EPSILON);

  // 5. Dynamic parameters are reported as used by the simulation
  auto results = test_node_->set_parameters({
    rclcpp::Parameter(std::string(POLYGON_NAME) + ".time_before_collision", 0.2),
    rclcpp::Parameter(std::string(POLYGON_NAME) + ".simulation_time_step", 0.05)});
  ASSERT_TRUE(results[0].successful);
  ASSERT_TRUE(results[1].successful);
  EXPECT_LT(collisionTime({0.5, 0.0, 0.0}, {{5.0, -0.01}, {5.0, 0.01}}, &simulation), 0.0);
  EXPECT_NEAR(simulation.time_before_collision, 0.2, EPSILON);
  EXPECT_NEAR(simulation.simulation_time_step, 0.05, EPSILON);
}

TEST_F(Tester, testPolygonApproachRejectsInvalidConfiguredParameters)
{
  setCommonParameters(POLYGON_NAME, "approach");
  setPolygonParameters(SQUARE_POLYGON_STR, true);
  test_node_->set_parameter(
    rclcpp::Parameter(std::string(POLYGON_NAME) + ".time_before_collision", 0.0));
  polygon_ = std::make_shared<PolygonWrapper>(
    test_node_->weak_from_this(), POLYGON_NAME,
    transform_manager_, BASE_FRAME_ID, TRANSFORM_TOLERANCE);
  EXPECT_FALSE(polygon_->configure());

  test_node_->set_parameter(
    rclcpp::Parameter(std::string(POLYGON_NAME) + ".time_before_collision", 1.0));
  test_node_->set_parameter(
    rclcpp::Parameter(std::string(POLYGON_NAME) + ".simulation_time_step", 0.0));
  polygon_ = std::make_shared<PolygonWrapper>(
    test_node_->weak_from_this(), POLYGON_NAME,
    transform_manager_, BASE_FRAME_ID, TRANSFORM_TOLERANCE);
  EXPECT_FALSE(polygon_->configure());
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
