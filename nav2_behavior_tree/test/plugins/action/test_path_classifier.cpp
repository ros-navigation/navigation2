// Copyright (c) 2026 Origin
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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav_msgs/msg/path.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "../../test_behavior_tree_fixture.hpp"
#include "nav2_behavior_tree/plugins/action/classify_confined_space_action.hpp"
#include "nav2_behavior_tree/plugins/action/classify_last_mile_action.hpp"
#include "nav2_behavior_tree/plugins/action/filter_pose_classes_action.hpp"
#include "nav2_behavior_tree/utils/classified_path_markers.hpp"
#include "nav2_behavior_tree/utils/pose_class_values.hpp"

using nav2_behavior_tree::ClassifyConfinedSpace;
using nav2_behavior_tree::ClassifyLastMile;
using nav2_behavior_tree::FilterPoseClasses;
using visualization_msgs::msg::MarkerArray;
using Classes = std::vector<uint16_t>;
using Footprint = std::vector<geometry_msgs::msg::Point>;
using Points = std::vector<std::pair<double, double>>;

static constexpr uint16_t UNKNOWN = nav2_behavior_tree::pose_class::UNKNOWN;
static constexpr uint16_t FREE = nav2_behavior_tree::pose_class::FREE_SPACE;
static constexpr uint16_t CONFINED = nav2_behavior_tree::pose_class::CONFINED_SPACE;
static constexpr uint16_t LAST_MILE = nav2_behavior_tree::pose_class::LAST_MILE;
static constexpr double kInf = std::numeric_limits<double>::infinity();

// Inflation in 0.1 m steps up to 0.5 m
static const char kInflation[] = R"(inflation_resolution="0.1" max_constraint_clearance="0.5")";

// 10 m x 10 m free costmap centered on the origin at 0.05 m resolution
static nav2_msgs::msg::Costmap makeFreeCostmap()
{
  nav2_msgs::msg::Costmap msg;
  msg.header.frame_id = "map";
  msg.metadata.size_x = 200;
  msg.metadata.size_y = 200;
  msg.metadata.resolution = 0.05;
  msg.metadata.origin.position.x = -5.0;
  msg.metadata.origin.position.y = -5.0;
  msg.data.resize(msg.metadata.size_x * msg.metadata.size_y, nav2_costmap_2d::FREE_SPACE);
  return msg;
}

// Mark cells whose center is in [x_min, x_max) x [y_min, y_max) as lethal
static void addWall(
  nav2_msgs::msg::Costmap & msg, double y_min, double y_max, double x_min, double x_max)
{
  const auto & meta = msg.metadata;
  for (unsigned int row = 0; row < meta.size_y; ++row) {
    const double y = meta.origin.position.y + (row + 0.5) * meta.resolution;
    for (unsigned int col = 0; col < meta.size_x; ++col) {
      const double x = meta.origin.position.x + (col + 0.5) * meta.resolution;
      if (y >= y_min && y < y_max && x >= x_min && x < x_max) {
        msg.data[row * meta.size_x + col] = nav2_costmap_2d::LETHAL_OBSTACLE;
      }
    }
  }
}

// Free costmap with lethal walls on both sides of the x axis
static nav2_msgs::msg::Costmap makeCorridor(
  double inner, double outer, double x_min = -kInf, double x_max = kInf)
{
  auto msg = makeFreeCostmap();
  addWall(msg, inner, outer, x_min, x_max);
  addWall(msg, -outer, -inner, x_min, x_max);
  return msg;
}

// Path through the given points in the map frame, facing +x
static nav_msgs::msg::Path makePath(const Points & points)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (const auto & point : points) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.pose.position.x = point.first;
    pose.pose.position.y = point.second;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }
  return path;
}

// Points along the x axis
static Points alongX(const std::vector<double> & xs)
{
  Points points;
  for (double x : xs) {
    points.emplace_back(x, 0.0);
  }
  return points;
}

static geometry_msgs::msg::Point makePoint(double x, double y)
{
  geometry_msgs::msg::Point p;
  p.x = x;
  p.y = y;
  return p;
}

// Rectangle footprint: front=0.45, rear=-0.65, left=0.375, right=-0.375
static Footprint makeRectangle()
{
  return {
    makePoint(0.45, 0.375), makePoint(-0.65, 0.375),
    makePoint(-0.65, -0.375), makePoint(0.45, -0.375)};
}

// Absolute polygon area
static double area(const Footprint & fp)
{
  double sum = 0.0;
  for (size_t i = 0; i < fp.size(); ++i) {
    const auto & a = fp[i];
    const auto & b = fp[(i + 1) % fp.size()];
    sum += a.x * b.y - b.x * a.y;
  }
  return std::fabs(sum) * 0.5;
}

// Expect edge i of the inflated footprint to be parallel to edge i, delta away from it
static void expectEdgesOffsetBy(const Footprint & fp, const Footprint & inflated, double delta)
{
  ASSERT_EQ(inflated.size(), fp.size());
  for (size_t i = 0; i < fp.size(); ++i) {
    const size_t j = (i + 1) % fp.size();
    const double ex = fp[j].x - fp[i].x;
    const double ey = fp[j].y - fp[i].y;
    const double ix = inflated[j].x - inflated[i].x;
    const double iy = inflated[j].y - inflated[i].y;
    EXPECT_NEAR(ex * iy - ey * ix, 0.0, 1e-9) << "edge " << i;
    const double dist =
      std::fabs((inflated[i].x - fp[i].x) * ey - (inflated[i].y - fp[i].y) * ex) /
      std::hypot(ex, ey);
    EXPECT_NEAR(dist, delta, 1e-9) << "edge " << i;
  }
}

// Exposes the protected footprint helpers of ClassifyConfinedSpace
class ConfinedSpaceGeometry : public ClassifyConfinedSpace
{
public:
  using ClassifyConfinedSpace::buildOppositePairs;
  using ClassifyConfinedSpace::inflateFootprint;
};

class PathClassifierTestFixture : public nav2_behavior_tree::BehaviorTreeTestFixture
{
public:
  static void SetUpTestCase()
  {
    BehaviorTreeTestFixture::SetUpTestCase();
    // The fixture spins its node, so the classifiers get one that only they spin
    bt_node_ = std::make_shared<rclcpp::Node>("path_classifier_test");
    config_->blackboard->set<rclcpp::Node::SharedPtr>("node", bt_node_);
    factory_->registerNodeType<ClassifyConfinedSpace>("ClassifyConfinedSpace");
    factory_->registerNodeType<ClassifyLastMile>("ClassifyLastMile");
    factory_->registerNodeType<FilterPoseClasses>("FilterPoseClasses");
  }

  static void TearDownTestCase()
  {
    bt_node_.reset();
    BehaviorTreeTestFixture::TearDownTestCase();
  }

  void SetUp() override
  {
    // New topics per test, so a latched costmap from an earlier test never arrives
    static int test_count = 0;
    ++test_count;
    costmap_topic_ = "test_costmap_" + std::to_string(test_count);
    footprint_topic_ = "test_footprint_" + std::to_string(test_count);
    costmap_pub_ = node_->create_publisher<nav2_msgs::msg::Costmap>(
      costmap_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
    footprint_pub_ = node_->create_publisher<geometry_msgs::msg::PolygonStamped>(
      footprint_topic_, rclcpp::SystemDefaultsQoS());

    config_->blackboard->set<std::shared_ptr<nav2_costmap_2d::CostmapSubscriber>>(
      "global_costmap_subscriber", nullptr);
    config_->blackboard->set<std::shared_ptr<nav2_costmap_2d::FootprintSubscriber>>(
      "global_footprint_subscriber", nullptr);
    config_->blackboard->set<nav_msgs::msg::Path>("path", nav_msgs::msg::Path());
    config_->blackboard->set<Classes>("pose_classes", {});
  }

  void TearDown() override
  {
    tree_.reset();
    footprint_msg_.reset();
    footprint_pub_.reset();
    costmap_pub_.reset();
  }

protected:
  void createTree(const std::string & body)
  {
    tree_ = std::make_shared<BT::Tree>(
      factory_->createTreeFromText(
        R"(<root main_tree_to_execute="MainTree"><BehaviorTree ID="MainTree">)" + body +
        "</BehaviorTree></root>", config_->blackboard));
  }

  // ClassifyConfinedSpace on this test's topics
  std::string confinedXml(const std::string & attributes = kInflation) const
  {
    return R"(<ClassifyConfinedSpace path="{path}" output_pose_classes="{pose_classes}" )"
           R"(costmap_topic=")" + costmap_topic_ + R"(" footprint_topic=")" + footprint_topic_ +
           R"(" )" + attributes + "/>";
  }

  static std::string lastMileXml(const std::string & attributes)
  {
    return R"(<ClassifyLastMile path="{path}" output_pose_classes="{pose_classes}" )" +
           attributes + "/>";
  }

  BT::NodeStatus tick()
  {
    return tree_->rootNode()->executeTick();
  }

  // Publish a footprint the way a costmap does, around the robot at the map origin
  void publishFootprint(const Points & vertices, const std::string & frame = "map")
  {
    footprint_msg_ = std::make_shared<geometry_msgs::msg::PolygonStamped>();
    footprint_msg_->header.frame_id = frame;
    for (const auto & vertex : vertices) {
      geometry_msgs::msg::Point32 point;
      point.x = static_cast<float>(vertex.first);
      point.y = static_cast<float>(vertex.second);
      footprint_msg_->polygon.points.push_back(point);
    }
    footprint_pub_->publish(*footprint_msg_);
  }

  void publishSquareFootprint(double half_side)
  {
    publishFootprint(
      {{half_side, half_side}, {-half_side, half_side},
        {-half_side, -half_side}, {half_side, -half_side}});
  }

  void setPath(const nav_msgs::msg::Path & path)
  {
    config_->blackboard->set<nav_msgs::msg::Path>("path", path);
  }

  Classes outputClasses()
  {
    return config_->blackboard->get<Classes>("pose_classes");
  }

  // Tick until a success outputs classes accepted by done, republishing the footprint
  Classes classifyUntil(const std::function<bool(const Classes &)> & done)
  {
    Classes classes;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < deadline) {
      if (footprint_msg_) {
        footprint_pub_->publish(*footprint_msg_);
      }
      if (tick() == BT::NodeStatus::SUCCESS) {
        classes = outputClasses();
        if (done(classes)) {
          break;
        }
      }
      std::this_thread::sleep_for(20ms);
    }
    return classes;
  }

  Classes classifyOnceReady()
  {
    return classifyUntil([](const Classes &) {return true;});
  }

  Classes classifyUntilFirstIs(uint16_t class_type)
  {
    return classifyUntil(
      [class_type](const Classes & classes) {
        return !classes.empty() && classes[0] == class_type;
      });
  }

  // Tick for a while, expecting every tick to return status with the given output
  void expectFor(
    std::chrono::milliseconds duration, BT::NodeStatus status, const Classes & classes)
  {
    const auto deadline = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < deadline) {
      if (footprint_msg_) {
        footprint_pub_->publish(*footprint_msg_);
      }
      EXPECT_EQ(tick(), status);
      EXPECT_EQ(outputClasses(), classes);
      std::this_thread::sleep_for(50ms);
    }
  }

  static rclcpp::Node::SharedPtr bt_node_;
  std::string costmap_topic_;
  std::string footprint_topic_;
  rclcpp::Publisher<nav2_msgs::msg::Costmap>::SharedPtr costmap_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr footprint_pub_;
  geometry_msgs::msg::PolygonStamped::SharedPtr footprint_msg_;
  std::shared_ptr<BT::Tree> tree_;
};

rclcpp::Node::SharedPtr PathClassifierTestFixture::bt_node_ = nullptr;

TEST_F(PathClassifierTestFixture, StartsFromInputOrDefaultClass)
{
  setPath(makePath(alongX({0.0, 1.0, 2.0})));

  createTree(lastMileXml(R"(last_mile_distance="0.5")"));
  EXPECT_EQ(tick(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(outputClasses(), (Classes{UNKNOWN, UNKNOWN, LAST_MILE}));

  createTree(lastMileXml(R"(last_mile_distance="0.5" default_class="1")"));
  EXPECT_EQ(tick(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(outputClasses(), (Classes{FREE, FREE, LAST_MILE}));

  // Poses the classifier doesn't match keep their input class
  config_->blackboard->set<Classes>("input", {CONFINED, CONFINED, CONFINED});
  createTree(lastMileXml(R"(last_mile_distance="0.5" input_pose_classes="{input}")"));
  EXPECT_EQ(tick(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(outputClasses(), (Classes{CONFINED, CONFINED, LAST_MILE}));
}

TEST_F(PathClassifierTestFixture, FailsOnBadInput)
{
  // Empty path, clearing the earlier output
  config_->blackboard->set<Classes>("pose_classes", {FREE});
  createTree(lastMileXml(""));
  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(outputClasses().empty());

  // Input of a different size than the path
  setPath(makePath(alongX({0.0, 1.0})));
  config_->blackboard->set<Classes>("pose_classes", {FREE, FREE});
  config_->blackboard->set<Classes>("input", {FREE});
  createTree(lastMileXml(R"(input_pose_classes="{input}")"));
  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(outputClasses().empty());
}

TEST_F(PathClassifierTestFixture, PublishesMarkersWhenSubscribed)
{
  std::mutex mutex;
  std::vector<MarkerArray> received;
  auto sub = node_->create_subscription<MarkerArray>(
    "last_mile_markers", 10,
    [&](MarkerArray::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(mutex);
      received.push_back(*msg);
    });

  setPath(makePath(alongX({0.0, 1.0, 2.0})));
  createTree(lastMileXml(R"(last_mile_distance="0.5")"));

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (std::chrono::steady_clock::now() < deadline) {
    ASSERT_EQ(tick(), BT::NodeStatus::SUCCESS);
    std::this_thread::sleep_for(20ms);
    std::lock_guard<std::mutex> lock(mutex);
    if (!received.empty()) {
      break;
    }
  }

  std::lock_guard<std::mutex> lock(mutex);
  ASSERT_FALSE(received.empty());
  ASSERT_EQ(received.front().markers.size(), 2u);
  const auto & strip = received.front().markers[1];
  EXPECT_EQ(strip.ns, "ClassifyLastMile");
  const Classes expected{UNKNOWN, UNKNOWN, LAST_MILE};
  ASSERT_EQ(strip.colors.size(), expected.size());
  for (size_t i = 0; i < expected.size(); ++i) {
    const auto color = nav2_behavior_tree::utils::colorForClass(expected[i]);
    EXPECT_FLOAT_EQ(strip.colors[i].r, color.r) << "pose " << i;
    EXPECT_FLOAT_EQ(strip.colors[i].g, color.g) << "pose " << i;
    EXPECT_FLOAT_EQ(strip.colors[i].b, color.b) << "pose " << i;
  }
}

TEST_F(PathClassifierTestFixture, RejectsInvalidParams)
{
  EXPECT_THROW(createTree(confinedXml(R"(inflation_resolution="0")")), std::runtime_error);
  EXPECT_THROW(createTree(lastMileXml(R"(last_mile_distance="-1")")), std::runtime_error);
  EXPECT_THROW(createTree(lastMileXml(R"(default_class="-1")")), std::runtime_error);
}

TEST_F(PathClassifierTestFixture, ClassifiesEachPoseOfPath)
{
  createTree(confinedXml());
  costmap_pub_->publish(makeCorridor(0.55, 0.85));
  publishSquareFootprint(0.3);

  // First pose is in the corridor, second is above the top wall in open space
  setPath(makePath({{0.0, 0.0}, {0.0, 3.0}}));
  EXPECT_EQ(classifyUntilFirstIs(CONFINED), (Classes{CONFINED, UNKNOWN}));

  costmap_pub_->publish(makeFreeCostmap());
  EXPECT_EQ(classifyUntilFirstIs(UNKNOWN), (Classes{UNKNOWN, UNKNOWN}));
}

TEST_F(PathClassifierTestFixture, FootprintChangeIsPickedUp)
{
  createTree(confinedXml());
  costmap_pub_->publish(makeCorridor(0.75, 1.0));
  setPath(makePath({{0.0, 0.0}}));

  // Edge reaches 0.3 + 0.5 = 0.8 m, inside walls starting at 0.75 m
  publishSquareFootprint(0.3);
  EXPECT_EQ(classifyUntilFirstIs(CONFINED), Classes{CONFINED});

  // Edge reaches 0.1 + 0.5 = 0.6 m, short of the walls
  publishSquareFootprint(0.1);
  EXPECT_EQ(classifyUntilFirstIs(UNKNOWN), Classes{UNKNOWN});
}

TEST_F(PathClassifierTestFixture, SkipsWithoutCostmapOrUsableFootprint)
{
  createTree(confinedXml());
  setPath(makePath({{0.0, 0.0}}));

  // No footprint and no costmap
  EXPECT_EQ(tick(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(outputClasses(), Classes{UNKNOWN});

  // Footprint but no costmap
  publishSquareFootprint(0.3);
  expectFor(500ms, BT::NodeStatus::SUCCESS, Classes{UNKNOWN});

  costmap_pub_->publish(makeCorridor(0.55, 0.85));
  EXPECT_EQ(classifyUntilFirstIs(CONFINED), Classes{CONFINED});

  publishFootprint({{0.3, 0.3}, {-0.3, -0.3}});
  EXPECT_EQ(classifyUntilFirstIs(UNKNOWN), Classes{UNKNOWN});

  publishSquareFootprint(0.3);
  EXPECT_EQ(classifyUntilFirstIs(CONFINED), Classes{CONFINED});

  // No transform from the footprint frame to the robot
  publishFootprint({{0.3, 0.3}, {-0.3, 0.3}, {-0.3, -0.3}, {0.3, -0.3}}, "unknown_frame");
  EXPECT_EQ(classifyUntilFirstIs(UNKNOWN), Classes{UNKNOWN});
}

TEST_F(PathClassifierTestFixture, FailsOnFrameMismatch)
{
  createTree(confinedXml());
  setPath(makePath({{0.0, 0.0}}));
  costmap_pub_->publish(makeCorridor(0.55, 0.85));
  publishSquareFootprint(0.3);
  EXPECT_EQ(classifyUntilFirstIs(CONFINED), Classes{CONFINED});

  auto path = makePath({{0.0, 0.0}});
  path.header.frame_id = "odom";
  setPath(path);
  expectFor(500ms, BT::NodeStatus::FAILURE, Classes{});
}

TEST_F(PathClassifierTestFixture, SharesSubscribersThroughBlackboard)
{
  using CostmapSub = std::shared_ptr<nav2_costmap_2d::CostmapSubscriber>;
  using FootprintSub = std::shared_ptr<nav2_costmap_2d::FootprintSubscriber>;

  createTree(confinedXml());
  const auto costmap_sub = config_->blackboard->get<CostmapSub>("global_costmap_subscriber");
  const auto footprint_sub = config_->blackboard->get<FootprintSub>("global_footprint_subscriber");
  ASSERT_TRUE(costmap_sub && footprint_sub);

  createTree(confinedXml());
  EXPECT_EQ(config_->blackboard->get<CostmapSub>("global_costmap_subscriber"), costmap_sub);
  EXPECT_EQ(config_->blackboard->get<FootprintSub>("global_footprint_subscriber"), footprint_sub);
}

TEST_F(PathClassifierTestFixture, LastMileMarksTailWithinDistance)
{
  createTree(lastMileXml(R"(last_mile_distance="0.75")"));

  setPath(makePath(alongX({0.0, 0.5, 1.0, 1.5, 2.0})));
  EXPECT_EQ(tick(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(outputClasses(), (Classes{UNKNOWN, UNKNOWN, UNKNOWN, LAST_MILE, LAST_MILE}));

  // Shorter than last_mile_distance, so the full path is last mile
  setPath(makePath(alongX({0.0, 0.25, 0.5})));
  EXPECT_EQ(tick(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(outputClasses(), Classes(3, LAST_MILE));

  // 20 poses over the first 5 m and 6 over the last 5 m, so the last 6 are within 5 m
  createTree(lastMileXml(R"(last_mile_distance="5.0")"));
  std::vector<double> xs;
  for (int i = 0; i < 20; ++i) {
    xs.push_back(0.25 * i);
  }
  for (int i = 5; i <= 10; ++i) {
    xs.push_back(i);
  }
  setPath(makePath(alongX(xs)));
  EXPECT_EQ(tick(), BT::NodeStatus::SUCCESS);
  const auto classes = outputClasses();
  ASSERT_EQ(classes.size(), xs.size());
  for (size_t i = 0; i < xs.size(); ++i) {
    EXPECT_EQ(classes[i], xs[i] >= 5.0 ? LAST_MILE : UNKNOWN) << "pose at x = " << xs[i];
  }
}

TEST_F(PathClassifierTestFixture, FiltersBlipAndKeepsShortLastMile)
{
  // Walls only at x in [0, 0.1) confine the 3 poses within 0.5 m of them
  costmap_pub_->publish(makeCorridor(0.55, 0.85, 0.0, 0.1));
  publishSquareFootprint(0.3);
  setPath(makePath(alongX({-3.0, -2.5, -2.0, -1.5, -1.0, -0.5, 0.0, 0.5, 1.0, 1.5, 2.0})));
  createTree(confinedXml(std::string(kInflation) + R"( default_class="1")"));
  const auto raw = classifyUntil(
    [](const Classes & classes) {
      return std::count(classes.begin(), classes.end(), CONFINED) > 0;
    });
  EXPECT_EQ(std::count(raw.begin(), raw.end(), CONFINED), 3);

  // The filter drops the 3 pose blip, while the 2 pose last mile after it is kept
  createTree(
    "<Sequence>" + confinedXml(std::string(kInflation) + R"( default_class="1")") +
    R"(<FilterPoseClasses path="{path}" input_pose_classes="{pose_classes}" )"
    R"(output_pose_classes="{pose_classes}" hysteresis_window="4"/>)"
    R"(<ClassifyLastMile path="{path}" input_pose_classes="{pose_classes}" )"
    R"(output_pose_classes="{pose_classes}" last_mile_distance="0.75"/>)"
    "</Sequence>");
  EXPECT_EQ(tick(), BT::NodeStatus::SUCCESS);
  Classes expected(11, FREE);
  expected[9] = expected[10] = LAST_MILE;
  EXPECT_EQ(outputClasses(), expected);

  // Pose classes that don't match the path fail the filter
  config_->blackboard->set<Classes>("pose_classes", Classes(3, FREE));
  createTree(
    R"(<FilterPoseClasses path="{path}" input_pose_classes="{pose_classes}" )"
    R"(output_pose_classes="{pose_classes}"/>)");
  EXPECT_EQ(tick(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(outputClasses().empty());
}

TEST(ClassifyConfinedSpaceGeometryTest, InflateOffsetsEachEdgeByDelta)
{
  const auto rectangle = makeRectangle();
  const Footprint pentagon = {
    makePoint(0.45, 0.05), makePoint(0.30, -0.30), makePoint(-0.35, -0.20),
    makePoint(-0.25, 0.30), makePoint(0.20, 0.28)};
  const Footprint collinear = {
    makePoint(0.45, 0.375), makePoint(-0.1, 0.375), makePoint(-0.65, 0.375),
    makePoint(-0.65, -0.375), makePoint(-0.1, -0.375), makePoint(0.45, -0.375)};

  const double delta = 0.05;
  for (const auto & fp : {rectangle, pentagon, collinear}) {
    for (const auto & wound : {fp, Footprint(fp.rbegin(), fp.rend())}) {
      const auto inflated = ConfinedSpaceGeometry::inflateFootprint(wound, delta);
      expectEdgesOffsetBy(wound, inflated, delta);
      EXPECT_GT(area(inflated), area(wound));
    }
  }
}

TEST(ClassifyConfinedSpaceGeometryTest, InflateRejectsUnsupportedFootprints)
{
  auto closed = makeRectangle();
  closed.push_back(closed.front());
  Footprint star;
  for (int i = 0; i < 7; ++i) {
    const double angle = i * 4.0 * M_PI / 7.0;
    star.push_back(makePoint(0.4 * std::cos(angle), 0.4 * std::sin(angle)));
  }

  const std::vector<std::pair<std::string, Footprint>> cases = {
    {"concave notch", {
        makePoint(0.5, 0.3), makePoint(-0.5, 0.5), makePoint(-0.4, 0.0),
        makePoint(-0.5, -0.5), makePoint(0.5, -0.3)}},
    {"8 degree slit", {
        makePoint(0.5, 0.5), makePoint(-0.5, 0.5), makePoint(-0.5, 0.05), makePoint(0.2, 0.0),
        makePoint(-0.5, -0.05), makePoint(-0.5, -0.5), makePoint(0.5, -0.5)}},
    {"10 degree nose", {makePoint(1.0, 0.0), makePoint(-0.1, 0.1), makePoint(-0.1, -0.1)}},
    {"two points", {makePoint(0.3, 0.3), makePoint(-0.3, -0.3)}},
    {"closed by repeating the first point", closed},
    {"repeated concave corner", {
        makePoint(0.5, 0.3), makePoint(-0.5, 0.5), makePoint(-0.4, 0.0), makePoint(-0.4, 0.0),
        makePoint(-0.5, -0.5), makePoint(0.5, -0.3)}},
    {"star winding around twice", star},
  };
  for (const auto & [name, fp] : cases) {
    EXPECT_TRUE(ConfinedSpaceGeometry::inflateFootprint(fp, 0.05).empty()) << name;
  }
}

TEST(ClassifyConfinedSpaceGeometryTest, OppositePairs)
{
  // Front <-> rear and left <-> right
  EXPECT_EQ(
    ConfinedSpaceGeometry::buildOppositePairs(makeRectangle()), (std::vector<size_t>{2, 3, 0, 1}));

  // For a regular hexagon the opposite of edge i is edge (i + 3) % 6
  Footprint hexagon;
  for (int i = 0; i < 6; ++i) {
    hexagon.push_back(makePoint(std::cos(i * M_PI / 3.0), std::sin(i * M_PI / 3.0)));
  }
  EXPECT_EQ(
    ConfinedSpaceGeometry::buildOppositePairs(hexagon), (std::vector<size_t>{3, 4, 5, 0, 1, 2}));
}

TEST(FilterPoseClassesTest, FilterCases)
{
  struct Case
  {
    std::string input;
    int window;
    std::string expected;
  };
  // One pose per letter, the letter being its class
  const std::vector<Case> cases = {
    {"", 3, ""},
    {"AAAABBAAAA", 3, "AAAAAAAAAA"},  // run shorter than the window
    {"AAAABBB", 3, "AAAABBB"},  // trailing run of exactly the window
    {"AAAAABB", 3, "AAAAAAA"},  // unconfirmed trailing run
    {"AAABBABBAAA", 3, "AAAAAAAAAAA"},  // flicker never confirms
    {"AABBCCC", 3, "CCCCCCC"},  // poses before the first confirmed class take it
    {"AABBCCAA", 2, "AABBCCAA"},  // multiple transitions
    {"ABCABC", 1, "ABCABC"},  // window of one passes classes through
    {"AAABBBB", 3, "AAABBBB"},  // first run of exactly the window
    {"AB", 3, "AA"},  // nothing confirmed keeps the first class
    {"ABAB", 0, "ABAB"},  // window below one is treated as one
    {"ABAB", -2, "ABAB"},
  };
  for (const auto & c : cases) {
    const auto filtered =
      FilterPoseClasses::filterClasses(Classes(c.input.begin(), c.input.end()), c.window);
    EXPECT_EQ(std::string(filtered.begin(), filtered.end()), c.expected)
      << c.input << " with a window of " << c.window;
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int all_successful = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return all_successful;
}
