// Copyright (c) 2023 Samsung R&D Institute Russia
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
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/parameter.hpp"
#include "rclcpp/parameter_value.hpp"
#include "rclcpp/utilities.hpp"
#include "geometry_msgs/msg/point32.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

#include "nav2_ros_common/transform_manager.hpp"

#include "nav2_msgs/msg/polygon_object.hpp"
#include "nav2_msgs/msg/circle_object.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav2_util/occ_grid_utils.hpp"

#include "nav2_map_server/vector_object_shapes.hpp"
#include "nav2_map_server/vector_object_utils.hpp"

static constexpr double EPSILON = std::numeric_limits<float>::epsilon();

static const char POLYGON_NAME[]{"Polygon"};
static const char CIRCLE_NAME[]{"Circle"};
static const char GLOBAL_FRAME_ID[]{"map"};
static const char SHAPE_FRAME_ID[]{"shape"};
static double FRAME_SHIFT = 0.1;
static std::vector<double> POINTS{1.0, 1.0, -1.0, 1.0, -1.0, -1.0, 1.0, -1.0};
static std::vector<double> CENTER{0.0, 0.0};

class PolygonWrapper : public nav2_map_server::Polygon
{
public:
  explicit PolygonWrapper(const nav2::LifecycleNode::WeakPtr & node)
  : Polygon(node)
  {}

  geometry_msgs::msg::Polygon::SharedPtr getPoly()
  {
    return polygon_;
  }
};  // PolygonWrapper

class CircleWrapper : public nav2_map_server::Circle
{
public:
  explicit CircleWrapper(const nav2::LifecycleNode::WeakPtr & node)
  : Circle(node)
  {}

  geometry_msgs::msg::Point32::SharedPtr getCenter()
  {
    return center_;
  }
};  // CircleWrapper

class Tester : public ::testing::Test
{
public:
  Tester();
  ~Tester();

protected:
  void setPolygonParams(const std::string & uuid);
  void setCircleParams(const std::string & uuid);
  nav2_msgs::msg::PolygonObject::SharedPtr makePolygonObject(
    const std::vector<unsigned char> & uuid);
  nav2_msgs::msg::CircleObject::SharedPtr makeCircleObject(
    const std::vector<unsigned char> & uuid);

  rclcpp::Time sendTransform();

  nav_msgs::msg::OccupancyGrid::SharedPtr makeMap();
  void verifyPolygonBorders(nav_msgs::msg::OccupancyGrid::SharedPtr map);
  void verifyCircleBorders(nav_msgs::msg::OccupancyGrid::SharedPtr map);
  void verifyMapEmpty(nav_msgs::msg::OccupancyGrid::SharedPtr map);

  void comparePolygonObjects(
    nav2_msgs::msg::PolygonObject::SharedPtr p1,
    nav2_msgs::msg::PolygonObject::SharedPtr p2);
  void compareCircleObjects(
    nav2_msgs::msg::CircleObject::SharedPtr c1,
    nav2_msgs::msg::CircleObject::SharedPtr c2);

  nav2::TransformManager::SharedPtr transform_manager_;

  std::shared_ptr<PolygonWrapper> polygon_;
  std::shared_ptr<CircleWrapper> circle_;

  nav2::LifecycleNode::SharedPtr node_;
};  // Tester

Tester::Tester()
{
  node_ = std::make_shared<nav2::LifecycleNode>("test_node");

  // Create shapes
  polygon_ = std::make_shared<PolygonWrapper>(node_);
  circle_ = std::make_shared<CircleWrapper>(node_);

  // Transform manager initialization
  transform_manager_ = nav2::create_transform_manager(node_);
}

Tester::~Tester()
{
  polygon_.reset();
  circle_.reset();

  node_.reset();

  transform_manager_.reset();
}

void Tester::setPolygonParams(const std::string & uuid)
{
  const std::string polygon_name(POLYGON_NAME);

  node_->declare_parameter(
    polygon_name + ".type", rclcpp::ParameterValue("polygon"));
  node_->set_parameter(
    rclcpp::Parameter(polygon_name + ".type", "polygon"));

  node_->declare_parameter(
    polygon_name + ".frame_id", rclcpp::ParameterValue(GLOBAL_FRAME_ID));
  node_->set_parameter(
    rclcpp::Parameter(polygon_name + ".frame_id", GLOBAL_FRAME_ID));

  node_->declare_parameter(
    polygon_name + ".closed", rclcpp::ParameterValue(true));
  node_->set_parameter(
    rclcpp::Parameter(polygon_name + ".closed", true));

  node_->declare_parameter(
    polygon_name + ".value", rclcpp::ParameterValue(nav2_util::OCC_GRID_OCCUPIED));
  node_->set_parameter(
    rclcpp::Parameter(polygon_name + ".value", nav2_util::OCC_GRID_OCCUPIED));

  node_->declare_parameter(
    polygon_name + ".points", rclcpp::ParameterValue(POINTS));
  node_->set_parameter(
    rclcpp::Parameter(polygon_name + ".points", POINTS));

  if (!uuid.empty()) {
    node_->declare_parameter(
      polygon_name + ".uuid", rclcpp::ParameterValue(uuid));
    node_->set_parameter(
      rclcpp::Parameter(polygon_name + ".uuid", uuid));
  }
}

void Tester::setCircleParams(const std::string & uuid)
{
  const std::string circle_name(CIRCLE_NAME);

  node_->declare_parameter(
    circle_name + ".type", rclcpp::ParameterValue("circle"));
  node_->set_parameter(
    rclcpp::Parameter(circle_name + ".type", "circle"));

  node_->declare_parameter(
    circle_name + ".frame_id", rclcpp::ParameterValue(GLOBAL_FRAME_ID));
  node_->set_parameter(
    rclcpp::Parameter(circle_name + ".frame_id", GLOBAL_FRAME_ID));

  node_->declare_parameter(
    circle_name + ".fill", rclcpp::ParameterValue(true));
  node_->set_parameter(
    rclcpp::Parameter(circle_name + ".fill", true));

  node_->declare_parameter(
    circle_name + ".value", rclcpp::ParameterValue(nav2_util::OCC_GRID_OCCUPIED));
  node_->set_parameter(
    rclcpp::Parameter(circle_name + ".value", nav2_util::OCC_GRID_OCCUPIED));

  node_->declare_parameter(
    circle_name + ".center", rclcpp::ParameterValue(CENTER));
  node_->set_parameter(
    rclcpp::Parameter(circle_name + ".center", CENTER));

  node_->declare_parameter(
    circle_name + ".radius", rclcpp::ParameterValue(1.0));
  node_->set_parameter(
    rclcpp::Parameter(circle_name + ".radius", 1.0));

  if (!uuid.empty()) {
    node_->declare_parameter(
      circle_name + ".uuid", rclcpp::ParameterValue(uuid));
    node_->set_parameter(
      rclcpp::Parameter(circle_name + ".uuid", uuid));
  }
}

nav2_msgs::msg::PolygonObject::SharedPtr Tester::makePolygonObject(
  const std::vector<unsigned char> & uuid)
{
  nav2_msgs::msg::PolygonObject::SharedPtr po = std::make_shared<nav2_msgs::msg::PolygonObject>();
  po->header.frame_id = GLOBAL_FRAME_ID;
  if (uuid.size() == 16) {
    // uuid could be optionally specified
    std::array<unsigned char, 16> uuid_array;
    std::copy(uuid.begin(), uuid.end(), uuid_array.begin());
    po->uuid.uuid = uuid_array;
  }
  geometry_msgs::msg::Point32 p;
  p.x = 1.0;
  p.y = 1.0;
  po->points.push_back(p);
  p.x = -1.0;
  po->points.push_back(p);
  p.y = -1.0;
  po->points.push_back(p);
  p.x = 1.0;
  po->points.push_back(p);
  po->closed = true;
  po->value = nav2_util::OCC_GRID_OCCUPIED;

  return po;
}

nav2_msgs::msg::CircleObject::SharedPtr Tester::makeCircleObject(
  const std::vector<unsigned char> & uuid)
{
  nav2_msgs::msg::CircleObject::SharedPtr co = std::make_shared<nav2_msgs::msg::CircleObject>();
  co->header.frame_id = GLOBAL_FRAME_ID;
  if (uuid.size() == 16) {
    // uuid could be optionally specified
    std::array<unsigned char, 16> uuid_array;
    std::copy(uuid.begin(), uuid.end(), uuid_array.begin());
    co->uuid.uuid = uuid_array;
  }
  co->center.x = 0.0;
  co->center.y = 0.0;
  co->radius = 1.0;
  co->fill = true;
  co->value = nav2_util::OCC_GRID_OCCUPIED;

  return co;
}

rclcpp::Time Tester::sendTransform()
{
  geometry_msgs::msg::TransformStamped transform;

  // global_frame -> shape_frame transform
  transform.header.frame_id = GLOBAL_FRAME_ID;
  transform.child_frame_id = SHAPE_FRAME_ID;

  transform.header.stamp = node_->now();
  transform.transform.translation.x = FRAME_SHIFT;
  transform.transform.translation.y = FRAME_SHIFT;
  transform.transform.translation.z = 0.0;
  transform.transform.rotation.x = 0.0;
  transform.transform.rotation.y = 0.0;
  transform.transform.rotation.z = 0.0;
  transform.transform.rotation.w = 1.0;

  transform_manager_->sendTransform(transform);
  transform_manager_->getRawBuffer()->setTransform(transform, "test", false);

  return transform.header.stamp;
}

nav_msgs::msg::OccupancyGrid::SharedPtr Tester::makeMap()
{
  nav_msgs::msg::OccupancyGrid::SharedPtr map = std::make_shared<nav_msgs::msg::OccupancyGrid>();
  map->header.frame_id = GLOBAL_FRAME_ID;
  map->info.resolution = 0.1;
  map->info.width = 40;
  map->info.height = 40;
  map->info.origin.position.x = -2.0;
  map->info.origin.position.y = -2.0;
  map->data = std::vector<int8_t>(400 * 400, nav2_util::OCC_GRID_FREE);

  return map;
}

void Tester::verifyPolygonBorders(nav_msgs::msg::OccupancyGrid::SharedPtr map)
{
  // Map is expected to be as follows:
  // 0 0 0 0 0 0 0 0
  // 0 0 x x x x 0 0
  // 0 0 x 0 0 0 0 0
  // 0 0 x 0 0 0 0 0
  // 0 0 x x x x 0 0
  // 0 0 0 0 0 0 0 0
  const unsigned int map_center_x = 19;
  const unsigned int map_center_y = 19;

  for (unsigned int my = 0; my < map->info.height; my++) {
    for (unsigned int mx = 0; mx < map->info.width; mx++) {
      if (my == map_center_y - 10 && mx >= map_center_x - 10 && mx <= map_center_x + 10) {
        // 1st border
        ASSERT_EQ(map->data[my * map->info.width + mx], nav2_util::OCC_GRID_OCCUPIED);
      } else if (mx == map_center_x - 10 && my >= map_center_y - 10 && my <= map_center_y + 10) {
        // 2nd border
        ASSERT_EQ(map->data[my * map->info.width + mx], nav2_util::OCC_GRID_OCCUPIED);
      } else if (my == map_center_y + 10 && mx >= map_center_x - 10 && mx <= map_center_x + 10) {
        // 3rd border
        ASSERT_EQ(map->data[my * map->info.width + mx], nav2_util::OCC_GRID_OCCUPIED);
      } else {
        // Does not belong to any border
        ASSERT_EQ(map->data[my * map->info.width + mx], nav2_util::OCC_GRID_FREE);
      }
    }
  }
}

void Tester::verifyCircleBorders(nav_msgs::msg::OccupancyGrid::SharedPtr map)
{
  // Circle center in cell coordinates
  const double circle_center_x = 19.5;  // 19 cell's origin + 0.5 center of cell
  const double circle_center_y = 19.5;  // 19 cell's origin + 0.5 center of cell

  double radius;
  for (unsigned int my = 0; my < map->info.height; my++) {
    for (unsigned int mx = 0; mx < map->info.width; mx++) {
      if (map->data[my * map->info.width + mx] == nav2_util::OCC_GRID_OCCUPIED) {
        radius = std::hypot(circle_center_x - mx, circle_center_y - my);
        ASSERT_NEAR(radius, 10.0, 1.0);  // Border drift no more than once cell
      }
    }
  }
}

void Tester::verifyMapEmpty(nav_msgs::msg::OccupancyGrid::SharedPtr map)
{
  for (unsigned int my = 0; my < map->info.height; my++) {
    for (unsigned int mx = 0; mx < map->info.width; mx++) {
      ASSERT_EQ(map->data[my * map->info.width + mx], nav2_util::OCC_GRID_FREE);
    }
  }
}

void Tester::comparePolygonObjects(
  nav2_msgs::msg::PolygonObject::SharedPtr p1,
  nav2_msgs::msg::PolygonObject::SharedPtr p2)
{
  ASSERT_EQ(p1->header.frame_id, p2->header.frame_id);
  ASSERT_EQ(p1->uuid.uuid, p2->uuid.uuid);
  ASSERT_EQ(p1->points.size(), p2->points.size());
  for (unsigned int i = 0; i < p1->points.size(); i++) {
    ASSERT_NEAR(p1->points[i].x, p2->points[i].x, EPSILON);
    ASSERT_NEAR(p1->points[i].y, p2->points[i].y, EPSILON);
  }
  ASSERT_EQ(p1->closed, p2->closed);
  ASSERT_EQ(p1->value, p2->value);
}

void Tester::compareCircleObjects(
  nav2_msgs::msg::CircleObject::SharedPtr c1,
  nav2_msgs::msg::CircleObject::SharedPtr c2)
{
  ASSERT_EQ(c1->header.frame_id, c2->header.frame_id);
  ASSERT_EQ(c1->uuid.uuid, c2->uuid.uuid);
  ASSERT_NEAR(c1->center.x, c2->center.x, EPSILON);
  ASSERT_NEAR(c1->center.y, c2->center.y, EPSILON);
  ASSERT_NEAR(c1->radius, c2->radius, EPSILON);
  ASSERT_EQ(c1->fill, c2->fill);
  ASSERT_EQ(c1->value, c2->value);
}

//---------- Polygon testcases ----------

TEST_F(Tester, testPolygonObtainParams)
{
  setPolygonParams("01010101-0101-0101-0101-010101010101");
  ASSERT_TRUE(polygon_->obtainParams(POLYGON_NAME));

  ASSERT_EQ(polygon_->getType(), nav2_map_server::POLYGON);
  ASSERT_EQ(polygon_->getValue(), nav2_util::OCC_GRID_OCCUPIED);
  ASSERT_EQ(polygon_->getFrameID(), GLOBAL_FRAME_ID);
  ASSERT_EQ(polygon_->isFill(), true);
  ASSERT_EQ(polygon_->getUUID(), "01010101-0101-0101-0101-010101010101");
}

TEST_F(Tester, testPolygonObtainIncorrectParams)
{
  // Setting polygon parameters w/o points
  const std::string polygon_name(POLYGON_NAME);

  node_->declare_parameter(
    polygon_name + ".type", rclcpp::ParameterValue("polygon"));
  node_->set_parameter(
    rclcpp::Parameter(polygon_name + ".type", "polygon"));

  node_->declare_parameter(
    polygon_name + ".frame_id", rclcpp::ParameterValue(GLOBAL_FRAME_ID));
  node_->set_parameter(
    rclcpp::Parameter(polygon_name + ".frame_id", GLOBAL_FRAME_ID));

  node_->declare_parameter(
    polygon_name + ".closed", rclcpp::ParameterValue(true));
  node_->set_parameter(
    rclcpp::Parameter(polygon_name + ".closed", true));

  node_->declare_parameter(
    polygon_name + ".value", rclcpp::ParameterValue(nav2_util::OCC_GRID_OCCUPIED));
  node_->set_parameter(
    rclcpp::Parameter(polygon_name + ".value", nav2_util::OCC_GRID_OCCUPIED));

  node_->declare_parameter(
    polygon_name + ".points", rclcpp::PARAMETER_DOUBLE_ARRAY);

  // Check that points is mandatory parameter for the polygon
  ASSERT_FALSE(polygon_->obtainParams(polygon_name));

  // Setting incorrect number of points
  node_->set_parameter(
    rclcpp::Parameter(polygon_name + ".points", std::vector{1.0, 2.0, 3.0}));
  ASSERT_FALSE(polygon_->obtainParams(polygon_name));
  node_->set_parameter(
    rclcpp::Parameter(polygon_name + ".points", POINTS));

  // Setting incorrect UUID
  node_->declare_parameter(
    polygon_name + ".uuid", rclcpp::ParameterValue("incorrect-uuid"));
  node_->set_parameter(
    rclcpp::Parameter(polygon_name + ".uuid", "incorrect-uuid"));
  ASSERT_FALSE(polygon_->obtainParams(polygon_name));
}

TEST_F(Tester, testPolygonSetParams)
{
  nav2_msgs::msg::PolygonObject::SharedPtr po = makePolygonObject(
    std::vector<unsigned char>{1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 2});

  // Check that parameters were set correctly
  ASSERT_TRUE(polygon_->setParams(po));
  ASSERT_EQ(polygon_->getType(), nav2_map_server::POLYGON);
  ASSERT_EQ(polygon_->getValue(), nav2_util::OCC_GRID_OCCUPIED);
  ASSERT_EQ(polygon_->getFrameID(), GLOBAL_FRAME_ID);
  ASSERT_EQ(polygon_->isFill(), true);
  ASSERT_EQ(polygon_->getUUID(), "01010101-0101-0101-0101-020202020202");

  // Verify that getting the parameters also works correctly
  nav2_msgs::msg::PolygonObject::SharedPtr params = polygon_->getParams();
  comparePolygonObjects(params, po);
}

TEST_F(Tester, testPolygonSetIncorrectParams)
{
  nav2_msgs::msg::PolygonObject::SharedPtr po = makePolygonObject(
    std::vector<unsigned char>());
  // Setting incorrect number of vertices
  po->points.resize(2);

  // And check that it is failed to set these parameters
  ASSERT_FALSE(polygon_->setParams(po));
}

TEST_F(Tester, testPolygonBoundaries)
{
  setPolygonParams("");
  ASSERT_TRUE(polygon_->obtainParams(POLYGON_NAME));

  double min_x, min_y, max_x, max_y;
  polygon_->getBoundaries(min_x, min_y, max_x, max_y);

  ASSERT_NEAR(min_x, -1.0, EPSILON);
  ASSERT_NEAR(min_y, -1.0, EPSILON);
  ASSERT_NEAR(max_x, 1.0, EPSILON);
  ASSERT_NEAR(max_y, 1.0, EPSILON);
}

TEST_F(Tester, testPolygonPoints)
{
  setPolygonParams("");
  ASSERT_TRUE(polygon_->obtainParams(POLYGON_NAME));

  ASSERT_TRUE(polygon_->isPointInside(0.0, 0.0));
  ASSERT_FALSE(polygon_->isPointInside(-2.0, -2.0));
  ASSERT_FALSE(polygon_->isPointInside(2.0, 2.0));
}

TEST_F(Tester, testPolygonBorders)
{
  setPolygonParams("");
  node_->set_parameter(
    rclcpp::Parameter(std::string(POLYGON_NAME) + ".closed", false));
  ASSERT_TRUE(polygon_->obtainParams(POLYGON_NAME));

  nav_msgs::msg::OccupancyGrid::SharedPtr map = makeMap();

  polygon_->putBorders(map, nav2_map_server::OverlayType::OVERLAY_SEQ);

  verifyPolygonBorders(map);
}

TEST_F(Tester, testPolygonBordersOutOfBoundaries)
{
  setPolygonParams("");
  node_->set_parameter(
    rclcpp::Parameter(std::string(POLYGON_NAME) + ".closed", false));
  // Set polygon to be out of map
  node_->set_parameter(
    rclcpp::Parameter(
      std::string(POLYGON_NAME) + ".points",
      std::vector<double>{5.0, 5.0, 6.0, 5.0, 5.0, 6.0}));
  ASSERT_TRUE(polygon_->obtainParams(POLYGON_NAME));

  nav_msgs::msg::OccupancyGrid::SharedPtr map = makeMap();

  polygon_->putBorders(map, nav2_map_server::OverlayType::OVERLAY_SEQ);

  verifyMapEmpty(map);
}

TEST_F(Tester, testPolygonBordersOnePointInsideBoundaries)
{
  setPolygonParams("");
  node_->set_parameter(
    rclcpp::Parameter(std::string(POLYGON_NAME) + ".closed", false));
  // Now, set the first point inside the map and the others out of the map
  node_->set_parameter(
    rclcpp::Parameter(
      std::string(POLYGON_NAME) + ".points",
      std::vector<double>{0.5, 0.5, 6.0, 5.0, 5.0, 6.0}));
  ASSERT_TRUE(polygon_->obtainParams(POLYGON_NAME));

  nav_msgs::msg::OccupancyGrid::SharedPtr map = makeMap();

  polygon_->putBorders(map, nav2_map_server::OverlayType::OVERLAY_SEQ);

  verifyMapEmpty(map);
}

TEST_F(Tester, testPolygonDifferentFrame)
{
  setPolygonParams("");
  // Change shape's frame ID to differ from global one
  node_->set_parameter(
    rclcpp::Parameter(std::string(POLYGON_NAME) + ".frame_id", SHAPE_FRAME_ID));
  ASSERT_TRUE(polygon_->obtainParams(POLYGON_NAME));

  sendTransform();

  // Check that shape coordinates are not transformed
  geometry_msgs::msg::Polygon::SharedPtr poly = polygon_->getPoly();
  ASSERT_NEAR(poly->points[0].x, 1.0, EPSILON);
  ASSERT_NEAR(poly->points[0].y, 1.0, EPSILON);
  ASSERT_NEAR(poly->points[1].x, -1.0, EPSILON);
  ASSERT_NEAR(poly->points[1].y, 1.0, EPSILON);
  ASSERT_NEAR(poly->points[2].x, -1.0, EPSILON);
  ASSERT_NEAR(poly->points[2].y, -1.0, EPSILON);
  ASSERT_NEAR(poly->points[3].x, 1.0, EPSILON);
  ASSERT_NEAR(poly->points[3].y, -1.0, EPSILON);

  // Transform shape coordinates to global frame
  std::string error = "previous failure";
  ASSERT_TRUE(polygon_->toFrame(GLOBAL_FRAME_ID, transform_manager_, 1.0, &error));
  EXPECT_TRUE(error.empty());

  // Verify that shape coordinates were transformed to global frame successfully
  poly = polygon_->getPoly();
  ASSERT_NEAR(poly->points[0].x, 1.0 + FRAME_SHIFT, EPSILON);
  ASSERT_NEAR(poly->points[0].y, 1.0 + FRAME_SHIFT, EPSILON);
  ASSERT_NEAR(poly->points[1].x, -1.0 + FRAME_SHIFT, EPSILON);
  ASSERT_NEAR(poly->points[1].y, 1.0 + FRAME_SHIFT, EPSILON);
  ASSERT_NEAR(poly->points[2].x, -1.0 + FRAME_SHIFT, EPSILON);
  ASSERT_NEAR(poly->points[2].y, -1.0 + FRAME_SHIFT, EPSILON);
  ASSERT_NEAR(poly->points[3].x, 1.0 + FRAME_SHIFT, EPSILON);
  ASSERT_NEAR(poly->points[3].y, -1.0 + FRAME_SHIFT, EPSILON);

  // Try to transform to incorrect frame
  ASSERT_FALSE(polygon_->toFrame("incorrect_frame", transform_manager_, 0.1, &error));
  EXPECT_NE(error.find("incorrect_frame"), std::string::npos);
}

TEST_F(Tester, testPolygonTransformAtTimestamp)
{
  const auto transform_stamp = sendTransform();
  auto polygon_object = makePolygonObject({});
  polygon_object->header.frame_id = SHAPE_FRAME_ID;
  polygon_object->header.stamp = transform_stamp;
  ASSERT_TRUE(polygon_->setParams(polygon_object));

  ASSERT_TRUE(polygon_->toFrame(GLOBAL_FRAME_ID, transform_manager_, 0.1));

  const auto poly = polygon_->getPoly();
  ASSERT_NEAR(poly->points[0].x, 1.0 + FRAME_SHIFT, EPSILON);
  ASSERT_NEAR(poly->points[0].y, 1.0 + FRAME_SHIFT, EPSILON);
}

TEST_F(Tester, testPolygonTransformAtTimestampFailsWithoutTransform)
{
  auto polygon_object = makePolygonObject({});
  polygon_object->header.frame_id = SHAPE_FRAME_ID;
  polygon_object->header.stamp = node_->now();
  ASSERT_TRUE(polygon_->setParams(polygon_object));

  ASSERT_FALSE(polygon_->toFrame(GLOBAL_FRAME_ID, transform_manager_, 0.1));
}

//---------- Circles testcases ----------

TEST_F(Tester, testCircleObtainParams)
{
  setCircleParams("01010101-0101-0101-0101-010101010101");
  ASSERT_TRUE(circle_->obtainParams(CIRCLE_NAME));

  ASSERT_EQ(circle_->getType(), nav2_map_server::CIRCLE);
  ASSERT_EQ(circle_->getValue(), nav2_util::OCC_GRID_OCCUPIED);
  ASSERT_EQ(circle_->getFrameID(), GLOBAL_FRAME_ID);
  ASSERT_EQ(circle_->isFill(), true);
  ASSERT_EQ(circle_->getUUID(), "01010101-0101-0101-0101-010101010101");
}

TEST_F(Tester, testCircleObtainIncorrectParams)
{
  const std::string circle_name(CIRCLE_NAME);

  // Setting circle parameters w/o center and radius
  node_->declare_parameter(
    circle_name + ".type", rclcpp::ParameterValue("circle"));
  node_->set_parameter(
    rclcpp::Parameter(circle_name + ".type", "circle"));

  node_->declare_parameter(
    circle_name + ".frame_id", rclcpp::ParameterValue(GLOBAL_FRAME_ID));
  node_->set_parameter(
    rclcpp::Parameter(circle_name + ".frame_id", GLOBAL_FRAME_ID));

  node_->declare_parameter(
    circle_name + ".fill", rclcpp::ParameterValue(true));
  node_->set_parameter(
    rclcpp::Parameter(circle_name + ".fill", true));

  node_->declare_parameter(
    circle_name + ".value", rclcpp::ParameterValue(nav2_util::OCC_GRID_OCCUPIED));
  node_->set_parameter(
    rclcpp::Parameter(circle_name + ".value", nav2_util::OCC_GRID_OCCUPIED));

  node_->declare_parameter(
    circle_name + ".center", rclcpp::PARAMETER_DOUBLE_ARRAY);
  node_->declare_parameter(
    circle_name + ".radius", rclcpp::PARAMETER_DOUBLE);

  // Check that center and radius are mandatory parameter for the circle
  ASSERT_FALSE(circle_->obtainParams(circle_name));
  node_->set_parameter(
    rclcpp::Parameter(circle_name + ".center", CENTER));

  // Setting incorrect radius
  node_->set_parameter(
    rclcpp::Parameter(circle_name + ".radius", -1.0));
  ASSERT_FALSE(circle_->obtainParams(circle_name));
  node_->set_parameter(
    rclcpp::Parameter(circle_name + ".radius", 1.0));

  // Setting incorrect center format
  node_->set_parameter(
    rclcpp::Parameter(circle_name + ".center", std::vector<double>{0.0}));
  ASSERT_FALSE(circle_->obtainParams(circle_name));
  node_->set_parameter(
    rclcpp::Parameter(circle_name + ".center", CENTER));

  // Setting incorrect UUID
  node_->declare_parameter(
    circle_name + ".uuid", rclcpp::ParameterValue("incorrect-uuid"));
  node_->set_parameter(
    rclcpp::Parameter(circle_name + ".uuid", "incorrect-uuid"));
  ASSERT_FALSE(circle_->obtainParams(circle_name));
}

TEST_F(Tester, testCircleSetParams)
{
  nav2_msgs::msg::CircleObject::SharedPtr co = makeCircleObject(
    std::vector<unsigned char>{1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 2});

  // Check that parameters were set correctly
  ASSERT_TRUE(circle_->setParams(co));
  ASSERT_EQ(circle_->getType(), nav2_map_server::CIRCLE);
  ASSERT_EQ(circle_->getValue(), nav2_util::OCC_GRID_OCCUPIED);
  ASSERT_EQ(circle_->getFrameID(), GLOBAL_FRAME_ID);
  ASSERT_EQ(circle_->isFill(), true);
  ASSERT_EQ(circle_->getUUID(), "01010101-0101-0101-0101-020202020202");

  // Verify that getting the parameters also works correctly
  nav2_msgs::msg::CircleObject::SharedPtr params = circle_->getParams();
  compareCircleObjects(params, co);
}

TEST_F(Tester, testCircleSetIncorrectParams)
{
  nav2_msgs::msg::CircleObject::SharedPtr co = makeCircleObject(
    std::vector<unsigned char>());
  // Setting incorrect radius
  co->radius = -1.0;

  // And check that it is failed to set these parameters
  ASSERT_FALSE(circle_->setParams(co));
}

TEST_F(Tester, testCircleBoundaries)
{
  setCircleParams("");
  ASSERT_TRUE(circle_->obtainParams(CIRCLE_NAME));

  double min_x, min_y, max_x, max_y;
  circle_->getBoundaries(min_x, min_y, max_x, max_y);

  ASSERT_NEAR(min_x, -1.0, EPSILON);
  ASSERT_NEAR(min_y, -1.0, EPSILON);
  ASSERT_NEAR(max_x, 1.0, EPSILON);
  ASSERT_NEAR(max_y, 1.0, EPSILON);
}

TEST_F(Tester, testCirclePoints)
{
  setCircleParams("");
  ASSERT_TRUE(circle_->obtainParams(CIRCLE_NAME));

  ASSERT_TRUE(circle_->isPointInside(0.0, 0.0));
  ASSERT_FALSE(circle_->isPointInside(-1.0, -1.0));
  ASSERT_FALSE(circle_->isPointInside(1.0, 1.0));
}

TEST_F(Tester, testCircleBorders)
{
  setCircleParams("");
  node_->set_parameter(
    rclcpp::Parameter(std::string(CIRCLE_NAME) + ".fill", false));
  ASSERT_TRUE(circle_->obtainParams(CIRCLE_NAME));

  nav_msgs::msg::OccupancyGrid::SharedPtr map = makeMap();

  circle_->putBorders(map, nav2_map_server::OverlayType::OVERLAY_SEQ);

  verifyCircleBorders(map);
}

TEST_F(Tester, testCircleBordersOutOfBoundaries)
{
  setCircleParams("");
  node_->set_parameter(
    rclcpp::Parameter(std::string(CIRCLE_NAME) + ".fill", false));
  // Set circle to be out of map
  node_->set_parameter(
    rclcpp::Parameter(
      std::string(CIRCLE_NAME) + ".center",
      std::vector<double>{5.0, 5.0}));
  ASSERT_TRUE(circle_->obtainParams(CIRCLE_NAME));

  nav_msgs::msg::OccupancyGrid::SharedPtr map = makeMap();

  circle_->putBorders(map, nav2_map_server::OverlayType::OVERLAY_SEQ);

  verifyMapEmpty(map);
}

TEST_F(Tester, testCircleBordersOutsideMap)
{
  setCircleParams("");
  node_->set_parameter(
    rclcpp::Parameter(std::string(CIRCLE_NAME) + ".fill", false));
  // Set circle to be out of map
  node_->set_parameter(
    rclcpp::Parameter(
      std::string(CIRCLE_NAME) + ".center",
      std::vector<double>{-3.0, -3.0}));
  ASSERT_TRUE(circle_->obtainParams(CIRCLE_NAME));

  nav_msgs::msg::OccupancyGrid::SharedPtr map = makeMap();

  circle_->putBorders(map, nav2_map_server::OverlayType::OVERLAY_SEQ);

  verifyMapEmpty(map);
}

TEST_F(Tester, testCircleDifferentFrame)
{
  setCircleParams("");
  // Change shape's frame ID to differ from global one
  node_->set_parameter(
    rclcpp::Parameter(std::string(CIRCLE_NAME) + ".frame_id", SHAPE_FRAME_ID));
  ASSERT_TRUE(circle_->obtainParams(CIRCLE_NAME));

  sendTransform();

  // Check that shape coordinates are not transformed
  geometry_msgs::msg::Point32::SharedPtr center = circle_->getCenter();
  ASSERT_NEAR(center->x, 0.0, EPSILON);
  ASSERT_NEAR(center->y, 0.0, EPSILON);
  // Transform shape coordinates to global frame
  std::string error = "previous failure";
  ASSERT_TRUE(circle_->toFrame(GLOBAL_FRAME_ID, transform_manager_, 1.0, &error));
  EXPECT_TRUE(error.empty());

  // Verify that shape coordinates were transformed to global frame successfully
  center = circle_->getCenter();
  ASSERT_NEAR(center->x, FRAME_SHIFT, EPSILON);
  ASSERT_NEAR(center->y, FRAME_SHIFT, EPSILON);

  // Try to transform to incorrect frame
  ASSERT_FALSE(circle_->toFrame("incorrect_frame", transform_manager_, 0.1, &error));
  EXPECT_NE(error.find("incorrect_frame"), std::string::npos);
}

// Reference implementation: check every cell of the shape's bounding box
static nav_msgs::msg::OccupancyGrid::SharedPtr fillPerCell(
  nav2_map_server::Shape & shape, nav_msgs::msg::OccupancyGrid::ConstSharedPtr map,
  const nav2_map_server::OverlayType overlay_type)
{
  auto expected = std::make_shared<nav_msgs::msg::OccupancyGrid>(*map);
  double wx1, wy1, wx2, wy2;
  unsigned int mx1 = 0, my1 = 0, mx2 = 0, my2 = 0;
  shape.getBoundaries(wx1, wy1, wx2, wy2);
  EXPECT_TRUE(nav2_util::worldToMap(map, wx1, wy1, mx1, my1));
  EXPECT_TRUE(nav2_util::worldToMap(map, wx2, wy2, mx2, my2));
  for (unsigned int my = my1; my <= my2; my++) {
    for (unsigned int mx = mx1; mx <= mx2; mx++) {
      double wx, wy;
      nav2_util::mapToWorld(map, mx, my, wx, wy);
      if (shape.isPointInside(wx, wy)) {
        nav2_map_server::processVal(
          expected->data[my * map->info.width + mx], shape.getValue(), overlay_type);
      }
    }
  }
  return expected;
}

// Map with a mix of unknown, free and 50 cells so that overlay types give different results
static nav_msgs::msg::OccupancyGrid::SharedPtr makePrefilledMap()
{
  auto map = std::make_shared<nav_msgs::msg::OccupancyGrid>();
  map->header.frame_id = GLOBAL_FRAME_ID;
  map->info.resolution = 0.1;
  map->info.width = 40;
  map->info.height = 40;
  map->info.origin.position.x = -2.0;
  map->info.origin.position.y = -2.0;
  map->data.assign(40 * 40, nav2_util::OCC_GRID_UNKNOWN);
  for (unsigned int i = 0; i < map->data.size(); i++) {
    if (i % 7 == 0) {
      map->data[i] = 50;
    } else if (i % 3 == 0) {
      map->data[i] = nav2_util::OCC_GRID_FREE;
    }
  }
  return map;
}

static const nav2_map_server::OverlayType OVERLAYS[] = {
  nav2_map_server::OverlayType::OVERLAY_SEQ,
  nav2_map_server::OverlayType::OVERLAY_MAX,
  nav2_map_server::OverlayType::OVERLAY_MIN};

static void expectFillMatchesPerCell(nav2_map_server::Shape & shape, const std::string & label)
{
  for (const auto overlay : OVERLAYS) {
    auto map = makePrefilledMap();
    ASSERT_TRUE(shape.putFill(map, overlay)) << label;
    ASSERT_EQ(map->data, fillPerCell(shape, makePrefilledMap(), overlay)->data)
      << label << " overlay " << static_cast<int>(overlay);
  }
}

TEST_F(Tester, testPutFillRandomShapes)
{
  std::mt19937 generator(7);
  std::uniform_real_distribution<float> coordinate(-1.8f, 1.8f);
  std::uniform_int_distribution<int> vertices(3, 9);
  for (int iteration = 0; iteration < 200; iteration++) {
    auto po = makePolygonObject({});
    po->points.clear();
    const int count = vertices(generator);
    for (int i = 0; i < count; i++) {
      geometry_msgs::msg::Point32 p;
      p.x = coordinate(generator);
      p.y = coordinate(generator);
      if (i % 3 == 0) {
        // Put some vertices exactly on cell centers and cell edges
        p.x = std::round(p.x * 10.0f) / 10.0f + ((i % 2) ? 0.05f : 0.0f);
      }
      po->points.push_back(p);
    }
    ASSERT_TRUE(polygon_->setParams(po));
    expectFillMatchesPerCell(*polygon_, "polygon " + std::to_string(iteration));

    auto co = makeCircleObject({});
    co->center.x = coordinate(generator) / 2.0f;
    co->center.y = std::round(coordinate(generator) * 10.0f) / 20.0f;
    co->radius = 0.05 + std::abs(coordinate(generator)) / 2.0;
    ASSERT_TRUE(circle_->setParams(co));
    expectFillMatchesPerCell(*circle_, "circle " + std::to_string(iteration));
  }
}

TEST_F(Tester, testPutFillDegeneratePolygons)
{
  // Cell centers of the test map are at x, y = -1.95, -1.85, ..., 1.95
  const std::vector<std::pair<std::string, std::vector<std::pair<float, float>>>> cases = {
    {"bow-tie", {{-1.0f, -1.0f}, {1.0f, 1.0f}, {1.0f, -1.0f}, {-1.0f, 1.0f}}},
    {"horizontal edges on cell-center rows",
      {{-1.0f, 0.05f}, {1.0f, 0.05f}, {1.0f, 0.55f}, {-1.0f, 0.55f}}},
    {"vertical edges on cell-center columns",
      {{0.05f, -1.0f}, {0.55f, -1.0f}, {0.55f, 1.0f}, {0.05f, 1.0f}}},
    {"vertex on a cell center", {{-1.0f, -1.0f}, {1.0f, -1.0f}, {0.05f, 1.05f}}},
    {"duplicate consecutive vertices",
      {{-1.0f, -1.0f}, {-1.0f, -1.0f}, {1.0f, -1.0f}, {1.0f, 1.0f}, {1.0f, 1.0f}, {-1.0f, 1.0f}}},
    {"collinear vertices",
      {{-1.0f, -1.0f}, {0.0f, -1.0f}, {1.0f, -1.0f}, {1.0f, 1.0f}, {-1.0f, 1.0f}}},
    {"sub-cell polygon", {{0.01f, 0.01f}, {0.03f, 0.01f}, {0.02f, 0.03f}}},
    {"zero-area polygon", {{-1.0f, 0.0f}, {1.0f, 0.0f}, {0.0f, 0.0f}}},
    {"touching the last cell center",
      {{-1.0f, -1.0f}, {1.95f, -1.0f}, {1.95f, 1.95f}, {-1.0f, 1.95f}}},
    {"concave with a notch on a cell-center row",
      {{-1.5f, -1.5f}, {1.5f, -1.5f}, {1.5f, 1.5f}, {0.5f, 1.5f}, {0.5f, 0.05f}, {-0.5f, 0.05f},
        {-0.5f, 1.5f}, {-1.5f, 1.5f}}},
  };
  for (const auto & [label, vertices] : cases) {
    auto po = makePolygonObject({});
    po->points.clear();
    for (const auto & [x, y] : vertices) {
      geometry_msgs::msg::Point32 p;
      p.x = x;
      p.y = y;
      po->points.push_back(p);
    }
    ASSERT_TRUE(polygon_->setParams(po)) << label;
    expectFillMatchesPerCell(*polygon_, label);
  }
}

TEST_F(Tester, testPutFillOutsideMap)
{
  auto po = makePolygonObject({});
  for (auto & p : po->points) {
    p.x += 10.0f;
  }
  ASSERT_TRUE(polygon_->setParams(po));
  auto map = makeMap();
  ASSERT_FALSE(polygon_->putFill(map, nav2_map_server::OverlayType::OVERLAY_SEQ));
  verifyMapEmpty(map);

  // Polygon larger than the map
  po = makePolygonObject({});
  for (auto & p : po->points) {
    p.x *= 3.0f;
    p.y *= 3.0f;
  }
  ASSERT_TRUE(polygon_->setParams(po));
  ASSERT_FALSE(polygon_->putFill(map, nav2_map_server::OverlayType::OVERLAY_SEQ));
  verifyMapEmpty(map);
}

class CountingPolygon : public nav2_map_server::Polygon
{
public:
  explicit CountingPolygon(const nav2::LifecycleNode::WeakPtr & node)
  : Polygon(node)
  {}

  bool isPointInside(const double px, const double py) const override
  {
    ++point_checks;
    return Polygon::isPointInside(px, py);
  }

  mutable size_t point_checks{0};
};

TEST_F(Tester, testPutFillComplexity)
{
  auto po = makePolygonObject({});
  for (auto & p : po->points) {
    p.x *= 1.5f;
    p.y *= 1.5f;
  }
  auto polygon = std::make_shared<CountingPolygon>(node_);
  ASSERT_TRUE(polygon->setParams(po));

  auto map = makeMap();
  map->info.resolution = 0.01;
  map->info.width = 400;
  map->info.height = 400;
  map->data.assign(400 * 400, nav2_util::OCC_GRID_FREE);
  ASSERT_TRUE(polygon->putFill(map, nav2_map_server::OverlayType::OVERLAY_SEQ));

  const size_t filled = std::count(map->data.begin(), map->data.end(),
    nav2_util::OCC_GRID_OCCUPIED);
  ASSERT_EQ(filled, 300u * 300u);
  // Only span ends should be tested, not every cell
  EXPECT_LE(polygon->point_checks, 8u * 300u);
}

TEST_F(Tester, testPutFillLargeMap)
{
  // 9000 x 9000 cells at 5 cm resolution
  const unsigned int size = 9000;
  auto map = std::make_shared<nav_msgs::msg::OccupancyGrid>();
  map->header.frame_id = GLOBAL_FRAME_ID;
  map->info.resolution = 0.05;
  map->info.width = size;
  map->info.height = size;
  map->info.origin.position.x = 0.0;
  map->info.origin.position.y = 0.0;
  map->data.assign(static_cast<size_t>(size) * size, nav2_util::OCC_GRID_UNKNOWN);
  const auto cell = [&](unsigned int mx, unsigned int my) {
      return map->data[static_cast<size_t>(my) * size + mx];
    };

  // Rectangle: number of filled cells must be (columns inside) x (rows inside)
  auto po = makePolygonObject({});
  po->points.clear();
  for (auto [x, y] : {std::pair{10.1f, 20.3f}, {439.7f, 20.3f}, {439.7f, 430.9f},
      {10.1f, 430.9f}})
  {
    geometry_msgs::msg::Point32 p;
    p.x = x;
    p.y = y;
    po->points.push_back(p);
  }
  ASSERT_TRUE(polygon_->setParams(po));
  ASSERT_TRUE(polygon_->putFill(map, nav2_map_server::OverlayType::OVERLAY_SEQ));
  size_t columns_inside = 0, rows_inside = 0;
  for (unsigned int i = 0; i < size; i++) {
    double wx, wy;
    nav2_util::mapToWorld(map, i, i, wx, wy);
    columns_inside += polygon_->isPointInside(wx, 200.0);
    rows_inside += polygon_->isPointInside(200.0, wy);
  }
  EXPECT_EQ(columns_inside, 8592u);
  EXPECT_EQ(rows_inside, 8212u);
  EXPECT_EQ(
    static_cast<size_t>(std::count(
      map->data.begin(), map->data.end(), nav2_util::OCC_GRID_OCCUPIED)),
    columns_inside * rows_inside);
  EXPECT_EQ(cell(0, 0), nav2_util::OCC_GRID_UNKNOWN);
  EXPECT_EQ(cell(size - 1, size - 1), nav2_util::OCC_GRID_UNKNOWN);
  EXPECT_EQ(cell(size / 2, size / 2), nav2_util::OCC_GRID_OCCUPIED);

  // Triangle and circle: check a sample of cells plus some full rows and columns
  po->points.clear();
  for (auto [x, y] : {std::pair{5.0f, 100.0f}, {300.0f, 5.0f}, {445.0f, 440.0f}}) {
    geometry_msgs::msg::Point32 p;
    p.x = x;
    p.y = y;
    po->points.push_back(p);
  }
  po->value = 70;
  ASSERT_TRUE(polygon_->setParams(po));
  auto co = makeCircleObject({});
  co->center.x = 225.0;
  co->center.y = 225.0;
  co->radius = 210.0;
  co->value = 90;
  ASSERT_TRUE(circle_->setParams(co));
  map->data.assign(map->data.size(), nav2_util::OCC_GRID_UNKNOWN);
  ASSERT_TRUE(polygon_->putFill(map, nav2_map_server::OverlayType::OVERLAY_MAX));
  ASSERT_TRUE(circle_->putFill(map, nav2_map_server::OverlayType::OVERLAY_MAX));
  const auto expected = [&](unsigned int mx, unsigned int my) {
      double wx, wy;
      nav2_util::mapToWorld(map, mx, my, wx, wy);
      int8_t value = nav2_util::OCC_GRID_UNKNOWN;
      if (polygon_->isPointInside(wx, wy)) {
        value = 70;
      }
      if (circle_->isPointInside(wx, wy)) {
        value = 90;
      }
      return value;
    };
  size_t mismatches = 0;
  for (unsigned int my = 0; my < size; my += 37) {
    for (unsigned int mx = 0; mx < size; mx += 41) {
      mismatches += cell(mx, my) != expected(mx, my);
    }
  }
  for (unsigned int i = 0; i < size; i++) {
    for (unsigned int edge : {99u, 100u, 8699u, 8700u, 8799u, 8800u, size - 1}) {
      mismatches += cell(i, edge) != expected(i, edge);
      mismatches += cell(edge, i) != expected(edge, i);
    }
  }
  EXPECT_EQ(mismatches, 0u);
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
