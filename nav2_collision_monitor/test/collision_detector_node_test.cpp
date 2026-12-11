// Copyright (c) 2022 Samsung R&D Institute Russia
// Copyright (c) 2023 Pixel Robotics GmbH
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
#include <cmath>
#include <chrono>
#include <memory>
#include <utility>
#include <vector>
#include <string>
#include <limits>

#include "rclcpp/duration.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/parameter_value.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp/utilities.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_costmap_2d/cost_values.hpp"

#include "nav2_ros_common/transform_manager.hpp"

#include "nav2_collision_monitor/types.hpp"
#include "nav2_collision_monitor/collision_detector_node.hpp"

using namespace std::chrono_literals;

static constexpr double EPSILON = 1e-5;

static const char BASE_FRAME_ID[]{"base_link"};
static const char SOURCE_FRAME_ID[]{"base_source"};
static const char ODOM_FRAME_ID[]{"odom"};
static const char SCAN_NAME[]{"Scan"};
static const char POINTCLOUD_NAME[]{"PointCloud"};
static const char RANGE_NAME[]{"Range"};
static const char POLYGON_NAME[]{"Polygon"};
static const char COSTMAP_NAME[]{"Costmap"};
static const char POLYGON_SHAPE_TOPIC[]{"polygon_shape"};
static const char STATE_TOPIC[]{"collision_detector_state"};
static const char COLLISION_POINTS_MARKERS_TOPIC[]{"/collision_detector/collision_points_marker"};
static const char TRIGGERING_POINTS_TOPIC[]{"/collision_detector/triggering_points"};
static const int MIN_POINTS{1};
static const double SIMULATION_TIME_STEP{0.01};
static const double TRANSFORM_TOLERANCE{0.5};
static const double SOURCE_TIMEOUT{5.0};
static const double FREQUENCY{10.0};

enum PolygonType
{
  POLYGON_UNKNOWN = 0,
  POLYGON = 1,
  CIRCLE = 2
};

enum SourceType
{
  SOURCE_UNKNOWN = 0,
  SCAN = 1,
  POINTCLOUD = 2,
  RANGE = 3,
  POLYGON_SOURCE = 4,
  COSTMAP = 5
};

class CollisionDetectorWrapper : public nav2_collision_monitor::CollisionDetector
{
public:
  void start()
  {
    ASSERT_EQ(on_configure(get_current_state()), nav2::CallbackReturn::SUCCESS);
    ASSERT_EQ(on_activate(get_current_state()), nav2::CallbackReturn::SUCCESS);
  }

  void stop()
  {
    ASSERT_EQ(on_deactivate(get_current_state()), nav2::CallbackReturn::SUCCESS);
    ASSERT_EQ(on_cleanup(get_current_state()), nav2::CallbackReturn::SUCCESS);
    ASSERT_EQ(on_shutdown(get_current_state()), nav2::CallbackReturn::SUCCESS);
  }

  void configure()
  {
    ASSERT_EQ(on_configure(get_current_state()), nav2::CallbackReturn::SUCCESS);
  }

  void cant_configure()
  {
    ASSERT_EQ(on_configure(get_current_state()), nav2::CallbackReturn::FAILURE);
  }

  bool correctDataReceived(const double expected_dist, const rclcpp::Time & stamp)
  {
    for (std::shared_ptr<nav2_collision_monitor::Source> source : sources_) {
      std::vector<nav2_collision_monitor::Point> collision_points;
      source->getData(stamp, collision_points);
      if (collision_points.size() != 0) {
        const double dist = std::hypot(collision_points[0].x, collision_points[0].y);
        if (std::fabs(dist - expected_dist) <= EPSILON) {
          return true;
        }
      }
    }
    return false;
  }
};  // CollisionDetectorWrapper

class Tester : public ::testing::Test
{
public:
  Tester();
  ~Tester();

  // Configuring
  void setCommonParameters();
  void addPolygon(
    const std::string & polygon_name, const PolygonType type,
    const double size, const std::string & at);
  void addSource(const std::string & source_name, const SourceType type);
  void setVectors(
    const std::vector<std::string> & polygons,
    const std::vector<std::string> & sources);

  // Setting TF chains
  void sendTransforms(const rclcpp::Time & stamp);

  // Publish robot footprint
  void publishFootprint(const double radius, const rclcpp::Time & stamp);

  // Publish dynamic polygon shape on POLYGON_SHAPE_TOPIC
  void publishPolygonShape(const double size, const rclcpp::Time & stamp);

  // Main topic/data working routines
  void publishScan(const double dist, const rclcpp::Time & stamp);
  void publishPointCloud(const double dist, const rclcpp::Time & stamp);
  void publishRange(const double dist, const rclcpp::Time & stamp);
  void publishPolygon(const double dist, const rclcpp::Time & stamp);
  void publishCostmap(const double dist, const rclcpp::Time & stamp);
  bool waitData(
    const double expected_dist,
    const std::chrono::nanoseconds & timeout,
    const rclcpp::Time & stamp);
  bool waitState(const std::chrono::nanoseconds & timeout);
  void stateCallback(nav2_msgs::msg::CollisionDetectorState::ConstSharedPtr msg);
  bool waitCollisionPointsMarker(const std::chrono::nanoseconds & timeout);
  void collisionPointsMarkerCallback(visualization_msgs::msg::MarkerArray::ConstSharedPtr msg);
  bool waitTriggeringPoints(const std::chrono::nanoseconds & timeout);
  void triggeringPointsCallback(visualization_msgs::msg::MarkerArray::ConstSharedPtr msg);

protected:
  // CollisionDetector node
  std::shared_ptr<CollisionDetectorWrapper> cd_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;

  // Data source publishers
  nav2::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr
    scan_pub_;
  nav2::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
    pointcloud_pub_;
  nav2::Publisher<sensor_msgs::msg::Range>::SharedPtr
    range_pub_;
  nav2::Publisher<geometry_msgs::msg::PolygonInstanceStamped>::SharedPtr
    polygon_source_pub_;
  nav2::Publisher<nav2_msgs::msg::Costmap>::SharedPtr
    costmap_pub_;
  nav2::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr
    polygon_shape_pub_;

  nav2::Subscription<nav2_msgs::msg::CollisionDetectorState>::SharedPtr state_sub_;
  nav2_msgs::msg::CollisionDetectorState::ConstSharedPtr state_msg_;

  // CollisionMonitor collision points markers
  nav2::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr
    collision_points_marker_sub_;
  visualization_msgs::msg::MarkerArray::ConstSharedPtr collision_points_marker_msg_;

  // CollisionDetector triggering points markers
  nav2::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr
    triggering_points_sub_;
  visualization_msgs::msg::MarkerArray::ConstSharedPtr triggering_points_msg_;
};  // Tester

Tester::Tester()
{
  cd_ = std::make_shared<CollisionDetectorWrapper>();
  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(cd_->get_node_base_interface());

  scan_pub_ = cd_->create_publisher<sensor_msgs::msg::LaserScan>(
    SCAN_NAME, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  scan_pub_->on_activate();
  pointcloud_pub_ = cd_->create_publisher<sensor_msgs::msg::PointCloud2>(
    POINTCLOUD_NAME, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  pointcloud_pub_->on_activate();
  range_pub_ = cd_->create_publisher<sensor_msgs::msg::Range>(
    RANGE_NAME, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  range_pub_->on_activate();
  polygon_source_pub_ = cd_->create_publisher<geometry_msgs::msg::PolygonInstanceStamped>(
    POLYGON_NAME, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  polygon_source_pub_->on_activate();
  costmap_pub_ = cd_->create_publisher<nav2_msgs::msg::Costmap>(
    COSTMAP_NAME, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  costmap_pub_->on_activate();
  polygon_shape_pub_ = cd_->create_publisher<geometry_msgs::msg::PolygonStamped>(
    POLYGON_SHAPE_TOPIC, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  polygon_shape_pub_->on_activate();

  state_sub_ = cd_->create_subscription<nav2_msgs::msg::CollisionDetectorState>(
    STATE_TOPIC,
    std::bind(&Tester::stateCallback, this, std::placeholders::_1));

  collision_points_marker_sub_ = cd_->create_subscription<visualization_msgs::msg::MarkerArray>(
    COLLISION_POINTS_MARKERS_TOPIC,
    std::bind(&Tester::collisionPointsMarkerCallback, this, std::placeholders::_1));

  triggering_points_sub_ = cd_->create_subscription<visualization_msgs::msg::MarkerArray>(
    TRIGGERING_POINTS_TOPIC,
    std::bind(&Tester::triggeringPointsCallback, this, std::placeholders::_1));
}

Tester::~Tester()
{
  scan_pub_.reset();
  pointcloud_pub_->on_deactivate();
  pointcloud_pub_.reset();
  range_pub_->on_deactivate();
  range_pub_.reset();
  polygon_source_pub_->on_deactivate();
  polygon_source_pub_.reset();
  costmap_pub_->on_deactivate();
  costmap_pub_.reset();
  polygon_shape_pub_->on_deactivate();
  polygon_shape_pub_.reset();
  collision_points_marker_sub_.reset();
  triggering_points_sub_.reset();

  cd_.reset();
  executor_.reset();
}

bool Tester::waitState(const std::chrono::nanoseconds & timeout)
{
  rclcpp::Time start_time = cd_->now();
  while (rclcpp::ok() && cd_->now() - start_time <= rclcpp::Duration(timeout)) {
    if (state_msg_) {
      return true;
    }
    executor_->spin_some();
    std::this_thread::sleep_for(10ms);
  }
  return false;
}

bool Tester::waitCollisionPointsMarker(const std::chrono::nanoseconds & timeout)
{
  collision_points_marker_msg_ = nullptr;
  rclcpp::Time start_time = cd_->now();
  while (rclcpp::ok() && cd_->now() - start_time <= rclcpp::Duration(timeout)) {
    if (collision_points_marker_msg_) {
      return true;
    }
    executor_->spin_some();
    std::this_thread::sleep_for(10ms);
  }
  return false;
}

bool Tester::waitTriggeringPoints(const std::chrono::nanoseconds & timeout)
{
  triggering_points_msg_ = nullptr;
  rclcpp::Time start_time = cd_->now();
  while (rclcpp::ok() && cd_->now() - start_time <= rclcpp::Duration(timeout)) {
    if (triggering_points_msg_) {
      return true;
    }
    executor_->spin_some();
    std::this_thread::sleep_for(10ms);
  }
  return false;
}

void Tester::stateCallback(nav2_msgs::msg::CollisionDetectorState::ConstSharedPtr msg)
{
  state_msg_ = msg;
}

void Tester::collisionPointsMarkerCallback(visualization_msgs::msg::MarkerArray::ConstSharedPtr msg)
{
  collision_points_marker_msg_ = msg;
}

void Tester::triggeringPointsCallback(visualization_msgs::msg::MarkerArray::ConstSharedPtr msg)
{
  triggering_points_msg_ = msg;
}

void Tester::setCommonParameters()
{
  cd_->declare_parameter(
    "base_frame_id", rclcpp::ParameterValue(BASE_FRAME_ID));
  cd_->declare_parameter(
    "odom_frame_id", rclcpp::ParameterValue(ODOM_FRAME_ID));

  cd_->declare_parameter(
    "transform_tolerance", rclcpp::ParameterValue(TRANSFORM_TOLERANCE));
  cd_->declare_parameter(
    "source_timeout", rclcpp::ParameterValue(SOURCE_TIMEOUT));
  cd_->declare_parameter(
    "frequency", rclcpp::ParameterValue(FREQUENCY));
}

void Tester::addPolygon(
  const std::string & polygon_name, const PolygonType type,
  const double size, const std::string & at)
{
  if (type == POLYGON) {
    cd_->declare_parameter(
      polygon_name + ".type", rclcpp::ParameterValue("polygon"));

    const std::string points = "[[" +
      std::to_string(size) + ", " + std::to_string(size) + "], [" +
      std::to_string(size) + ", " + std::to_string(-size) + "], [" +
      std::to_string(-size) + ", " + std::to_string(-size) + "], [" +
      std::to_string(-size) + ", " + std::to_string(size) + "]]";
    cd_->declare_parameter(
      polygon_name + ".points", rclcpp::ParameterValue(points));
  } else if (type == CIRCLE) {
    cd_->declare_parameter(
      polygon_name + ".type", rclcpp::ParameterValue("circle"));

    cd_->declare_parameter(
      polygon_name + ".radius", rclcpp::ParameterValue(size));
  } else {  // type == POLYGON_UNKNOWN
    cd_->declare_parameter(
      polygon_name + ".type", rclcpp::ParameterValue("unknown"));
  }

  cd_->declare_parameter(
    polygon_name + ".action_type", rclcpp::ParameterValue(at));

  cd_->declare_parameter(
    polygon_name + ".min_points", rclcpp::ParameterValue(MIN_POINTS));

  cd_->declare_parameter(
    polygon_name + ".simulation_time_step", rclcpp::ParameterValue(SIMULATION_TIME_STEP));

  cd_->declare_parameter(
    polygon_name + ".visualize", rclcpp::ParameterValue(false));

  cd_->declare_parameter(
    polygon_name + ".polygon_pub_topic", rclcpp::ParameterValue(polygon_name));
}

void Tester::addSource(
  const std::string & source_name, const SourceType type)
{
  if (type == SCAN) {
    cd_->declare_parameter(
      source_name + ".type", rclcpp::ParameterValue("scan"));
  } else if (type == POINTCLOUD) {
    cd_->declare_parameter(
      source_name + ".type", rclcpp::ParameterValue("pointcloud"));

    cd_->declare_parameter(
      source_name + ".min_height", rclcpp::ParameterValue(0.1));
    cd_->declare_parameter(
      source_name + ".max_height", rclcpp::ParameterValue(1.0));
  } else if (type == RANGE) {
    cd_->declare_parameter(
      source_name + ".type", rclcpp::ParameterValue("range"));

    cd_->declare_parameter(
      source_name + ".obstacles_angle", rclcpp::ParameterValue(M_PI / 200));
  } else if (type == POLYGON_SOURCE) {
    cd_->declare_parameter(
      source_name + ".type", rclcpp::ParameterValue("polygon"));

    cd_->declare_parameter(
      source_name + ".sampling_distance", rclcpp::ParameterValue(0.1));
    cd_->declare_parameter(
      source_name + ".polygon_similarity_threshold", rclcpp::ParameterValue(2.0));
  } else if (type == COSTMAP) {
    cd_->declare_parameter(
      source_name + ".type", rclcpp::ParameterValue("costmap"));

    cd_->declare_parameter(
      source_name + ".cost_threshold", rclcpp::ParameterValue(253));
    cd_->declare_parameter(
      source_name + ".treat_unknown_as_obstacle", rclcpp::ParameterValue(true));
  } else {  // type == SOURCE_UNKNOWN
    cd_->declare_parameter(
      source_name + ".type", rclcpp::ParameterValue("unknown"));
  }

  cd_->declare_parameter(
    source_name + ".topic", rclcpp::ParameterValue(source_name));
}

void Tester::setVectors(
  const std::vector<std::string> & polygons,
  const std::vector<std::string> & sources)
{
  cd_->declare_parameter("polygons", rclcpp::ParameterValue(polygons));
  cd_->declare_parameter("observation_sources", rclcpp::ParameterValue(sources));
}

void Tester::sendTransforms(const rclcpp::Time & stamp)
{
  nav2::TransformManager::SharedPtr transform_manager =
    nav2::create_transform_manager(cd_, false);

  geometry_msgs::msg::TransformStamped transform;
  transform.transform.rotation.x = 0.0;
  transform.transform.rotation.y = 0.0;
  transform.transform.rotation.z = 0.0;
  transform.transform.rotation.w = 1.0;

  // Fill TF buffer ahead for future transform usage in CollisionDetector::process()
  const rclcpp::Duration ahead = 1000ms;
  for (rclcpp::Time t = stamp; t <= stamp + ahead; t += rclcpp::Duration(50ms)) {
    transform.header.stamp = t;

    // base_frame -> source_frame transform
    transform.header.frame_id = BASE_FRAME_ID;
    transform.child_frame_id = SOURCE_FRAME_ID;
    transform_manager->sendTransform(transform);

    // odom_frame -> base_frame transform
    transform.header.frame_id = ODOM_FRAME_ID;
    transform.child_frame_id = BASE_FRAME_ID;
    transform_manager->sendTransform(transform);
  }
}

void Tester::publishPolygonShape(const double size, const rclcpp::Time & stamp)
{
  std::unique_ptr<geometry_msgs::msg::PolygonStamped> msg =
    std::make_unique<geometry_msgs::msg::PolygonStamped>();

  msg->header.frame_id = BASE_FRAME_ID;
  msg->header.stamp = stamp;

  geometry_msgs::msg::Point32 p;
  p.x = size;
  p.y = size;
  msg->polygon.points.push_back(p);
  p.x = size;
  p.y = -size;
  msg->polygon.points.push_back(p);
  p.x = -size;
  p.y = -size;
  msg->polygon.points.push_back(p);
  p.x = -size;
  p.y = size;
  msg->polygon.points.push_back(p);

  polygon_shape_pub_->publish(std::move(msg));
}

void Tester::publishScan(const double dist, const rclcpp::Time & stamp)
{
  std::unique_ptr<sensor_msgs::msg::LaserScan> msg =
    std::make_unique<sensor_msgs::msg::LaserScan>();

  msg->header.frame_id = SOURCE_FRAME_ID;
  msg->header.stamp = stamp;

  msg->angle_min = 0.0;
  msg->angle_max = 2 * M_PI;
  msg->angle_increment = M_PI / 180;
  msg->time_increment = 0.0;
  msg->scan_time = 0.0;
  msg->range_min = 0.1;
  msg->range_max = dist + 1.0;
  std::vector<float> ranges(360, dist);
  msg->ranges = ranges;

  scan_pub_->publish(std::move(msg));
}

void Tester::publishPointCloud(const double dist, const rclcpp::Time & stamp)
{
  std::unique_ptr<sensor_msgs::msg::PointCloud2> msg =
    std::make_unique<sensor_msgs::msg::PointCloud2>();
  sensor_msgs::PointCloud2Modifier modifier(*msg);

  msg->header.frame_id = SOURCE_FRAME_ID;
  msg->header.stamp = stamp;

  modifier.setPointCloud2Fields(
    3, "x", 1, sensor_msgs::msg::PointField::FLOAT32,
    "y", 1, sensor_msgs::msg::PointField::FLOAT32,
    "z", 1, sensor_msgs::msg::PointField::FLOAT32);
  modifier.resize(2);

  sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");

  // Point 0: (dist, 0.01, 0.2)
  *iter_x = dist;
  *iter_y = 0.01;
  *iter_z = 0.2;
  ++iter_x; ++iter_y; ++iter_z;

  // Point 1: (dist, -0.01, 0.2)
  *iter_x = dist;
  *iter_y = -0.01;
  *iter_z = 0.2;

  pointcloud_pub_->publish(std::move(msg));
}

void Tester::publishRange(const double dist, const rclcpp::Time & stamp)
{
  std::unique_ptr<sensor_msgs::msg::Range> msg =
    std::make_unique<sensor_msgs::msg::Range>();

  msg->header.frame_id = SOURCE_FRAME_ID;
  msg->header.stamp = stamp;

  msg->radiation_type = 0;
  msg->field_of_view = M_PI / 10;
  msg->min_range = 0.1;
  msg->max_range = dist + 0.1;
  msg->range = dist;

  range_pub_->publish(std::move(msg));
}

void Tester::publishPolygon(const double dist, const rclcpp::Time & stamp)
{
  std::unique_ptr<geometry_msgs::msg::PolygonInstanceStamped> msg =
    std::make_unique<geometry_msgs::msg::PolygonInstanceStamped>();

  msg->header.frame_id = SOURCE_FRAME_ID;
  msg->header.stamp = stamp;

  geometry_msgs::msg::Point32 p;
  p.x = 1.0;
  p.y = dist;
  msg->polygon.polygon.points.push_back(p);
  p.x = -1.0;
  p.y = dist;
  msg->polygon.polygon.points.push_back(p);
  p.x = -1.0;
  p.y = dist + 1.0;
  msg->polygon.polygon.points.push_back(p);
  p.x = 1.0;
  p.y = dist + 1.0;
  msg->polygon.polygon.points.push_back(p);
  msg->polygon.id = 1u;

  polygon_source_pub_->publish(std::move(msg));
}

void Tester::publishCostmap(const double dist, const rclcpp::Time & stamp)
{
  std::unique_ptr<nav2_msgs::msg::Costmap> msg =
    std::make_unique<nav2_msgs::msg::Costmap>();

  // Costmap in odom frame (more typical for Nav2 costmaps)
  msg->header.frame_id = ODOM_FRAME_ID;
  msg->header.stamp = stamp;

  // Metadata: 20x20 grid, 0.1 m resolution
  msg->metadata.map_load_time = stamp;
  msg->metadata.update_time = stamp;
  msg->metadata.layer = "test_layer";
  msg->metadata.resolution = 0.1;
  msg->metadata.size_x = 20;
  msg->metadata.size_y = 20;

  // Choose origin so that cell (0,0) center is exactly at (0, dist)
  msg->metadata.origin.position.x = -0.05;       // 0.05 = 0.5 * resolution
  msg->metadata.origin.position.y = dist - 0.05;   // dist - 0.5 * resolution
  msg->metadata.origin.position.z = 0.0;
  msg->metadata.origin.orientation.w = 1.0;

  // Initialize all cells as free
  msg->data.assign(msg->metadata.size_x * msg->metadata.size_y, 0);

  // Put one lethal obstacle at cell (0,0)
  const int obstacle_x = 0;
  const int obstacle_y = 0;
  const int obstacle_idx = obstacle_y * msg->metadata.size_x + obstacle_x;
  msg->data[obstacle_idx] = nav2_costmap_2d::LETHAL_OBSTACLE;

  costmap_pub_->publish(std::move(msg));
}


bool Tester::waitData(
  const double expected_dist,
  const std::chrono::nanoseconds & timeout,
  const rclcpp::Time & stamp)
{
  rclcpp::Time start_time = cd_->now();
  while (rclcpp::ok() && cd_->now() - start_time <= rclcpp::Duration(timeout)) {
    if (cd_->correctDataReceived(expected_dist, stamp)) {
      return true;
    }
    executor_->spin_some();
    std::this_thread::sleep_for(10ms);
  }
  return false;
}


TEST_F(Tester, testIncorrectPolygonType)
{
  setCommonParameters();
  addPolygon("UnknownShape", POLYGON_UNKNOWN, 1.0, "none");
  addSource(SCAN_NAME, SCAN);
  setVectors({"UnknownShape"}, {SCAN_NAME});

  // Check that Collision Detector node can not be configured for this parameters set
  cd_->cant_configure();
}

TEST_F(Tester, testIncorrectActionType)
{
  setCommonParameters();
  addPolygon("DetectionRegion", POLYGON, 1.0, "approach");
  addSource(SCAN_NAME, SCAN);
  setVectors({"DetectionRegion"}, {SCAN_NAME});

  // Check that Collision Detector node can not be configured for this action type
  cd_->cant_configure();
}

TEST_F(Tester, testVelocityPolygonNotSupported)
{
  setCommonParameters();
  cd_->declare_parameter(
    "DetectionRegion.type", rclcpp::ParameterValue("velocity_polygon"));
  cd_->declare_parameter("DetectionRegion.action_type", rclcpp::ParameterValue("none"));
  addSource(SCAN_NAME, SCAN);
  setVectors({"DetectionRegion"}, {SCAN_NAME});

  // Detector has no velocity input: velocity_polygon must be rejected at configure
  cd_->cant_configure();
}

TEST_F(Tester, testIncorrectSourceType)
{
  setCommonParameters();
  addPolygon("DetectionRegion", POLYGON, 1.0, "none");
  addSource("UnknownSource", SOURCE_UNKNOWN);
  setVectors({"DetectionRegion"}, {"UnknownSource"});

  // Check that Collision Detector node can not be configured for this parameters set
  cd_->cant_configure();
}

TEST_F(Tester, testPolygonsNotSet)
{
  setCommonParameters();
  addPolygon("DetectionRegion", POLYGON, 1.0, "none");
  addSource(SCAN_NAME, SCAN);

  // Check that Collision Detector node can not be configured for this parameters set
  cd_->cant_configure();
}

TEST_F(Tester, testSourcesNotSet)
{
  setCommonParameters();
  addPolygon("DetectionRegion", POLYGON, 1.0, "none");
  addSource(SCAN_NAME, SCAN);
  cd_->declare_parameter(
    "polygons",
    rclcpp::ParameterValue(std::vector<std::string>{"DetectionRegion"}));

  // Check that Collision Detector node can not be configured for this parameters set
  cd_->cant_configure();
}

TEST_F(Tester, testSuccessfulConfigure)
{
  setCommonParameters();
  addPolygon("DetectionRegion", POLYGON, 1.0, "none");
  addSource(SCAN_NAME, SCAN);
  setVectors({"DetectionRegion"}, {SCAN_NAME});

  // Check that Collision Detector node can be configured successfully for this parameters set
  cd_->configure();
}

TEST_F(Tester, testProcessNonActive)
{
  rclcpp::Time curr_time = cd_->now();

  setCommonParameters();
  addPolygon("DetectionRegion", POLYGON, 1.0, "none");
  addSource(SCAN_NAME, SCAN);
  setVectors({"DetectionRegion"}, {SCAN_NAME});

  // Configure Collision Detector node, but not activate
  cd_->configure();

  // ... and check that the detector state was not published
  ASSERT_FALSE(waitState(300ms));

  // Stop Collision Detector node
  cd_->stop();
}

TEST_F(Tester, testProcessActive)
{
  rclcpp::Time curr_time = cd_->now();

  setCommonParameters();
  addPolygon("DetectionRegion", POLYGON, 1.0, "none");
  addSource(SCAN_NAME, SCAN);
  setVectors({"DetectionRegion"}, {SCAN_NAME});

  // Configure and activate Collision Detector node
  cd_->start();
  // ... and check that state is published
  ASSERT_TRUE(waitState(300ms));

  // Stop Collision Detector node
  cd_->stop();
}

TEST_F(Tester, testPolygonDetection)
{
  rclcpp::Time curr_time = cd_->now();

  // Set Collision Detector parameters.
  setCommonParameters();
  // Create polygon
  addPolygon("DetectionRegion", POLYGON, 2.0, "none");
  addSource(RANGE_NAME, RANGE);
  setVectors({"DetectionRegion"}, {RANGE_NAME});

  // Start Collision Detector node
  cd_->start();

  // Share TF
  sendTransforms(curr_time);

  // Obstacle is in DetectionRegion
  publishRange(1.5, curr_time);

  ASSERT_TRUE(waitData(1.5, 300ms, curr_time));
  ASSERT_TRUE(waitState(300ms));
  ASSERT_NE(state_msg_->detections.size(), 0u);
  ASSERT_EQ(state_msg_->detections[0], true);

  // Stop Collision Detector node
  cd_->stop();
}

TEST_F(Tester, testPolygonShapeNotSet)
{
  rclcpp::Time curr_time = cd_->now();

  // Dynamic polygon subscribed to a topic: no shape until the topic is published
  setCommonParameters();
  cd_->declare_parameter("DetectionRegion.type", rclcpp::ParameterValue("polygon"));
  cd_->declare_parameter(
    "DetectionRegion.polygon_sub_topic", rclcpp::ParameterValue(POLYGON_SHAPE_TOPIC));
  cd_->declare_parameter("DetectionRegion.action_type", rclcpp::ParameterValue("none"));
  cd_->declare_parameter("DetectionRegion.min_points", rclcpp::ParameterValue(MIN_POINTS));
  addSource(RANGE_NAME, RANGE);
  setVectors({"DetectionRegion"}, {RANGE_NAME});

  // Start Collision Detector node
  cd_->start();

  // Share TF
  sendTransforms(curr_time);

  // Obstacle is far away, but the polygon has no shape yet: reported as detected
  publishRange(3.0, curr_time);
  ASSERT_TRUE(waitData(3.0, 300ms, curr_time));
  ASSERT_TRUE(waitState(300ms));
  ASSERT_EQ(state_msg_->detections.size(), 1u);
  ASSERT_EQ(state_msg_->detections[0], true);

  // Once the shape (half-size 2.0, obstacle outside) arrives, detection clears
  publishPolygonShape(2.0, curr_time);
  rclcpp::Time start_time = cd_->now();
  bool cleared = false;
  while (rclcpp::ok() && cd_->now() - start_time <= 1s) {
    state_msg_ = nullptr;
    if (waitState(300ms) && state_msg_->detections[0] == false) {
      cleared = true;
      break;
    }
  }
  ASSERT_TRUE(cleared);

  // Stop Collision Detector node
  cd_->stop();
}

TEST_F(Tester, testCircleDetection)
{
  rclcpp::Time curr_time = cd_->now();

  // Set Collision Detector parameters.
  setCommonParameters();
  // Create Circle
  addPolygon("DetectionRegion", CIRCLE, 3.0, "none");
  addSource(RANGE_NAME, RANGE);
  setVectors({"DetectionRegion"}, {RANGE_NAME});

  // Start Collision Detector node
  cd_->start();

  // Share TF
  sendTransforms(curr_time);

  // Obstacle is in DetectionRegion
  publishRange(1.5, curr_time);

  ASSERT_TRUE(waitData(1.5, 300ms, curr_time));
  ASSERT_TRUE(waitState(300ms));
  ASSERT_NE(state_msg_->detections.size(), 0u);
  ASSERT_EQ(state_msg_->detections[0], true);

  // Stop Collision Detector node
  cd_->stop();
}

TEST_F(Tester, testScanDetection)
{
  rclcpp::Time curr_time = cd_->now();

  // Set Collision Detector parameters.
  setCommonParameters();
  // Create polygon
  addPolygon("DetectionRegion", CIRCLE, 3.0, "none");
  addSource(SCAN_NAME, SCAN);
  setVectors({"DetectionRegion"}, {SCAN_NAME});

  // Start Collision Detector node
  cd_->start();

  // Share TF
  sendTransforms(curr_time);

  // Obstacle is in DetectionRegion
  publishScan(1.5, curr_time);

  ASSERT_TRUE(waitData(1.5, 300ms, curr_time));
  ASSERT_TRUE(waitState(300ms));
  ASSERT_NE(state_msg_->detections.size(), 0u);
  ASSERT_EQ(state_msg_->detections[0], true);

  // Stop Collision Detector node
  cd_->stop();
}

TEST_F(Tester, testPointcloudDetection)
{
  rclcpp::Time curr_time = cd_->now();

  // Set Collision Detector parameters.
  setCommonParameters();
  // Create polygon
  addPolygon("DetectionRegion", CIRCLE, 3.0, "none");
  addSource(POINTCLOUD_NAME, POINTCLOUD);
  setVectors({"DetectionRegion"}, {POINTCLOUD_NAME});

  // Start Collision Detector node
  cd_->start();

  // Share TF
  sendTransforms(curr_time);

  // Obstacle is in DetectionRegion
  publishPointCloud(2.5, curr_time);

  ASSERT_TRUE(waitData(std::hypot(2.5, 0.01), 500ms, curr_time));
  ASSERT_TRUE(waitState(300ms));
  ASSERT_NE(state_msg_->detections.size(), 0u);
  ASSERT_EQ(state_msg_->detections[0], true);

  // Stop Collision Detector node
  cd_->stop();
}

TEST_F(Tester, testPolygonSourceDetection)
{
  rclcpp::Time curr_time = cd_->now();

  // Set Collision Detector parameters.
  setCommonParameters();
  // Create polygon
  addPolygon("DetectionRegion", CIRCLE, 3.0, "none");
  addSource(POLYGON_NAME, POLYGON_SOURCE);
  setVectors({"DetectionRegion"}, {POLYGON_NAME});

  // Start Collision Detector node
  cd_->start();

  // Share TF
  sendTransforms(curr_time);

  // Obstacle is in DetectionRegion
  publishPolygon(2.5, curr_time);

  ASSERT_TRUE(waitData(std::hypot(2.5, 1.0), 500ms, curr_time));
  ASSERT_TRUE(waitState(300ms));
  ASSERT_NE(state_msg_->detections.size(), 0u);
  ASSERT_EQ(state_msg_->detections[0], true);

  // Stop Collision Detector node
  cd_->stop();
}

TEST_F(Tester, testCostmapDetection)
{
  rclcpp::Time curr_time = cd_->now();

  // Set Collision Detector parameters.
  setCommonParameters();
  // Create polygon
  addPolygon("DetectionRegion", CIRCLE, 3.0, "none");
  addSource(COSTMAP_NAME, COSTMAP);
  setVectors({"DetectionRegion"}, {COSTMAP_NAME});

  // Start Collision Detector node
  cd_->start();

  // Share TF
  sendTransforms(curr_time);

  // Obstacle is in DetectionRegion
  publishCostmap(1.5, curr_time);

  ASSERT_TRUE(waitData(1.5, 500ms, curr_time));
  ASSERT_TRUE(waitState(300ms));
  ASSERT_NE(state_msg_->detections.size(), 0u);
  ASSERT_EQ(state_msg_->detections[0], true);

  // Stop Collision Detector node
  cd_->stop();
}

TEST_F(Tester, testCollisionPointsMarkers)
{
  rclcpp::Time curr_time = cd_->now();

  // Set Collision Monitor parameters.
  // Making two polygons: outer polygon for slowdown and inner for robot stop.
  setCommonParameters();
  addSource(SCAN_NAME, SCAN);
  setVectors({}, {SCAN_NAME});

  // Start Collision Monitor node
  cd_->start();

  // Share TF
  sendTransforms(curr_time);

  ASSERT_TRUE(waitCollisionPointsMarker(500ms));
  ASSERT_EQ(collision_points_marker_msg_->markers[0].points.size(), 0u);

  publishScan(0.5, curr_time);
  ASSERT_TRUE(waitData(0.5, 500ms, curr_time));
  ASSERT_TRUE(waitCollisionPointsMarker(500ms));
  ASSERT_NE(collision_points_marker_msg_->markers[0].points.size(), 0u);
  // Stop Collision Monitor node
  cd_->stop();
}

TEST_F(Tester, testTriggeringPointsMarkers)
{
  rclcpp::Time curr_time = cd_->now();

  // Detection polygon of half-size 1.0 around base_link, single scan source.
  setCommonParameters();
  addPolygon("DetectionRegion", POLYGON, 1.0, "none");
  addSource(SCAN_NAME, SCAN);
  setVectors({"DetectionRegion"}, {SCAN_NAME});

  cd_->start();
  sendTransforms(curr_time);

  // No obstacle: nothing detected, marker array contains only the DELETEALL clear marker.
  ASSERT_TRUE(waitTriggeringPoints(500ms));
  ASSERT_EQ(triggering_points_msg_->markers.size(), 1u);
  EXPECT_EQ(
    triggering_points_msg_->markers[0].action,
    visualization_msgs::msg::Marker::DELETEALL);

  // Obstacle inside the detection polygon: marker array must contain the
  // clear marker plus one POINTS marker for the Scan source.
  publishScan(0.5, curr_time);
  ASSERT_TRUE(waitData(0.5, 500ms, curr_time));
  ASSERT_TRUE(waitTriggeringPoints(500ms));
  ASSERT_TRUE(waitState(500ms));
  ASSERT_NE(state_msg_->detections.size(), 0u);
  ASSERT_EQ(state_msg_->detections[0], true);

  ASSERT_EQ(triggering_points_msg_->markers.size(), 2u);
  EXPECT_EQ(
    triggering_points_msg_->markers[0].action,
    visualization_msgs::msg::Marker::DELETEALL);

  const auto & points_marker = triggering_points_msg_->markers[1];
  EXPECT_EQ(points_marker.type, visualization_msgs::msg::Marker::POINTS);
  EXPECT_EQ(points_marker.action, visualization_msgs::msg::Marker::ADD);
  EXPECT_EQ(points_marker.ns, std::string("DetectionRegion/") + SCAN_NAME);
  EXPECT_EQ(points_marker.header.frame_id, BASE_FRAME_ID);
  EXPECT_TRUE(points_marker.frame_locked);
  EXPECT_FLOAT_EQ(points_marker.color.r, 1.0f);
  EXPECT_FLOAT_EQ(points_marker.color.g, 0.0f);
  EXPECT_FLOAT_EQ(points_marker.color.b, 0.0f);
  EXPECT_FLOAT_EQ(points_marker.color.a, 1.0f);

  ASSERT_FALSE(points_marker.points.empty());
  for (const auto & p : points_marker.points) {
    EXPECT_LE(std::abs(p.x), 1.0 + EPSILON);
    EXPECT_LE(std::abs(p.y), 1.0 + EPSILON);
  }

  cd_->stop();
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
