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

#include "nav2_ros_common/transform_manager.hpp"

#include "nav2_collision_monitor/types.hpp"
#include "nav2_collision_monitor/scan.hpp"
#include "nav2_collision_monitor/pointcloud.hpp"
#include "nav2_collision_monitor/range.hpp"
#include "nav2_collision_monitor/polygon_source.hpp"
#include "nav2_collision_monitor/costmap.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_costmap_2d/cost_values.hpp"

using namespace std::chrono_literals;

static constexpr double EPSILON = std::numeric_limits<float>::epsilon();

static const char BASE_FRAME_ID[]{"base_link"};
static const char SOURCE_FRAME_ID[]{"base_source"};
static const char GLOBAL_FRAME_ID[]{"odom"};
static const char SCAN_NAME[]{"LaserScan"};
static const char SCAN_TOPIC[]{"scan"};
static const char POINTCLOUD_NAME[]{"PointCloud"};
static const char POINTCLOUD_TOPIC[]{"pointcloud"};
static const char RANGE_NAME[]{"Range"};
static const char RANGE_TOPIC[]{"range"};
static const char POLYGON_NAME[]{"Polygon"};
static const char POLYGON_TOPIC[]{"polygon"};
static const char COSTMAP_NAME[]{"Costmap"};
static const char COSTMAP_TOPIC[]{"costmap"};
static const char INVALID_FRAME_ID[]{"invalid_frame"};
static const double TRANSFORM_TOLERANCE{0.0};
static const rclcpp::Duration DATA_TIMEOUT{rclcpp::Duration::from_seconds(5.0)};

class TestNode : public nav2::LifecycleNode
{
public:
  TestNode()
  : nav2::LifecycleNode("test_node")
  {
  }

  ~TestNode()
  {
    scan_pub_.reset();
    pointcloud_pub_.reset();
    range_pub_.reset();
    polygon_pub_.reset();
    costmap_pub_.reset();
  }

  void publishScan(const rclcpp::Time & stamp, const double range)
  {
    scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
      SCAN_TOPIC, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
    scan_pub_->on_activate();

    std::unique_ptr<sensor_msgs::msg::LaserScan> msg =
      std::make_unique<sensor_msgs::msg::LaserScan>();

    msg->header.frame_id = SOURCE_FRAME_ID;
    msg->header.stamp = stamp;

    msg->angle_min = 0.0;
    msg->angle_max = 2 * M_PI;
    msg->angle_increment = M_PI / 2;
    msg->time_increment = 0.0;
    msg->scan_time = 0.0;
    msg->range_min = 0.1;
    msg->range_max = 1.1;
    std::vector<float> ranges(4, range);
    msg->ranges = ranges;

    scan_pub_->publish(std::move(msg));
  }

  void publishPointCloud(const rclcpp::Time & stamp)
  {
    pointcloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      POINTCLOUD_TOPIC, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
    pointcloud_pub_->on_activate();

    std::unique_ptr<sensor_msgs::msg::PointCloud2> msg =
      std::make_unique<sensor_msgs::msg::PointCloud2>();
    sensor_msgs::PointCloud2Modifier modifier(*msg);

    msg->header.frame_id = SOURCE_FRAME_ID;
    msg->header.stamp = stamp;

    modifier.setPointCloud2Fields(
      3, "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(3);

    sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");

    // Point 0: (0.5, 0.5, 0.2)
    *iter_x = 0.5;
    *iter_y = 0.5;
    *iter_z = 0.2;
    ++iter_x; ++iter_y; ++iter_z;

    // Point 1: (-0.5, -0.5, 0.3)
    *iter_x = -0.5;
    *iter_y = -0.5;
    *iter_z = 0.3;
    ++iter_x; ++iter_y; ++iter_z;

    // Point 2: (1.0, 1.0, 10.0)
    *iter_x = 1.0;
    *iter_y = 1.0;
    *iter_z = 10.0;

    pointcloud_pub_->publish(std::move(msg));
  }

  void publishPointCloudForMinRange(const rclcpp::Time & stamp)
  {
    pointcloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      POINTCLOUD_TOPIC, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
    pointcloud_pub_->on_activate();

    std::unique_ptr<sensor_msgs::msg::PointCloud2> msg =
      std::make_unique<sensor_msgs::msg::PointCloud2>();
    sensor_msgs::PointCloud2Modifier modifier(*msg);

    msg->header.frame_id = SOURCE_FRAME_ID;
    msg->header.stamp = stamp;

    modifier.setPointCloud2Fields(
      3, "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(4);

    sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");

    // Point 0: Very close to origin (0.05, 0.0, 0.15) - range ≈ 0.158,
    // should be filtered
    *iter_x = 0.05;
    *iter_y = 0.0;
    *iter_z = 0.15;
    ++iter_x; ++iter_y; ++iter_z;

    // Point 1: Close to origin (0.15, 0.0, 0.15) - range ≈ 0.212,
    // should pass with min_range=0.16
    *iter_x = 0.15;
    *iter_y = 0.0;
    *iter_z = 0.15;
    ++iter_x; ++iter_y; ++iter_z;

    // Point 2: At min_range threshold (0.2, 0.0, 0.15) - range ≈ 0.25,
    // should pass with min_range=0.16
    *iter_x = 0.2;
    *iter_y = 0.0;
    *iter_z = 0.15;
    ++iter_x; ++iter_y; ++iter_z;

    // Point 3: Beyond min_range (0.5, 0.0, 0.15) - range ≈ 0.522,
    // should pass
    *iter_x = 0.5;
    *iter_y = 0.0;
    *iter_z = 0.15;

    pointcloud_pub_->publish(std::move(msg));
  }

  void publishRange(const rclcpp::Time & stamp, const double range)
  {
    range_pub_ = this->create_publisher<sensor_msgs::msg::Range>(
      RANGE_TOPIC, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
    range_pub_->on_activate();

    std::unique_ptr<sensor_msgs::msg::Range> msg =
      std::make_unique<sensor_msgs::msg::Range>();

    msg->header.frame_id = SOURCE_FRAME_ID;
    msg->header.stamp = stamp;

    msg->radiation_type = 0;
    msg->field_of_view = M_PI / 10;
    msg->min_range = 0.1;
    msg->max_range = 1.1;
    msg->range = range;

    range_pub_->publish(std::move(msg));
  }

  void publishPolygon(const rclcpp::Time & stamp)
  {
    polygon_pub_ = this->create_publisher<geometry_msgs::msg::PolygonInstanceStamped>(
      POLYGON_TOPIC, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
    polygon_pub_->on_activate();

    std::unique_ptr<geometry_msgs::msg::PolygonInstanceStamped> msg =
      std::make_unique<geometry_msgs::msg::PolygonInstanceStamped>();

    msg->header.frame_id = SOURCE_FRAME_ID;
    msg->header.stamp = stamp;

    geometry_msgs::msg::Point32 point;
    point.x = 1.0;
    point.y = -1.0;
    point.z = 0.0;
    msg->polygon.polygon.points.push_back(point);
    point.x = 1.0;
    point.y = 1.0;
    point.z = 0.0;
    msg->polygon.polygon.points.push_back(point);
    point.x = -1.0;
    point.y = 1.0;
    point.z = 0.0;
    msg->polygon.polygon.points.push_back(point);
    point.x = -1.0;
    point.y = -1.0;
    point.z = 0.0;
    msg->polygon.polygon.points.push_back(point);
    msg->polygon.id = 1u;
    polygon_pub_->publish(std::move(msg));
  }

  void publishCostmap(const rclcpp::Time & stamp, const std::string & frame_id)
  {
    costmap_pub_ = this->create_publisher<nav2_msgs::msg::Costmap>(
      COSTMAP_TOPIC, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
    costmap_pub_->on_activate();

    std::unique_ptr<nav2_msgs::msg::Costmap> msg =
      std::make_unique<nav2_msgs::msg::Costmap>();

    msg->header.frame_id = frame_id;
    msg->header.stamp = stamp;

    // Set up metadata for a 10x10 costmap
    msg->metadata.map_load_time = stamp;
    msg->metadata.update_time = stamp;
    msg->metadata.layer = "test_layer";
    msg->metadata.resolution = 0.1;  // 10cm resolution
    msg->metadata.size_x = 10;
    msg->metadata.size_y = 10;
    msg->metadata.origin.position.x = 0.0;
    msg->metadata.origin.position.y = 0.0;
    msg->metadata.origin.position.z = 0.0;
    msg->metadata.origin.orientation.w = 1.0;

    // Create a costmap with some obstacles (lethal cost = 254)
    // Set center cells as obstacles
    msg->data.resize(100, 0);  // 10x10 = 100 cells
    // Set some cells to lethal cost (254)
    msg->data[44] = nav2_costmap_2d::LETHAL_OBSTACLE;  // Center-ish cell
    msg->data[45] = nav2_costmap_2d::LETHAL_OBSTACLE;
    msg->data[54] = nav2_costmap_2d::LETHAL_OBSTACLE;
    msg->data[55] = nav2_costmap_2d::LETHAL_OBSTACLE;

    costmap_pub_->publish(std::move(msg));
  }

private:
  nav2::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  nav2::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_pub_;
  nav2::Publisher<sensor_msgs::msg::Range>::SharedPtr range_pub_;
  nav2::Publisher<geometry_msgs::msg::PolygonInstanceStamped>::SharedPtr
    polygon_pub_;
  nav2::Publisher<nav2_msgs::msg::Costmap>::SharedPtr costmap_pub_;
};  // TestNode

class ScanWrapper : public nav2_collision_monitor::Scan
{
public:
  ScanWrapper(
    const nav2::LifecycleNode::WeakPtr & node,
    const std::string & source_name,
    const nav2::TransformManager::SharedPtr transform_manager,
    const std::string & base_frame_id,
    const std::string & global_frame_id,
    double transform_tolerance,
    const rclcpp::Duration & data_timeout,
    const bool base_shift_correction)
  : nav2_collision_monitor::Scan(
      node, source_name, transform_manager, base_frame_id, global_frame_id,
      transform_tolerance, data_timeout, base_shift_correction)
  {}

  using nav2_collision_monitor::Scan::dataCallback;

  // Inject two perpendicular beams without relying on subscription timing.
  void setFeatureScan(const rclcpp::Time & stamp, float range = 1.0f)
  {
    auto msg = std::make_shared<sensor_msgs::msg::LaserScan>();
    msg->header.frame_id = SOURCE_FRAME_ID;
    msg->header.stamp = stamp;
    msg->angle_increment = M_PI / 2;
    msg->angle_max = M_PI / 2;
    msg->range_min = 0.1;
    msg->range_max = 1.1;
    msg->ranges = {range, 1.0f};
    dataCallback(msg);
  }

  bool dataReceived() const
  {
    return data_ != nullptr;
  }
};  // ScanWrapper

class PointCloudWrapper : public nav2_collision_monitor::PointCloud
{
public:
  PointCloudWrapper(
    const nav2::LifecycleNode::WeakPtr & node,
    const std::string & source_name,
    const nav2::TransformManager::SharedPtr transform_manager,
    const std::string & base_frame_id,
    const std::string & global_frame_id,
    double transform_tolerance,
    const rclcpp::Duration & data_timeout,
    const bool base_shift_correction)
  : nav2_collision_monitor::PointCloud(
      node, source_name, transform_manager, base_frame_id, global_frame_id,
      transform_tolerance, data_timeout, base_shift_correction)
  {}

  bool dataReceived() const
  {
    return data_ != nullptr;
  }
};  // PointCloudWrapper

class RangeWrapper : public nav2_collision_monitor::Range
{
public:
  RangeWrapper(
    const nav2::LifecycleNode::WeakPtr & node,
    const std::string & source_name,
    const nav2::TransformManager::SharedPtr transform_manager,
    const std::string & base_frame_id,
    const std::string & global_frame_id,
    double transform_tolerance,
    const rclcpp::Duration & data_timeout,
    const bool base_shift_correction)
  : nav2_collision_monitor::Range(
      node, source_name, transform_manager, base_frame_id, global_frame_id,
      transform_tolerance, data_timeout, base_shift_correction)
  {}

  bool dataReceived() const
  {
    return data_ != nullptr;
  }

  void setData(sensor_msgs::msg::Range::ConstSharedPtr msg)
  {
    data_ = msg;
  }

  void setObstaclesAngle(const double obstacles_angle)
  {
    obstacles_angle_ = obstacles_angle;
  }

  void processData(sensor_msgs::msg::Range::ConstSharedPtr msg)
  {
    dataCallback(msg);
  }
};  // RangeWrapper

class PolygonWrapper : public nav2_collision_monitor::PolygonSource
{
public:
  PolygonWrapper(
    const nav2::LifecycleNode::WeakPtr & node,
    const std::string & source_name,
    const nav2::TransformManager::SharedPtr transform_manager,
    const std::string & base_frame_id,
    const std::string & global_frame_id,
    double transform_tolerance,
    const rclcpp::Duration & data_timeout,
    const bool base_shift_correction)
  : nav2_collision_monitor::PolygonSource(
      node, source_name, transform_manager, base_frame_id, global_frame_id,
      transform_tolerance, data_timeout, base_shift_correction)
  {}

  bool dataReceived() const
  {
    return data_.size() > 0;
  }

  using nav2_collision_monitor::PolygonSource::dataCallback;
};  // PolygonWrapper

class CostmapWrapper : public nav2_collision_monitor::CostmapSource
{
public:
  CostmapWrapper(
    const nav2::LifecycleNode::WeakPtr & node,
    const std::string & source_name,
    const nav2::TransformManager::SharedPtr transform_manager,
    const std::string & base_frame_id,
    const std::string & global_frame_id,
    double transform_tolerance,
    const rclcpp::Duration & data_timeout,
    const bool base_shift_correction)
  : nav2_collision_monitor::CostmapSource(
      node, source_name, transform_manager, base_frame_id, global_frame_id,
      transform_tolerance, data_timeout, base_shift_correction)
  {}

  bool dataReceived() const
  {
    return hasData();
  }

  using nav2_collision_monitor::CostmapSource::dataCallback;
};  // CostmapWrapper

class Tester : public ::testing::Test
{
public:
  Tester();
  ~Tester();
  nav2::TransformManager::SharedPtr transform_manager_;

protected:
  // Data sources creation routine
  bool configureScan(bool base_shift_correction = true);
  void createSources(const bool base_shift_correction = true);

  // Populate TF chains synchronously without a listener thread
  void setTransforms(const rclcpp::Time & stamp, double base_x = 0.0);

  // Data sources working routines
  bool waitScan(const std::chrono::nanoseconds & timeout);
  bool waitPointCloud(const std::chrono::nanoseconds & timeout);
  bool waitRange(const std::chrono::nanoseconds & timeout);
  bool waitPolygon(const std::chrono::nanoseconds & timeout);
  bool waitCostmap(const std::chrono::nanoseconds & timeout);
  void checkScan(const std::vector<nav2_collision_monitor::Point> & data);
  void checkPointCloud(const std::vector<nav2_collision_monitor::Point> & data);
  void checkRange(const std::vector<nav2_collision_monitor::Point> & data);
  void checkPolygon(const std::vector<nav2_collision_monitor::Point> & data);

  std::shared_ptr<TestNode> test_node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  std::shared_ptr<ScanWrapper> scan_;
  std::shared_ptr<PointCloudWrapper> pointcloud_;
  std::shared_ptr<RangeWrapper> range_;
  std::shared_ptr<PolygonWrapper> polygon_;
  std::shared_ptr<CostmapWrapper> costmap_;
};  // Tester

Tester::Tester()
{
  test_node_ = std::make_shared<TestNode>();
  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(test_node_->get_node_base_interface());

  transform_manager_ = nav2::create_transform_manager(test_node_, false, false);
}

Tester::~Tester()
{
  scan_.reset();
  pointcloud_.reset();
  range_.reset();
  polygon_.reset();
  costmap_.reset();

  test_node_.reset();

  transform_manager_.reset();
}

bool Tester::configureScan(bool base_shift_correction)
{
  // Create Scan object
  test_node_->declare_parameter(
    std::string(SCAN_NAME) + ".topic", rclcpp::ParameterValue(SCAN_TOPIC));

  scan_ = std::make_shared<ScanWrapper>(
    test_node_, SCAN_NAME, transform_manager_,
    BASE_FRAME_ID, GLOBAL_FRAME_ID,
    TRANSFORM_TOLERANCE, DATA_TIMEOUT, base_shift_correction);
  return scan_->configure();
}

void Tester::createSources(const bool base_shift_correction)
{
  ASSERT_TRUE(configureScan(base_shift_correction));

  // Create PointCloud object
  test_node_->declare_parameter(
    std::string(POINTCLOUD_NAME) + ".topic", rclcpp::ParameterValue(POINTCLOUD_TOPIC));
  test_node_->declare_parameter(
    std::string(POINTCLOUD_NAME) + ".min_height", rclcpp::ParameterValue(0.1));
  test_node_->declare_parameter(
    std::string(POINTCLOUD_NAME) + ".max_height", rclcpp::ParameterValue(1.0));

  pointcloud_ = std::make_shared<PointCloudWrapper>(
    test_node_, POINTCLOUD_NAME, transform_manager_,
    BASE_FRAME_ID, GLOBAL_FRAME_ID,
    TRANSFORM_TOLERANCE, DATA_TIMEOUT, base_shift_correction);
  pointcloud_->configure();

  // Create Range object
  test_node_->declare_parameter(
    std::string(RANGE_NAME) + ".topic", rclcpp::ParameterValue(RANGE_TOPIC));

  test_node_->declare_parameter(
    std::string(RANGE_NAME) + ".obstacles_angle", rclcpp::ParameterValue(M_PI / 199));

  range_ = std::make_shared<RangeWrapper>(
    test_node_, RANGE_NAME, transform_manager_,
    BASE_FRAME_ID, GLOBAL_FRAME_ID,
    TRANSFORM_TOLERANCE, DATA_TIMEOUT, base_shift_correction);
  range_->configure();

  // Create Polygon object
  test_node_->declare_parameter(
    std::string(POLYGON_NAME) + ".topic", rclcpp::ParameterValue(POLYGON_TOPIC));

  test_node_->declare_parameter(
    std::string(POLYGON_NAME) + ".sampling_distance", rclcpp::ParameterValue(0.1));

  polygon_ = std::make_shared<PolygonWrapper>(
    test_node_, POLYGON_NAME, transform_manager_,
    BASE_FRAME_ID, GLOBAL_FRAME_ID,
    TRANSFORM_TOLERANCE, DATA_TIMEOUT, base_shift_correction);
  polygon_->configure();

  // Create Costmap object
  test_node_->declare_parameter(
    std::string(COSTMAP_NAME) + ".topic", rclcpp::ParameterValue(COSTMAP_TOPIC));
  test_node_->declare_parameter(
    std::string(COSTMAP_NAME) + ".cost_threshold", rclcpp::ParameterValue(253));
  test_node_->declare_parameter(
    std::string(COSTMAP_NAME) + ".treat_unknown_as_obstacle", rclcpp::ParameterValue(true));

  costmap_ = std::make_shared<CostmapWrapper>(
    test_node_, COSTMAP_NAME, transform_manager_,
    BASE_FRAME_ID, GLOBAL_FRAME_ID,
    TRANSFORM_TOLERANCE, DATA_TIMEOUT, base_shift_correction);
  costmap_->configure();
}

void Tester::setTransforms(const rclcpp::Time & stamp, double base_x)
{
  geometry_msgs::msg::TransformStamped transform;

  // base_frame -> source_frame transform
  transform.header.frame_id = BASE_FRAME_ID;
  transform.child_frame_id = SOURCE_FRAME_ID;

  transform.header.stamp = stamp;
  transform.transform.translation.x = 0.1;
  transform.transform.translation.y = 0.1;
  transform.transform.translation.z = 0.0;
  transform.transform.rotation.x = 0.0;
  transform.transform.rotation.y = 0.0;
  transform.transform.rotation.z = 0.0;
  transform.transform.rotation.w = 1.0;

  ASSERT_TRUE(transform_manager_->getRawBuffer()->setTransform(transform, "test"));

  // global_frame -> base_frame transform
  transform.header.frame_id = GLOBAL_FRAME_ID;
  transform.child_frame_id = BASE_FRAME_ID;

  transform.transform.translation.x = base_x;
  transform.transform.translation.y = 0.0;

  ASSERT_TRUE(transform_manager_->getRawBuffer()->setTransform(transform, "test"));
}

bool Tester::waitScan(const std::chrono::nanoseconds & timeout)
{
  const auto start_time = std::chrono::steady_clock::now();
  while (rclcpp::ok() && std::chrono::steady_clock::now() - start_time <= timeout) {
    if (scan_->dataReceived()) {
      return true;
    }
    executor_->spin_some();
    std::this_thread::sleep_for(10ms);
  }
  return false;
}

bool Tester::waitPointCloud(const std::chrono::nanoseconds & timeout)
{
  const auto start_time = std::chrono::steady_clock::now();
  while (rclcpp::ok() && std::chrono::steady_clock::now() - start_time <= timeout) {
    if (pointcloud_->dataReceived()) {
      return true;
    }
    executor_->spin_some();
    std::this_thread::sleep_for(10ms);
  }
  return false;
}

bool Tester::waitRange(const std::chrono::nanoseconds & timeout)
{
  const auto start_time = std::chrono::steady_clock::now();
  while (rclcpp::ok() && std::chrono::steady_clock::now() - start_time <= timeout) {
    if (range_->dataReceived()) {
      return true;
    }
    executor_->spin_some();
    std::this_thread::sleep_for(10ms);
  }
  return false;
}

bool Tester::waitPolygon(const std::chrono::nanoseconds & timeout)
{
  const auto start_time = std::chrono::steady_clock::now();
  while (rclcpp::ok() && std::chrono::steady_clock::now() - start_time <= timeout) {
    if (polygon_->dataReceived()) {
      return true;
    }
    executor_->spin_some();
    std::this_thread::sleep_for(10ms);
  }
  return false;
}

bool Tester::waitCostmap(const std::chrono::nanoseconds & timeout)
{
  const auto start_time = std::chrono::steady_clock::now();
  while (rclcpp::ok() && std::chrono::steady_clock::now() - start_time <= timeout) {
    if (costmap_->dataReceived()) {
      return true;
    }
    executor_->spin_some();
    std::this_thread::sleep_for(10ms);
  }
  return false;
}

void Tester::checkScan(const std::vector<nav2_collision_monitor::Point> & data)
{
  ASSERT_EQ(data.size(), 4u);

  // Point 0: (1.0 + 0.1, 0.0 + 0.1)
  EXPECT_NEAR(data[0].x, 1.1, EPSILON);
  EXPECT_NEAR(data[0].y, 0.1, EPSILON);

  // Point 1: (0.0 + 0.1, 1.0 + 0.1)
  EXPECT_NEAR(data[1].x, 0.1, EPSILON);
  EXPECT_NEAR(data[1].y, 1.1, EPSILON);

  // Point 2: (-1.0 + 0.1, 0.0 + 0.1)
  EXPECT_NEAR(data[2].x, -0.9, EPSILON);
  EXPECT_NEAR(data[2].y, 0.1, EPSILON);

  // Point 3: (0.0 + 0.1, -1.0 + 0.1)
  EXPECT_NEAR(data[3].x, 0.1, EPSILON);
  EXPECT_NEAR(data[3].y, -0.9, EPSILON);
}

void Tester::checkPointCloud(const std::vector<nav2_collision_monitor::Point> & data)
{
  ASSERT_EQ(data.size(), 2u);

  // Point 0: (0.5 + 0.1, 0.5 + 0.1)
  EXPECT_NEAR(data[0].x, 0.6, EPSILON);
  EXPECT_NEAR(data[0].y, 0.6, EPSILON);

  // Point 1: (-0.5 + 0.1, -0.5 + 0.1)
  EXPECT_NEAR(data[1].x, -0.4, EPSILON);
  EXPECT_NEAR(data[1].y, -0.4, EPSILON);

  // Point 2 should be out of scope by height
}

void Tester::checkRange(const std::vector<nav2_collision_monitor::Point> & data)
{
  ASSERT_EQ(data.size(), 21u);

  const double angle_increment = M_PI / 199;
  double angle = -M_PI / (10 * 2);
  int i;
  for (i = 0; i < 199 / 10 + 1; i++) {
    ASSERT_NEAR(data[i].x, 1.0 * std::cos(angle) + 0.1, EPSILON);
    ASSERT_NEAR(data[i].y, 1.0 * std::sin(angle) + 0.1, EPSILON);
    angle += angle_increment;
  }
  // Check for the latest FoW/2 point
  angle = M_PI / (10 * 2);
  ASSERT_NEAR(data[i].x, 1.0 * std::cos(angle) + 0.1, EPSILON);
  ASSERT_NEAR(data[i].y, 1.0 * std::sin(angle) + 0.1, EPSILON);
}

void Tester::checkPolygon(const std::vector<nav2_collision_monitor::Point> & data)
{
  ASSERT_EQ(data.size(), 84u);
}

TEST_F(Tester, loadSurveyFromFile)
{
  const auto prefix = std::string(SCAN_NAME) + ".static_features.";
  test_node_->declare_parameter(prefix + "file", std::string(TEST_FEATURE_FILE));
  EXPECT_TRUE(configureScan());
}

TEST_F(Tester, rejectMissingSurvey)
{
  const auto prefix = std::string(SCAN_NAME) + ".static_features.";
  test_node_->declare_parameter(prefix + "file", std::string(TEST_FEATURE_FILE) + ".missing");
  EXPECT_FALSE(configureScan());
}

TEST_F(Tester, rejectWrongSurveyFrame)
{
  const auto prefix = std::string(SCAN_NAME) + ".static_features.";
  test_node_->declare_parameter(prefix + "file", std::string(TEST_FEATURE_FILE));
  test_node_->declare_parameter(prefix + "frame_id", std::string("other_map"));
  EXPECT_FALSE(configureScan());
}

TEST_F(Tester, rejectConflictingSurvey)
{
  const auto prefix = std::string(SCAN_NAME) + ".static_features.";
  test_node_->declare_parameter(prefix + "file", std::string(TEST_FEATURE_FILE));
  test_node_->declare_parameter(prefix + "segments", std::vector<double>{0.1, 0.1, 1.0, 1.0});
  EXPECT_FALSE(configureScan());
}

TEST_F(Tester, rejectSurveyInRobotBaseFrame)
{
  const auto prefix = std::string(SCAN_NAME) + ".static_features.";
  test_node_->declare_parameter(prefix + "frame_id", std::string(BASE_FRAME_ID));
  test_node_->declare_parameter(prefix + "poles", std::vector<double>{4.0, 0.72, 0.1});
  EXPECT_FALSE(configureScan());
}

TEST_F(Tester, malformedScanClearsConfirmationAndKeepsCachedReturns)
{
  const auto prefix = std::string(SCAN_NAME) + ".static_features.";
  test_node_->declare_parameter(prefix + "frame_id", std::string(GLOBAL_FRAME_ID));
  test_node_->declare_parameter(prefix + "segments", std::vector<double>{1.1, 0.01, 1.1, 1.0});
  test_node_->declare_parameter(prefix + "confirmation_time", 0.05);
  ASSERT_TRUE(configureScan());

  const auto start = test_node_->now();
  for (int i = 0; i < 4; ++i) {
    const auto stamp = start + rclcpp::Duration(100ms * i);
    setTransforms(stamp);
    scan_->setFeatureScan(stamp);
    std::vector<nav2_collision_monitor::Point> data;
    ASSERT_TRUE(scan_->getData(stamp, data));
    ASSERT_EQ(data.size(), 2u);
    EXPECT_EQ(data[0].confirmed_static, i == 1 || i == 3);
    if (i == 1) {
      // An empty scan must break the track even though the next scan is within max_gap.
      scan_->dataCallback(std::make_shared<sensor_msgs::msg::LaserScan>());
      data.clear();
      ASSERT_TRUE(scan_->getData(stamp, data));
      ASSERT_EQ(data.size(), 2u);
      EXPECT_FALSE(data[0].confirmed_static);
    }
  }
}

TEST_F(Tester, staticFeatureWhileBaseMoves)
{
  const auto prefix = std::string(SCAN_NAME) + ".static_features.";
  test_node_->declare_parameter(prefix + "frame_id", std::string(GLOBAL_FRAME_ID));
  test_node_->declare_parameter(prefix + "segments", std::vector<double>{1.1, 0.01, 1.1, 1.0});
  test_node_->declare_parameter(prefix + "confirmation_time", 0.1);
  createSources();
  const auto start = test_node_->now();
  for (int i = 0; i < 3; ++i) {
    const auto stamp = start + rclcpp::Duration::from_seconds(0.1 * i);
    setTransforms(stamp, 0.1 * i);
    // The first beam hits the same wall twice, then a closer object.
    scan_->setFeatureScan(stamp, i == 0 ? 1.0f : (i == 1 ? 0.9f : 0.6f));
    std::vector<nav2_collision_monitor::Point> data;
    ASSERT_TRUE(scan_->getData(stamp, data));
    ASSERT_EQ(data.size(), 2u);
    EXPECT_EQ(data[0].confirmed_static, i == 1);
    EXPECT_FALSE(data[1].confirmed_static);
  }
}

TEST_F(Tester, pausingScanSourceClearsPoleAndSegmentConfirmation)
{
  const auto prefix = std::string(SCAN_NAME) + ".static_features.";
  test_node_->declare_parameter(prefix + "frame_id", std::string(GLOBAL_FRAME_ID));
  test_node_->declare_parameter(prefix + "poles", std::vector<double>{1.2, 0.1, 0.1});
  test_node_->declare_parameter(prefix + "segments", std::vector<double>{0.01, 1.1, 1.0, 1.1});
  test_node_->declare_parameter(prefix + "pole_acquire_distance", 1.0);
  test_node_->declare_parameter(prefix + "pole_min_scans", 2);
  test_node_->declare_parameter(prefix + "confirmation_time", 0.05);
  createSources();
  nav2_collision_monitor::Source & source = *scan_;
  source.activate();
  const auto start = test_node_->now();
  for (int i = 0; i < 5; ++i) {
    if (i == 2) {
      // Reactivate within max_gap, without a cleanup or a change of geometry.
      source.deactivate();
      source.activate();
    } else if (i == 4) {
      const auto enabled = std::string(SCAN_NAME) + ".enabled";
      ASSERT_TRUE(test_node_->set_parameter(rclcpp::Parameter(enabled, false)).successful);
      ASSERT_FALSE(source.getEnabled());
      ASSERT_TRUE(test_node_->set_parameter(rclcpp::Parameter(enabled, true)).successful);
      ASSERT_TRUE(source.getEnabled());
    }
    if (i == 2 || i == 4) {
      // A new command may arrive before the first new scan after the pause.
      const auto previous = start + rclcpp::Duration(100ms * (i - 1));
      scan_->setFeatureScan(previous);
      std::vector<nav2_collision_monitor::Point> cached;
      ASSERT_TRUE(source.getData(previous, cached));
      ASSERT_EQ(cached.size(), 2u);
      EXPECT_FALSE(cached[0].confirmed_static);
      EXPECT_FALSE(cached[1].confirmed_static);
    }
    const auto stamp = start + rclcpp::Duration(100ms * i);
    setTransforms(stamp);
    scan_->setFeatureScan(stamp);
    std::vector<nav2_collision_monitor::Point> data;
    ASSERT_TRUE(source.getData(stamp, data));
    ASSERT_EQ(data.size(), 2u);
    EXPECT_EQ(data[0].confirmed_static, i == 1 || i == 3);
    EXPECT_EQ(data[1].confirmed_static, i == 1 || i == 3);
  }
  source.deactivate();
}

TEST_F(Tester, missingFeatureTransformPreservesReturnsAndClearsConfirmation)
{
  const auto prefix = std::string(SCAN_NAME) + ".static_features.";
  test_node_->declare_parameter(prefix + "frame_id", std::string("survey"));
  test_node_->declare_parameter(prefix + "poles", std::vector<double>{1.2, 0.1, 0.1});
  test_node_->declare_parameter(prefix + "pole_acquire_distance", 1.0);
  test_node_->declare_parameter(prefix + "pole_min_scans", 2);
  test_node_->declare_parameter(prefix + "confirmation_time", 0.05);
  createSources();
  const auto start = test_node_->now();
  for (int i = 0; i < 5; ++i) {
    const auto stamp = start + rclcpp::Duration(100ms * i);
    setTransforms(stamp);
    if (i != 2) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header.frame_id = "survey";
      tf.child_frame_id = GLOBAL_FRAME_ID;
      tf.header.stamp = stamp;
      tf.transform.rotation.w = 1.0;
      ASSERT_TRUE(transform_manager_->getRawBuffer()->setTransform(tf, "test"));
    }
    scan_->setFeatureScan(stamp);
    std::vector<nav2_collision_monitor::Point> data;
    ASSERT_TRUE(scan_->getData(stamp, data));
    ASSERT_EQ(data.size(), 2u);
    EXPECT_EQ(data[0].confirmed_static, i == 1 || i == 4);
    EXPECT_FALSE(data[1].confirmed_static);
  }
}

TEST_F(Tester, testGetData)
{
  rclcpp::Time curr_time = test_node_->now();

  createSources();

  setTransforms(curr_time);

  // Publish data for sources
  test_node_->publishScan(curr_time, 1.0);
  test_node_->publishPointCloud(curr_time);
  test_node_->publishRange(curr_time, 1.0);
  test_node_->publishPolygon(curr_time);

  // Wait until all sources will receive the data
  ASSERT_TRUE(waitScan(500ms));
  ASSERT_TRUE(waitPointCloud(500ms));
  ASSERT_TRUE(waitRange(500ms));
  ASSERT_TRUE(waitPolygon(500ms));

  // Check Scan data
  std::vector<nav2_collision_monitor::Point> data;
  scan_->getData(curr_time, data);
  checkScan(data);

  // Check Pointcloud data
  data.clear();
  pointcloud_->getData(curr_time, data);
  checkPointCloud(data);

  // Check Range data
  data.clear();
  range_->getData(curr_time, data);
  checkRange(data);

  // Check Polygon data
  data.clear();
  polygon_->getData(curr_time, data);
  checkPolygon(data);
}

TEST_F(Tester, testGetOutdatedData)
{
  rclcpp::Time curr_time = test_node_->now();

  createSources();

  setTransforms(curr_time);

  // Publish outdated data for sources
  test_node_->publishScan(curr_time - DATA_TIMEOUT - 1s, 1.0);
  test_node_->publishPointCloud(curr_time - DATA_TIMEOUT - 1s);
  test_node_->publishRange(curr_time - DATA_TIMEOUT - 1s, 1.0);
  test_node_->publishPolygon(curr_time - DATA_TIMEOUT - 1s);

  // Wait until all sources will receive the data
  ASSERT_TRUE(waitScan(500ms));
  ASSERT_TRUE(waitPointCloud(500ms));
  ASSERT_TRUE(waitRange(500ms));
  ASSERT_TRUE(waitPolygon(500ms));

  // Scan data should be empty
  std::vector<nav2_collision_monitor::Point> data;
  scan_->getData(curr_time, data);
  ASSERT_EQ(data.size(), 0u);

  // Pointcloud data should be empty
  pointcloud_->getData(curr_time, data);
  ASSERT_EQ(data.size(), 0u);

  // Range data should be empty
  range_->getData(curr_time, data);
  ASSERT_EQ(data.size(), 0u);

  // Polygon data should be empty
  polygon_->getData(curr_time, data);
  ASSERT_EQ(data.size(), 0u);
}

TEST_F(Tester, testPolygonZeroTimeout)
{
  // A source_timeout of zero turns off the data timeout
  auto polygon = std::make_shared<PolygonWrapper>(
    test_node_, POLYGON_NAME, transform_manager_,
    BASE_FRAME_ID, GLOBAL_FRAME_ID,
    TRANSFORM_TOLERANCE, rclcpp::Duration(0s), false);
  polygon->configure();

  // A polygon in the base frame, a bit older than the current time
  const rclcpp::Time curr_time = test_node_->now();
  auto msg = std::make_shared<geometry_msgs::msg::PolygonInstanceStamped>();
  msg->header.frame_id = BASE_FRAME_ID;
  msg->header.stamp = curr_time - 100ms;
  const std::vector<std::pair<double, double>> corners{{1.0, -1.0}, {1.0, 1.0}, {-1.0, 1.0},
    {-1.0, -1.0}};
  for (const auto & [x, y] : corners) {
    geometry_msgs::msg::Point32 point;
    point.x = x;
    point.y = y;
    msg->polygon.polygon.points.push_back(point);
  }
  polygon->dataCallback(msg);

  // The polygon is kept
  std::vector<nav2_collision_monitor::Point> data;
  polygon->getData(curr_time, data);
  checkPolygon(data);
}

TEST_F(Tester, testIncorrectFrameData)
{
  rclcpp::Time curr_time = test_node_->now();

  createSources();

  // Latest mode ignores the data timestamp, but still requires a fresh transform.
  setTransforms(curr_time - 50ms);

  // Publish data for sources
  test_node_->publishScan(curr_time, 1.0);
  test_node_->publishPointCloud(curr_time);
  test_node_->publishRange(curr_time, 1.0);
  test_node_->publishPolygon(curr_time);

  // Wait until all sources will receive the data
  ASSERT_TRUE(waitScan(500ms));
  ASSERT_TRUE(waitPointCloud(500ms));
  ASSERT_TRUE(waitRange(500ms));
  ASSERT_TRUE(waitPolygon(500ms));

  // Scan data should be empty
  std::vector<nav2_collision_monitor::Point> data;
  scan_->getData(curr_time, data);
  ASSERT_EQ(data.size(), 0u);

  // Pointcloud data should be empty
  pointcloud_->getData(curr_time, data);
  ASSERT_EQ(data.size(), 0u);

  // Range data should be empty
  range_->getData(curr_time, data);
  ASSERT_EQ(data.size(), 0u);

  // Polygon data should be empty
  polygon_->getData(curr_time, data);
  ASSERT_EQ(data.size(), 0u);
}

TEST_F(Tester, testIncorrectData)
{
  rclcpp::Time curr_time = test_node_->now();

  createSources();

  setTransforms(curr_time);

  // Publish data for sources
  test_node_->publishScan(curr_time, 2.0);
  test_node_->publishPointCloud(curr_time);
  test_node_->publishRange(curr_time, 2.0);

  // Wait until all sources will receive the data
  ASSERT_TRUE(waitScan(500ms));
  ASSERT_TRUE(waitRange(500ms));

  // Scan data should be empty
  std::vector<nav2_collision_monitor::Point> data;
  scan_->getData(curr_time, data);
  ASSERT_EQ(data.size(), 0u);

  // Range data should be empty
  range_->getData(curr_time, data);
  ASSERT_EQ(data.size(), 0u);
}

TEST_F(Tester, testIgnoreTimeShift)
{
  rclcpp::Time curr_time = test_node_->now();
  test_node_->declare_parameter("transform_staleness_threshold", 0.0);

  createSources(false);

  // Only an earlier transform is available: a stamped lookup would fail.
  setTransforms(curr_time - 1s);

  // Publish data for sources
  test_node_->publishScan(curr_time, 1.0);
  test_node_->publishPointCloud(curr_time);
  test_node_->publishRange(curr_time, 1.0);
  test_node_->publishPolygon(curr_time);

  // Wait until all sources will receive the data
  ASSERT_TRUE(waitScan(500ms));
  ASSERT_TRUE(waitPointCloud(500ms));
  ASSERT_TRUE(waitRange(500ms));
  ASSERT_TRUE(waitPolygon(500ms));

  // Scan data should be consistent
  std::vector<nav2_collision_monitor::Point> data;
  scan_->getData(curr_time, data);
  checkScan(data);

  // Pointcloud data should be consistent
  data.clear();
  pointcloud_->getData(curr_time, data);
  checkPointCloud(data);

  // Range data should be consistent
  data.clear();
  range_->getData(curr_time, data);
  checkRange(data);

  // Polygon data should be consistent
  data.clear();
  polygon_->getData(curr_time, data);
  checkPolygon(data);
}

TEST_F(Tester, testRangeGeneratedPointLimit)
{
  rclcpp::Time curr_time = test_node_->now();

  createSources(false);

  auto msg = std::make_shared<sensor_msgs::msg::Range>();
  msg->header.frame_id = BASE_FRAME_ID;
  msg->header.stamp = curr_time;
  msg->radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
  msg->field_of_view = M_PI;
  msg->min_range = 0.1;
  msg->max_range = 1.1;
  msg->range = 1.0;

  range_->setData(msg);
  range_->setObstaclesAngle(M_PI / 1e5);

  std::vector<nav2_collision_monitor::Point> data;
  EXPECT_FALSE(range_->getData(curr_time, data));
  EXPECT_TRUE(data.empty());

  range_->setData(msg);
  range_->setObstaclesAngle(M_PI / 999.0);

  data.clear();
  EXPECT_TRUE(range_->getData(curr_time, data));
  EXPECT_EQ(data.size(), 1000u);
}

TEST_F(Tester, testRangeObstaclesAngleValidation)
{
  const std::string valid_range_name = "ValidRange";

  test_node_->declare_parameter(
    std::string(RANGE_NAME) + ".topic", rclcpp::ParameterValue(RANGE_TOPIC));
  test_node_->declare_parameter(
    std::string(RANGE_NAME) + ".obstacles_angle", rclcpp::ParameterValue(0.0));

  range_ = std::make_shared<RangeWrapper>(
    test_node_, RANGE_NAME, transform_manager_,
    BASE_FRAME_ID, GLOBAL_FRAME_ID,
    TRANSFORM_TOLERANCE, DATA_TIMEOUT, true);

  EXPECT_THROW(range_->configure(), std::runtime_error);

  test_node_->declare_parameter(
    valid_range_name + ".topic", rclcpp::ParameterValue(RANGE_TOPIC));
  test_node_->declare_parameter(
    valid_range_name + ".obstacles_angle", rclcpp::ParameterValue(M_PI / 180.0));
  range_ = std::make_shared<RangeWrapper>(
    test_node_, valid_range_name, transform_manager_,
    BASE_FRAME_ID, GLOBAL_FRAME_ID,
    TRANSFORM_TOLERANCE, DATA_TIMEOUT, true);

  EXPECT_NO_THROW(range_->configure());
}

TEST_F(Tester, testRangeMessageValidation)
{
  createSources();

  auto msg = std::make_shared<sensor_msgs::msg::Range>();
  msg->header.frame_id = SOURCE_FRAME_ID;
  msg->header.stamp = test_node_->now();
  msg->radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
  msg->field_of_view = 0.0;
  msg->min_range = 0.1;
  msg->max_range = 1.1;
  msg->range = 1.0;

  range_->processData(msg);

  EXPECT_FALSE(range_->dataReceived());

  msg->header.frame_id = SOURCE_FRAME_ID;
  msg->header.stamp = test_node_->now();
  msg->radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
  msg->field_of_view = M_PI / 10;
  msg->min_range = 0.1;
  msg->max_range = 1.1;
  msg->range = 1.0;

  range_->processData(msg);

  EXPECT_TRUE(range_->dataReceived());
}

TEST_F(Tester, testPointCloudMinRange)
{
  rclcpp::Time curr_time = test_node_->now();

  // Create PointCloud object with min_range = 0.2
  test_node_->declare_parameter(
    std::string(POINTCLOUD_NAME) + ".topic", rclcpp::ParameterValue(POINTCLOUD_TOPIC));
  test_node_->declare_parameter(
    std::string(POINTCLOUD_NAME) + ".min_height", rclcpp::ParameterValue(0.1));
  test_node_->declare_parameter(
    std::string(POINTCLOUD_NAME) + ".max_height", rclcpp::ParameterValue(1.0));
  test_node_->declare_parameter(
    std::string(POINTCLOUD_NAME) + ".min_range", rclcpp::ParameterValue(0.16));

  pointcloud_ = std::make_shared<PointCloudWrapper>(
    test_node_, POINTCLOUD_NAME, transform_manager_,
    BASE_FRAME_ID, GLOBAL_FRAME_ID,
    TRANSFORM_TOLERANCE, DATA_TIMEOUT, true);
  pointcloud_->configure();

  setTransforms(curr_time);

  // Publish pointcloud data with points at various ranges
  test_node_->publishPointCloudForMinRange(curr_time);

  // Wait until pointcloud receives the data
  ASSERT_TRUE(waitPointCloud(500ms));

  // Check PointCloud data - should only contain points with range >= min_range (0.16)
  std::vector<nav2_collision_monitor::Point> data;
  pointcloud_->getData(curr_time, data);

  // Should have 3 points: first point (range ≈ 0.158) filtered out, remaining 3 pass
  ASSERT_EQ(data.size(), 3u);

  // Point 1: (0.15 + 0.1, 0.0 + 0.1) = (0.25, 0.1) - range ≈ 0.212, passes
  EXPECT_NEAR(data[0].x, 0.25, EPSILON);
  EXPECT_NEAR(data[0].y, 0.1, EPSILON);

  // Point 2: (0.2 + 0.1, 0.0 + 0.1) = (0.3, 0.1) - range ≈ 0.25, passes
  EXPECT_NEAR(data[1].x, 0.3, EPSILON);
  EXPECT_NEAR(data[1].y, 0.1, EPSILON);

  // Point 3: (0.5 + 0.1, 0.0 + 0.1) = (0.6, 0.1) - range ≈ 0.522, passes
  EXPECT_NEAR(data[2].x, 0.6, EPSILON);
  EXPECT_NEAR(data[2].y, 0.1, EPSILON);
}

TEST_F(Tester, testCostmapTransformFailure)
{
  rclcpp::Time curr_time = test_node_->now();

  createSources();

  // Don't send transforms - this will cause transform failure
  // Publish costmap with invalid frame_id that has no transform to base_frame
  test_node_->publishCostmap(curr_time, INVALID_FRAME_ID);

  // Wait until costmap receives the data
  ASSERT_TRUE(waitCostmap(500ms));

  // Try to get data - should return false due to transform failure
  std::vector<nav2_collision_monitor::Point> data;
  bool result = costmap_->getData(curr_time, data);

  // getData should return false when transform is unavailable
  ASSERT_FALSE(result);
  // Data should be empty
  ASSERT_EQ(data.size(), 0u);
}

TEST_F(Tester, testCostmapRejectsShortData)
{
  createSources();

  auto msg = std::make_shared<nav2_msgs::msg::Costmap>();
  msg->header.frame_id = SOURCE_FRAME_ID;
  msg->metadata.resolution = 0.1;
  msg->metadata.size_x = 10;
  msg->metadata.size_y = 10;
  msg->data.resize(99);  // one short of 10x10

  costmap_->dataCallback(msg);
  EXPECT_FALSE(costmap_->dataReceived());

  msg->data.resize(100);
  costmap_->dataCallback(msg);
  EXPECT_TRUE(costmap_->dataReceived());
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
