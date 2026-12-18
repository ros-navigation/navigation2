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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "gtest/gtest.h"
#include "lifecycle_msgs/msg/state.hpp"
#include "nav2_amcl/amcl_node.hpp"
#include "nav2_amcl/sensors/laser/laser.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp/utilities.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "tf2/LinearMath/Vector3.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

class AmclLaserTimeTester : public nav2_amcl::AmclNode
{
public:
  using nav2_amcl::AmclNode::AmclNode;

  void waitUntilExecutorSpinning()
  {
    // Wait deterministically for NodeThread to enter executor_->spin() before calling cleanup(),
    // avoiding a pre-spin cancel()/join() hang when tests tear down rapidly after configure().
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (executor_ && !executor_->is_spinning() &&
      std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::yield();
    }
    ASSERT_TRUE(!executor_ || executor_->is_spinning());
  }

  void configureNode()
  {
    ASSERT_EQ(configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    waitUntilExecutorSpinning();
  }

  void activateNode()
  {
    configureNode();
    ASSERT_EQ(activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  }

  void shutdownNode()
  {
    if (get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
      ASSERT_EQ(deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    }
    if (get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
      waitUntilExecutorSpinning();
      ASSERT_EQ(cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    }
    if (get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED) {
      ASSERT_EQ(shutdown().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
    }
  }

  void setTransform(
    const std::string & parent_frame,
    const std::string & child_frame,
    const rclcpp::Time & stamp,
    double x, double y, double z,
    double roll, double pitch, double yaw,
    bool is_static = false)
  {
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = stamp;
    tf_msg.header.frame_id = parent_frame;
    tf_msg.child_frame_id = child_frame;
    tf_msg.transform.translation.x = x;
    tf_msg.transform.translation.y = y;
    tf_msg.transform.translation.z = z;
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    tf_msg.transform.rotation = tf2::toMsg(q);
    transform_manager_->getRawBuffer()->setTransform(tf_msg, "test_authority", is_static);
  }

  bool runConvertLaserScan(
    const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
    nav2_amcl::LaserData & ldata)
  {
    return convertLaserScan(scan, ldata);
  }

  void receiveMap(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr & map)
  {
    mapReceived(map);
  }

  void receiveInitialPose(
    const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr & pose)
  {
    initialPoseReceived(pose);
  }

  void receiveLaser(const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan)
  {
    laserReceived(scan);
  }

  pf_vector_t lastPose() const
  {
    tf2::Quaternion q;
    tf2::fromMsg(last_published_pose_.pose.pose.orientation, q);
    double r = 0.0, p = 0.0, yaw = 0.0;
    tf2::Matrix3x3(q).getRPY(r, p, yaw);
    pf_vector_t out;
    out.v[0] = last_published_pose_.pose.pose.position.x;
    out.v[1] = last_published_pose_.pose.pose.position.y;
    out.v[2] = yaw;
    return out;
  }
};

namespace
{
sensor_msgs::msg::LaserScan::SharedPtr buildPlanarWallScan(
  const rclcpp::Time & start_stamp,
  float time_increment,
  size_t num_rays,
  double angle_min_local,
  double angle_increment_local,
  double base_x0, double base_y0, double base_yaw0,
  double omega_z,
  double vx_odom, double vy_odom,
  const tf2::Transform & tf_base_to_laser,
  double wall_x_odom)
{
  auto scan = std::make_shared<sensor_msgs::msg::LaserScan>();
  scan->header.stamp = start_stamp;
  scan->header.frame_id = "laser_link";
  scan->angle_min = static_cast<float>(angle_min_local);
  scan->angle_max = static_cast<float>(
    angle_min_local + static_cast<double>(num_rays - 1) * angle_increment_local);
  scan->angle_increment = static_cast<float>(angle_increment_local);
  scan->time_increment = time_increment;
  scan->scan_time = time_increment * static_cast<float>(num_rays > 0 ? num_rays - 1 : 0);
  scan->range_min = 0.1f;
  scan->range_max = 20.0f;
  scan->ranges.resize(num_rays);

  for (size_t i = 0; i < num_rays; ++i) {
    const double dt = static_cast<double>(i) * static_cast<double>(time_increment);
    const double bx = base_x0 + vx_odom * dt;
    const double by = base_y0 + vy_odom * dt;
    const double byaw = base_yaw0 + omega_z * dt;

    tf2::Quaternion qb;
    qb.setRPY(0.0, 0.0, byaw);
    tf2::Transform tf_odom_base(qb, tf2::Vector3(bx, by, 0.0));
    tf2::Transform tf_odom_laser = tf_odom_base * tf_base_to_laser;

    const double theta_local = angle_min_local + static_cast<double>(i) * angle_increment_local;
    const tf2::Vector3 dir_odom = tf_odom_laser.getBasis() *
      tf2::Vector3(std::cos(theta_local), std::sin(theta_local), 0.0);
    const double ox = tf_odom_laser.getOrigin().x();
    const double t_hit = (wall_x_odom - ox) / dir_odom.x();
    scan->ranges[i] = static_cast<float>(t_hit);
  }
  return scan;
}

sensor_msgs::msg::LaserScan::SharedPtr buildBoxRoomScan(
  const rclcpp::Time & start_stamp,
  float time_increment,
  size_t num_rays,
  double angle_min_local,
  double angle_increment_local,
  double base_x0, double base_y0, double base_yaw0,
  double omega_z,
  double vx_odom, double vy_odom,
  const tf2::Transform & tf_base_to_laser)
{
  auto scan = std::make_shared<sensor_msgs::msg::LaserScan>();
  scan->header.stamp = start_stamp;
  scan->header.frame_id = "laser_link";
  scan->angle_min = static_cast<float>(angle_min_local);
  scan->angle_max = static_cast<float>(
    angle_min_local + static_cast<double>(num_rays - 1) * angle_increment_local);
  scan->angle_increment = static_cast<float>(angle_increment_local);
  scan->time_increment = time_increment;
  scan->scan_time = time_increment * static_cast<float>(num_rays > 0 ? num_rays - 1 : 0);
  scan->range_min = 0.1f;
  scan->range_max = 20.0f;
  scan->ranges.resize(num_rays);

  constexpr double kXMin = -4.95;
  constexpr double kXMax = 3.05;
  constexpr double kYMin = -4.95;
  constexpr double kYMax = 4.95;

  for (size_t i = 0; i < num_rays; ++i) {
    const double dt = static_cast<double>(i) * static_cast<double>(time_increment);
    const double bx = base_x0 + vx_odom * dt;
    const double by = base_y0 + vy_odom * dt;
    const double byaw = base_yaw0 + omega_z * dt;

    tf2::Quaternion qb;
    qb.setRPY(0.0, 0.0, byaw);
    tf2::Transform tf_odom_base(qb, tf2::Vector3(bx, by, 0.0));
    tf2::Transform tf_odom_laser = tf_odom_base * tf_base_to_laser;

    const double theta_local = angle_min_local + static_cast<double>(i) * angle_increment_local;
    const tf2::Vector3 dir_odom = tf_odom_laser.getBasis() *
      tf2::Vector3(std::cos(theta_local), std::sin(theta_local), 0.0);
    const double ox = tf_odom_laser.getOrigin().x();
    const double oy = tf_odom_laser.getOrigin().y();

    double t_hit = std::numeric_limits<double>::infinity();
    if (dir_odom.x() > 1e-9) {
      t_hit = std::min(t_hit, (kXMax - ox) / dir_odom.x());
    } else if (dir_odom.x() < -1e-9) {
      t_hit = std::min(t_hit, (kXMin - ox) / dir_odom.x());
    }
    if (dir_odom.y() > 1e-9) {
      t_hit = std::min(t_hit, (kYMax - oy) / dir_odom.y());
    } else if (dir_odom.y() < -1e-9) {
      t_hit = std::min(t_hit, (kYMin - oy) / dir_odom.y());
    }
    scan->ranges[i] = static_cast<float>(t_hit);
  }
  return scan;
}

nav_msgs::msg::OccupancyGrid::SharedPtr makeTestRoomMap()
{
  auto map = std::make_shared<nav_msgs::msg::OccupancyGrid>();
  map->header.frame_id = "map";
  map->info.width = 100;
  map->info.height = 100;
  map->info.resolution = 0.10f;
  map->info.origin.position.x = -5.0;
  map->info.origin.position.y = -5.0;
  map->info.origin.orientation.w = 1.0;
  map->data.assign(100 * 100, 0);
  for (int i = 0; i < 100; ++i) {
    map->data[0 * 100 + i] = 100;
    map->data[99 * 100 + i] = 100;
    map->data[i * 100 + 0] = 100;
    map->data[i * 100 + 99] = 100;
  }
  // Asymmetric interior wall at x = +3.05 m center (grid column 80)
  for (int y = 5; y < 95; ++y) {
    map->data[y * 100 + 80] = 100;
  }
  return map;
}
}  // namespace

TEST(AmclLaserTimeIncrementTest, ZeroTimeIncrementPreservesInstantaneousScan)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"random_seed", 42}, {"bond_heartbeat_period", 0.0}});
  auto amcl = std::make_shared<AmclLaserTimeTester>(options);
  amcl->configureNode();

  const rclcpp::Time t0(100, 0, RCL_ROS_TIME);
  const rclcpp::Time t1(100, 100000000, RCL_ROS_TIME);
  amcl->setTransform("odom", "base_footprint", t0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  amcl->setTransform("odom", "base_footprint", t1, 0.5, 0.0, 0.0, 0.0, 0.0, 0.3);
  amcl->setTransform("base_footprint", "laser_link", t0, 0.2, 0.0, 0.0, 0.0, 0.0, 0.0, true);

  auto scan = std::make_shared<sensor_msgs::msg::LaserScan>();
  scan->header.stamp = t0;
  scan->header.frame_id = "laser_link";
  scan->angle_min = -0.5f;
  scan->angle_max = 0.5f;
  scan->angle_increment = 0.25f;
  scan->time_increment = 0.0f;
  scan->range_min = 0.1f;
  scan->range_max = 10.0f;
  scan->ranges = {2.0f, 3.0f, 4.0f, 5.0f, 6.0f};

  nav2_amcl::LaserData ldata;
  ASSERT_TRUE(amcl->runConvertLaserScan(scan, ldata));
  ASSERT_EQ(ldata.range_count, 5);
  for (int i = 0; i < ldata.range_count; ++i) {
    EXPECT_NEAR(ldata.ranges[i][0], scan->ranges[i], 1e-6);
    EXPECT_NEAR(ldata.ranges[i][1], -0.5 + 0.25 * i, 1e-6);
  }
  amcl->shutdownNode();
}

TEST(AmclLaserTimeIncrementTest, StationaryRobotWithNonzeroTimeIncrement)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"random_seed", 42}, {"bond_heartbeat_period", 0.0}});
  auto amcl = std::make_shared<AmclLaserTimeTester>(options);
  amcl->configureNode();

  const rclcpp::Time t0(150, 0, RCL_ROS_TIME);
  const rclcpp::Time t_end(150, 100000000, RCL_ROS_TIME);
  amcl->setTransform("odom", "base_footprint", t0, 1.2, -0.7, 0.0, 0.0, 0.0, 0.65);
  amcl->setTransform("odom", "base_footprint", t_end, 1.2, -0.7, 0.0, 0.0, 0.0, 0.65);
  amcl->setTransform("base_footprint", "laser_link", t0, 0.2, -0.1, 0.0, 0.0, 0.0, 0.3, true);

  auto scan_nonzero = std::make_shared<sensor_msgs::msg::LaserScan>();
  scan_nonzero->header.stamp = t0;
  scan_nonzero->header.frame_id = "laser_link";
  scan_nonzero->angle_min = -0.6f;
  scan_nonzero->angle_max = 0.6f;
  scan_nonzero->angle_increment = 0.3f;
  scan_nonzero->time_increment = 0.02f;
  scan_nonzero->range_min = 0.1f;
  scan_nonzero->range_max = 10.0f;
  scan_nonzero->ranges = {1.5f, 2.25f, 3.0f, 4.5f, 7.0f};

  auto scan_zero = std::make_shared<sensor_msgs::msg::LaserScan>(*scan_nonzero);
  scan_zero->time_increment = 0.0f;

  nav2_amcl::LaserData data_nonzero, data_zero;
  ASSERT_TRUE(amcl->runConvertLaserScan(scan_nonzero, data_nonzero));
  ASSERT_TRUE(amcl->runConvertLaserScan(scan_zero, data_zero));
  ASSERT_EQ(data_nonzero.range_count, data_zero.range_count);
  for (int i = 0; i < data_nonzero.range_count; ++i) {
    EXPECT_NEAR(data_nonzero.ranges[i][0], data_zero.ranges[i][0], 1e-6);
    EXPECT_NEAR(data_nonzero.ranges[i][1], data_zero.ranges[i][1], 1e-6);
  }
  amcl->shutdownNode();
}

TEST(AmclLaserTimeIncrementTest, ExtremeTimeIncrementFallsBackToInstantaneousScan)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"random_seed", 42}, {"bond_heartbeat_period", 0.0}});
  auto amcl = std::make_shared<AmclLaserTimeTester>(options);
  amcl->configureNode();

  const rclcpp::Time t0(175, 0, RCL_ROS_TIME);
  const rclcpp::Time t_end(175, 200000000, RCL_ROS_TIME);
  amcl->setTransform("odom", "base_footprint", t0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  amcl->setTransform("odom", "base_footprint", t_end, 0.2, 0.0, 0.0, 0.0, 0.0, 0.4);
  amcl->setTransform("base_footprint", "laser_link", t0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, true);

  auto base_scan = std::make_shared<sensor_msgs::msg::LaserScan>();
  base_scan->header.stamp = t0;
  base_scan->header.frame_id = "laser_link";
  base_scan->angle_min = -0.3f;
  base_scan->angle_max = 0.3f;
  base_scan->angle_increment = 0.15f;
  base_scan->range_min = 0.1f;
  base_scan->range_max = 10.0f;
  base_scan->ranges = {2.0f, 3.0f, 4.0f, 5.0f, 6.0f};

  // Large finite float 1e12f must not throw std::overflow_error and must fall back cleanly
  auto scan_1e12 = std::make_shared<sensor_msgs::msg::LaserScan>(*base_scan);
  scan_1e12->time_increment = 1e12f;
  nav2_amcl::LaserData data_1e12;
  EXPECT_NO_THROW(EXPECT_TRUE(amcl->runConvertLaserScan(scan_1e12, data_1e12)));
  ASSERT_EQ(data_1e12.range_count, 5);
  for (int i = 0; i < data_1e12.range_count; ++i) {
    EXPECT_NEAR(data_1e12.ranges[i][0], base_scan->ranges[i], 1e-6);
    EXPECT_NEAR(data_1e12.ranges[i][1], -0.3 + 0.15 * i, 1e-6);
  }

  // Maximum finite float32 must fall back without UB or exception
  auto scan_flt_max = std::make_shared<sensor_msgs::msg::LaserScan>(*base_scan);
  scan_flt_max->time_increment = std::numeric_limits<float>::max();
  nav2_amcl::LaserData data_flt_max;
  EXPECT_NO_THROW(EXPECT_TRUE(amcl->runConvertLaserScan(scan_flt_max, data_flt_max)));
  ASSERT_EQ(data_flt_max.range_count, 5);
  for (int i = 0; i < data_flt_max.range_count; ++i) {
    EXPECT_NEAR(data_flt_max.ranges[i][0], base_scan->ranges[i], 1e-6);
    EXPECT_NEAR(data_flt_max.ranges[i][1], -0.3 + 0.15 * i, 1e-6);
  }

  // Scan timestamp near INT64_MAX headroom with valid normal time_increment (0.05s * 4 = 0.2s)
  const int64_t near_max_ns = std::numeric_limits<int64_t>::max() - 50000000LL;
  const rclcpp::Time t_near_max(near_max_ns, RCL_ROS_TIME);
  amcl->setTransform("odom", "base_footprint", t_near_max, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  auto scan_near_max = std::make_shared<sensor_msgs::msg::LaserScan>(*base_scan);
  scan_near_max->header.stamp = t_near_max;
  scan_near_max->time_increment = 0.05f;
  nav2_amcl::LaserData data_near_max;
  EXPECT_NO_THROW(EXPECT_TRUE(amcl->runConvertLaserScan(scan_near_max, data_near_max)));
  ASSERT_EQ(data_near_max.range_count, 5);
  for (int i = 0; i < data_near_max.range_count; ++i) {
    EXPECT_NEAR(data_near_max.ranges[i][0], base_scan->ranges[i], 1e-6);
    EXPECT_NEAR(data_near_max.ranges[i][1], -0.3 + 0.15 * i, 1e-6);
  }

  amcl->shutdownNode();
}

TEST(AmclLaserTimeIncrementTest, RotationalMotionCompensationRemovesAngularSkew)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"random_seed", 42}, {"bond_heartbeat_period", 0.0}});
  auto amcl = std::make_shared<AmclLaserTimeTester>(options);
  amcl->configureNode();

  const rclcpp::Time t0(100, 0, RCL_ROS_TIME);
  // 15 deg/s = pi/12 rad/s over 0.1 s scan -> ~0.134 m lateral error at 5 m wall
  const double omega_z = M_PI / 12.0;
  const double scan_dt = 0.1;
  const rclcpp::Time t_end = t0 + rclcpp::Duration::from_seconds(scan_dt);

  amcl->setTransform("odom", "base_footprint", t0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  amcl->setTransform(
    "odom", "base_footprint", t_end, 0.0, 0.0, 0.0, 0.0, 0.0, omega_z * scan_dt);
  amcl->setTransform("base_footprint", "laser_link", t0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, true);

  tf2::Transform tf_base_laser = tf2::Transform::getIdentity();
  const size_t num_rays = 11;
  const float time_inc = 0.01f;
  const double wall_x = 5.0;

  auto scan_with_inc = buildPlanarWallScan(
    t0, time_inc, num_rays, -0.2, 0.04,
    0.0, 0.0, 0.0, omega_z, 0.0, 0.0, tf_base_laser, wall_x);

  auto scan_without_inc = std::make_shared<sensor_msgs::msg::LaserScan>(*scan_with_inc);
  scan_without_inc->time_increment = 0.0f;
  nav2_amcl::LaserData uncomp;
  ASSERT_TRUE(amcl->runConvertLaserScan(scan_without_inc, uncomp));
  const double uncomp_last_x =
    uncomp.ranges[num_rays - 1][0] * std::cos(uncomp.ranges[num_rays - 1][1]);
  const double uncomp_last_y =
    uncomp.ranges[num_rays - 1][0] * std::sin(uncomp.ranges[num_rays - 1][1]);
  const double true_last_y = wall_x * std::tan(0.2 + omega_z * scan_dt);
  EXPECT_GT(std::hypot(uncomp_last_x - wall_x, uncomp_last_y - true_last_y), 0.10);

  nav2_amcl::LaserData comp;
  ASSERT_TRUE(amcl->runConvertLaserScan(scan_with_inc, comp));
  ASSERT_EQ(comp.range_count, static_cast<int>(num_rays));
  for (size_t i = 0; i < num_rays; ++i) {
    const double hx = comp.ranges[i][0] * std::cos(comp.ranges[i][1]);
    EXPECT_NEAR(hx, wall_x, 1e-4);
  }
  amcl->shutdownNode();
}

TEST(AmclLaserTimeIncrementTest, ClockwiseScanWithNegativeAngleIncrement)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"random_seed", 42}, {"bond_heartbeat_period", 0.0}});
  auto amcl = std::make_shared<AmclLaserTimeTester>(options);
  amcl->configureNode();

  const rclcpp::Time t0(220, 0, RCL_ROS_TIME);
  const double omega_z = -0.9;
  const double vx = 0.8;
  const size_t num_rays = 11;
  const float time_inc = 0.01f;
  const double exact_scan_dt = static_cast<double>(num_rays - 1) * static_cast<double>(time_inc);
  const rclcpp::Time t_end = t0 + rclcpp::Duration::from_seconds(exact_scan_dt);

  amcl->setTransform("odom", "base_footprint", t0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  amcl->setTransform(
    "odom", "base_footprint", t_end, vx * exact_scan_dt, 0.0, 0.0, 0.0, 0.0,
    omega_z * exact_scan_dt);
  amcl->setTransform("base_footprint", "laser_link", t0, 0.15, 0.0, 0.0, 0.0, 0.0, 0.0, true);

  tf2::Transform tf_base_laser(tf2::Quaternion::getIdentity(), tf2::Vector3(0.15, 0.0, 0.0));
  const double wall_x = 4.5;

  // Clockwise sweep: angle_min = +0.25, angle_increment = -0.05 -> angle_max = -0.25
  auto cw_scan = buildPlanarWallScan(
    t0, time_inc, num_rays, 0.25, -0.05,
    0.0, 0.0, 0.0, omega_z, vx, 0.0, tf_base_laser, wall_x);

  auto cw_uncomp = std::make_shared<sensor_msgs::msg::LaserScan>(*cw_scan);
  cw_uncomp->time_increment = 0.0f;
  nav2_amcl::LaserData uncomp;
  ASSERT_TRUE(amcl->runConvertLaserScan(cw_uncomp, uncomp));
  const double uncomp_x =
    0.15 + uncomp.ranges[num_rays - 1][0] * std::cos(uncomp.ranges[num_rays - 1][1]);
  const double uncomp_y =
    uncomp.ranges[num_rays - 1][0] * std::sin(uncomp.ranges[num_rays - 1][1]);
  const double true_last_yaw = -0.25 + omega_z * exact_scan_dt;
  const double true_y =
    (wall_x - (vx * exact_scan_dt + 0.15 * std::cos(omega_z * exact_scan_dt))) *
    std::tan(true_last_yaw) + 0.15 * std::sin(omega_z * exact_scan_dt);
  EXPECT_GT(std::hypot(uncomp_x - wall_x, uncomp_y - true_y), 0.25);

  nav2_amcl::LaserData comp;
  ASSERT_TRUE(amcl->runConvertLaserScan(cw_scan, comp));
  ASSERT_EQ(comp.range_count, static_cast<int>(num_rays));
  for (size_t i = 0; i < num_rays; ++i) {
    const double hit_x = 0.15 + comp.ranges[i][0] * std::cos(comp.ranges[i][1]);
    EXPECT_NEAR(hit_x, wall_x, 5e-4);
  }
  amcl->shutdownNode();
}

TEST(AmclLaserTimeIncrementTest, TranslationalAndRotationalMotionWithOffsetLaser)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"random_seed", 42}, {"bond_heartbeat_period", 0.0}});
  auto amcl = std::make_shared<AmclLaserTimeTester>(options);
  amcl->configureNode();

  const rclcpp::Time t0(200, 0, RCL_ROS_TIME);
  const double omega_z = 1.2;
  const double vx = 1.5;
  const double vy = -0.5;

  const double laser_x = 0.25;
  const double laser_y = -0.10;
  const double laser_yaw = M_PI / 2.0;

  const size_t num_rays = 9;
  const float time_inc = 0.0125f;
  const double exact_scan_dt = static_cast<double>(num_rays - 1) * static_cast<double>(time_inc);
  const rclcpp::Time exact_t_end = t0 + rclcpp::Duration::from_seconds(exact_scan_dt);

  amcl->setTransform("odom", "base_footprint", t0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  amcl->setTransform(
    "odom", "base_footprint", exact_t_end, vx * exact_scan_dt, vy * exact_scan_dt, 0.0,
    0.0, 0.0, omega_z * exact_scan_dt);
  amcl->setTransform(
    "base_footprint", "laser_link", t0, laser_x, laser_y, 0.0, 0.0, 0.0, laser_yaw, true);

  tf2::Quaternion ql;
  ql.setRPY(0.0, 0.0, laser_yaw);
  tf2::Transform tf_base_laser(ql, tf2::Vector3(laser_x, laser_y, 0.0));

  const double wall_x = 4.0;
  auto scan = buildPlanarWallScan(
    t0, time_inc, num_rays, -1.8, 0.05,
    0.0, 0.0, 0.0, omega_z, vx, vy, tf_base_laser, wall_x);

  nav2_amcl::LaserData comp;
  ASSERT_TRUE(amcl->runConvertLaserScan(scan, comp));
  for (size_t i = 0; i < num_rays; ++i) {
    const double hit_x = laser_x + comp.ranges[i][0] * std::cos(comp.ranges[i][1]);
    EXPECT_NEAR(hit_x, wall_x, 5e-3);
  }
  amcl->shutdownNode();
}

TEST(AmclLaserTimeIncrementTest, UpsideDownLaserUnderRotation)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"random_seed", 42}, {"bond_heartbeat_period", 0.0}});
  auto amcl = std::make_shared<AmclLaserTimeTester>(options);
  amcl->configureNode();

  const rclcpp::Time t0(300, 0, RCL_ROS_TIME);
  const double scan_dt = 0.1;
  const double omega_z = -0.8;
  const rclcpp::Time t_end = t0 + rclcpp::Duration::from_seconds(scan_dt);

  const double laser_x = 0.2;
  const double laser_y = 0.0;
  amcl->setTransform("odom", "base_footprint", t0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  amcl->setTransform(
    "odom", "base_footprint", t_end, 0.0, 0.0, 0.0, 0.0, 0.0, omega_z * scan_dt);
  amcl->setTransform(
    "base_footprint", "laser_link", t0, laser_x, laser_y, 0.1, M_PI, 0.0, 0.0, true);

  tf2::Quaternion ql;
  ql.setRPY(M_PI, 0.0, 0.0);
  tf2::Transform tf_base_laser(ql, tf2::Vector3(laser_x, laser_y, 0.1));

  const size_t num_rays = 11;
  const float time_inc = 0.01f;
  const double wall_x = 3.5;
  auto scan = buildPlanarWallScan(
    t0, time_inc, num_rays, -0.25, 0.05,
    0.0, 0.0, 0.0, omega_z, 0.0, 0.0, tf_base_laser, wall_x);

  nav2_amcl::LaserData comp;
  ASSERT_TRUE(amcl->runConvertLaserScan(scan, comp));
  for (size_t i = 0; i < num_rays; ++i) {
    const double hit_x = laser_x + comp.ranges[i][0] * std::cos(comp.ranges[i][1]);
    // 5e-4 m allows the ~0.16 mm midpoint chord sagitta from start/end origin interpolation
    EXPECT_NEAR(hit_x, wall_x, 5e-4);
  }
  amcl->shutdownNode();
}

TEST(AmclLaserTimeIncrementTest, SpecialRangesAndMissingEndTransformFallback)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides(
    {{"random_seed", 42}, {"laser_max_range", 8.0}, {"bond_heartbeat_period", 0.0}});
  auto amcl = std::make_shared<AmclLaserTimeTester>(options);
  amcl->configureNode();

  const rclcpp::Time t0(400, 0, RCL_ROS_TIME);
  const rclcpp::Time t_end(400, 100000000, RCL_ROS_TIME);
  amcl->setTransform("odom", "base_footprint", t0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  amcl->setTransform("odom", "base_footprint", t_end, 0.1, 0.0, 0.0, 0.0, 0.0, 0.2);
  amcl->setTransform("base_footprint", "laser_link", t0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, true);

  auto scan = std::make_shared<sensor_msgs::msg::LaserScan>();
  scan->header.stamp = t0;
  scan->header.frame_id = "laser_link";
  scan->angle_min = 0.0f;
  scan->angle_max = 0.15f;
  scan->angle_increment = 0.05f;
  scan->time_increment = 0.0333333f;
  scan->range_min = 0.2f;
  scan->range_max = 10.0f;
  scan->ranges = {
    0.05f,  // <= range_min -> maps to ldata.range_max (8.0)
    8.5f,   // >= laser_max_range -> stays >= ldata.range_max
    std::numeric_limits<float>::infinity(),
    std::numeric_limits<float>::quiet_NaN()
  };

  nav2_amcl::LaserData ldata;
  ASSERT_TRUE(amcl->runConvertLaserScan(scan, ldata));
  EXPECT_DOUBLE_EQ(ldata.range_max, 8.0);
  EXPECT_DOUBLE_EQ(ldata.ranges[0][0], 8.0);
  EXPECT_NEAR(ldata.ranges[1][0], 8.5, 1e-5);
  EXPECT_TRUE(std::isinf(ldata.ranges[2][0]));
  EXPECT_FALSE(std::isnan(ldata.ranges[2][1]));
  EXPECT_TRUE(std::isnan(ldata.ranges[3][0]));
  EXPECT_NEAR(ldata.ranges[3][1], 0.15 + 0.2, 1e-3);

  auto single_scan = std::make_shared<sensor_msgs::msg::LaserScan>(*scan);
  single_scan->angle_max = 0.01f;
  single_scan->ranges = {3.0f};
  nav2_amcl::LaserData single_data;
  ASSERT_TRUE(amcl->runConvertLaserScan(single_scan, single_data));
  EXPECT_EQ(single_data.range_count, 1);
  EXPECT_NEAR(single_data.ranges[0][0], 3.0, 1e-6);

  auto late_scan = std::make_shared<sensor_msgs::msg::LaserScan>(*scan);
  late_scan->time_increment = 1.0f;
  late_scan->ranges = {3.0f, 3.0f};
  nav2_amcl::LaserData fallback_data;
  ASSERT_TRUE(amcl->runConvertLaserScan(late_scan, fallback_data));
  EXPECT_NEAR(fallback_data.ranges[0][0], 3.0, 1e-6);
  EXPECT_NEAR(fallback_data.ranges[1][1], 0.05, 1e-6);

  amcl->shutdownNode();
}

TEST(AmclLaserTimeIncrementTest, AmclLocalizationAccuracyDuringRotation)
{
  auto run_localization = [&](const std::string & model_type, bool enable_time_increment) {
      rclcpp::NodeOptions options;
      options.parameter_overrides({
      {"random_seed", 42},
      {"laser_model_type", model_type},
      {"min_particles", 300},
      {"max_particles", 500},
      {"update_min_d", 0.01},
      {"update_min_a", 0.01},
      {"resample_interval", 1},
      {"max_beams", 60},
      {"tf_broadcast", false},
      {"bond_heartbeat_period", 0.0}
      });
      auto amcl = std::make_shared<AmclLaserTimeTester>(options);
      amcl->activateNode();
      amcl->receiveMap(makeTestRoomMap());

      const rclcpp::Time t_init(1000, 0, RCL_ROS_TIME);
      amcl->setTransform("base_footprint", "laser_link", t_init, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
      true);
      amcl->setTransform("odom", "base_footprint", t_init, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

      auto init_pose = std::make_shared<geometry_msgs::msg::PoseWithCovarianceStamped>();
      init_pose->header.frame_id = "map";
      init_pose->header.stamp = t_init;
      init_pose->pose.pose.position.x = 0.0;
      init_pose->pose.pose.position.y = 0.0;
      init_pose->pose.pose.orientation.w = 1.0;
      init_pose->pose.covariance[0] = 0.04;
      init_pose->pose.covariance[7] = 0.04;
      init_pose->pose.covariance[35] = 0.08;
      amcl->receiveInitialPose(init_pose);

      const double omega_z = 2.5;
      const double scan_dt = 0.2;
      const size_t num_rays = 61;
      const float true_inc = static_cast<float>(scan_dt / static_cast<double>(num_rays - 1));
      const double exact_scan_dt =
        static_cast<double>(num_rays - 1) * static_cast<double>(true_inc);
      tf2::Transform tf_base_laser = tf2::Transform::getIdentity();

      for (int step = 0; step < 8; ++step) {
        const rclcpp::Time t_start = t_init + rclcpp::Duration::from_seconds(step * 0.25);
        const rclcpp::Time t_end = t_start + rclcpp::Duration::from_seconds(exact_scan_dt);
        const double yaw_s = omega_z * (step * 0.25);
        const double yaw_e = yaw_s + omega_z * exact_scan_dt;
        amcl->setTransform("odom", "base_footprint", t_start, 0.0, 0.0, 0.0, 0.0, 0.0, yaw_s);
        amcl->setTransform("odom", "base_footprint", t_end, 0.0, 0.0, 0.0, 0.0, 0.0, yaw_e);

        auto scan = buildBoxRoomScan(
          t_start, true_inc, num_rays, -1.5, 0.05,
          0.0, 0.0, yaw_s, omega_z, 0.0, 0.0, tf_base_laser);
        if (!enable_time_increment) {
          scan->time_increment = 0.0f;
        }
        amcl->receiveLaser(scan);
      }

      const double expected_yaw = omega_z * (7 * 0.25);
      const pf_vector_t est = amcl->lastPose();
      amcl->shutdownNode();
      return std::abs(std::atan2(
        std::sin(est.v[2] - expected_yaw), std::cos(est.v[2] - expected_yaw)));
    };

  const double err_lf_comp = run_localization("likelihood_field", true);
  const double err_lf_uncomp = run_localization("likelihood_field", false);
  EXPECT_LT(err_lf_comp, err_lf_uncomp);
  EXPECT_LT(err_lf_comp, 0.12);

  const double err_beam_comp = run_localization("beam", true);
  const double err_beam_uncomp = run_localization("beam", false);
  EXPECT_LT(err_beam_comp, err_beam_uncomp);
  EXPECT_LT(err_beam_comp, 0.15);
}

TEST(AmclLaserTimeIncrementTest, OffsetRotatedLaserLocalizationWithCombinedMotion)
{
  auto run_combined = [&](bool enable_time_increment) {
      rclcpp::NodeOptions options;
      options.parameter_overrides({
      {"random_seed", 42},
      {"robot_model_type", std::string("nav2_amcl::OmniMotionModel")},
      {"laser_model_type", "likelihood_field"},
      {"min_particles", 500},
      {"max_particles", 800},
      {"update_min_d", 0.01},
      {"update_min_a", 0.01},
      {"resample_interval", 1},
      {"max_beams", 60},
      {"tf_broadcast", false},
      {"bond_heartbeat_period", 0.0}
      });
      auto amcl = std::make_shared<AmclLaserTimeTester>(options);
      amcl->activateNode();
      amcl->receiveMap(makeTestRoomMap());

      const double laser_x = 0.25;
      const double laser_y = -0.10;
      const double laser_yaw = M_PI / 2.0;
      const rclcpp::Time t_init(1200, 0, RCL_ROS_TIME);
      amcl->setTransform(
        "base_footprint", "laser_link", t_init, laser_x, laser_y, 0.0, 0.0, 0.0, laser_yaw, true);
      amcl->setTransform("odom", "base_footprint", t_init, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

      auto init_pose = std::make_shared<geometry_msgs::msg::PoseWithCovarianceStamped>();
      init_pose->header.frame_id = "map";
      init_pose->header.stamp = t_init;
      init_pose->pose.pose.position.x = 0.0;
      init_pose->pose.pose.position.y = 0.0;
      init_pose->pose.pose.orientation.w = 1.0;
      init_pose->pose.covariance[0] = 0.04;
      init_pose->pose.covariance[7] = 0.04;
      init_pose->pose.covariance[35] = 0.08;
      amcl->receiveInitialPose(init_pose);

      const double vx = 0.5;
      const double vy = 0.2;
      const double omega_z = 2.5;
      const double scan_dt = 0.2;
      const size_t num_rays = 61;
      const float true_inc = static_cast<float>(scan_dt / static_cast<double>(num_rays - 1));
      const double exact_scan_dt =
        static_cast<double>(num_rays - 1) * static_cast<double>(true_inc);

      tf2::Quaternion ql;
      ql.setRPY(0.0, 0.0, laser_yaw);
      tf2::Transform tf_base_laser(ql, tf2::Vector3(laser_x, laser_y, 0.0));

      for (int step = 0; step < 8; ++step) {
        const double t_step = step * 0.25;
        const rclcpp::Time t_start = t_init + rclcpp::Duration::from_seconds(t_step);
        const rclcpp::Time t_end = t_start + rclcpp::Duration::from_seconds(exact_scan_dt);
        const double xs = vx * t_step;
        const double ys = vy * t_step;
        const double yaws = omega_z * t_step;
        amcl->setTransform("odom", "base_footprint", t_start, xs, ys, 0.0, 0.0, 0.0, yaws);
        amcl->setTransform(
          "odom", "base_footprint", t_end,
          xs + vx * exact_scan_dt, ys + vy * exact_scan_dt, 0.0,
          0.0, 0.0, yaws + omega_z * exact_scan_dt);

        auto scan = buildBoxRoomScan(
          t_start, true_inc, num_rays, -1.5, 0.05,
          xs, ys, yaws, omega_z, vx, vy, tf_base_laser);
        if (!enable_time_increment) {
          scan->time_increment = 0.0f;
        }
        amcl->receiveLaser(scan);
      }

      const double t_last = 7 * 0.25;
      const double expected_x = vx * t_last;
      const double expected_y = vy * t_last;
      const double expected_yaw = omega_z * t_last;
      const pf_vector_t est = amcl->lastPose();
      amcl->shutdownNode();
      const double pos_err = std::hypot(est.v[0] - expected_x, est.v[1] - expected_y);
      const double yaw_err = std::abs(std::atan2(
        std::sin(est.v[2] - expected_yaw), std::cos(est.v[2] - expected_yaw)));
      return std::pair<double, double>(pos_err, yaw_err);
    };

  const auto err_comp = run_combined(true);
  const auto err_uncomp = run_combined(false);
  EXPECT_LT(err_comp.second, err_uncomp.second);
  EXPECT_LT(err_comp.first, 0.15);
  EXPECT_LT(err_comp.second, 0.12);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(0, nullptr);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
