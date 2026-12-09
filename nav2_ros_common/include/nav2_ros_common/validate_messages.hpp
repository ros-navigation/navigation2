// Copyright (c) 2024 GoesM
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


#ifndef  NAV2_ROS_COMMON__VALIDATE_MESSAGES_HPP_
#define  NAV2_ROS_COMMON__VALIDATE_MESSAGES_HPP_

#include <array>
#include <cmath>
#include <iostream>
#include <limits>

#include "geographic_msgs/msg/geo_pose.hpp"
#include "nav_msgs/msg/goals.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav2_msgs/action/assisted_teleop.hpp"
#include "nav2_msgs/action/back_up.hpp"
#include "nav2_msgs/action/compute_and_track_route.hpp"
#include "nav2_msgs/action/compute_path_through_poses.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/action/compute_route.hpp"
#include "nav2_msgs/action/dock_robot.hpp"
#include "nav2_msgs/action/drive_on_heading.hpp"
#include "nav2_msgs/action/dummy_behavior.hpp"
#include "nav2_msgs/action/follow_gps_waypoints.hpp"
#include "nav2_msgs/action/follow_object.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav2_msgs/action/follow_waypoints.hpp"
#include "nav2_msgs/action/navigate_through_poses.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/action/smooth_path.hpp"
#include "nav2_msgs/action/spin.hpp"
#include "nav2_msgs/action/undock_robot.hpp"
#include "nav2_msgs/action/wait.hpp"
#include "nav2_msgs/msg/circle_object.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_msgs/msg/costmap_filter_info.hpp"
#include "nav2_msgs/msg/costmap_meta_data.hpp"
#include "nav2_msgs/msg/costmap_update.hpp"
#include "nav2_msgs/msg/exclusion_zone_description.hpp"
#include "nav2_msgs/msg/polygon_object.hpp"
#include "nav2_msgs/msg/speed_limit.hpp"
#include "geometry_msgs/msg/point32.hpp"
#include "geometry_msgs/msg/polygon.hpp"
#include "geometry_msgs/msg/polygon_instance_stamped.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/twist_with_covariance.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "map_msgs/msg/occupancy_grid_update.hpp"
#include "nav2_msgs/srv/add_shapes.hpp"
#include "nav2_msgs/srv/clear_costmap_around_pose.hpp"
#include "nav2_msgs/srv/clear_costmap_around_robot.hpp"
#include "nav2_msgs/srv/clear_costmap_except_region.hpp"
#include "nav2_msgs/srv/dynamic_edges.hpp"
#include "nav2_msgs/srv/get_costs.hpp"
#include "nav2_msgs/srv/is_path_valid.hpp"
#include "nav2_msgs/srv/save_map.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/float32.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "sensor_msgs/msg/range.hpp"


// @brief Validation Check
//  Check received message is safe or not for the nav2-system
//  For each msg-type known in nav2, we could check it as following:
//  if(!validateMsg()) RCLCPP_ERROR(,"malformed msg. Rejecting.")
//
//  Workflow of validateMsg():
//     if here's a sub-msg-type in the received msg,
//        the content of sub-msg would be checked as sub-msg-type
//     then, check the whole received msg.
//
//  Following conditions are involved in check:
//     1> Value Check: to avoid damaged value like like `nan`, `INF`, empty string and so on
//     2> Logic Check: to avoid value with bad logic,
//             like the size of `map` should be equal to `height*width`
//     3> Any other needed condition could be joint here in future

namespace nav2
{


inline bool validateMsg(const double & num)
{
  /*  @brief double/float value check
   *  if here'a need to check message validation
   *  it should be avoid to use double value like `nan`, `inf`
   *  otherwise, we regard it as an invalid message
   */
  if (std::isinf(num)) {return false;}
  if (std::isnan(num)) {return false;}
  return true;
}

inline bool validateMsgInfValid(const double & num)
{
  /*  @brief validate a numeric value
   *  allowing positive infinity as a ranger sensor
   *  'beam no-return' value.
   *  @return true for finite values and positive infinity;
   *  false for NaN and negative infinity.
   */
  if (std::isnan(num)) {return false;}
  if (std::isinf(num) && num < 0.0) {return false;}
  return true;
}

const double MAX_COVARIANCE = 1e9;
const double MIN_COVARIANCE = 0;
const double MIN_MAP_RESOLUTION = 1e-6;
const double MAX_RANGE_FIELD_OF_VIEW = M_PI;

template<size_t N>
bool validateMsg(const std::array<double, N> & msg)
{
  /*  @brief value check for double-array
   *     like the field `covariance` used in the msg-type:
   *       geometry_msgs::msg::PoseWithCovarianceStamped
   */
  for (const auto & element : msg) {
    if (!validateMsg(element)) {return false;}

    if (std::abs(element) > MAX_COVARIANCE || element < MIN_COVARIANCE) {
      return false;
    }
  }

  return true;
}

constexpr int NANOSECONDS_PER_SECOND = 1e9;
inline bool validateMsg(const builtin_interfaces::msg::Time & msg)
{
  if (msg.nanosec >= NANOSECONDS_PER_SECOND) {
    return false;                                      // invalid nanosec-stamp
  }
  return true;
}

inline bool validateMsg(const std_msgs::msg::Float32 & msg)
{
  return validateMsg(msg.data);
}

inline bool validateMsg(const std_msgs::msg::Header & msg)
{
  //  check sub-type
  if (!validateMsg(msg.stamp)) {return false;}

  /*  @brief frame_id check
   *  if here'a need to check message validation
   *  it should at least have a non-empty frame_id
   *  otherwise, we regard it as an invalid message
   */
  if (msg.frame_id.empty()) {return false;}
  return true;
}

inline bool validateMsg(const geometry_msgs::msg::Point & msg)
{
  //  check sub-type
  if (!validateMsg(msg.x)) {return false;}
  if (!validateMsg(msg.y)) {return false;}
  if (!validateMsg(msg.z)) {return false;}
  return true;
}

const double epsilon = 1e-4;
inline bool validateMsg(const geometry_msgs::msg::Quaternion & msg)
{
  //  check sub-type
  if (!validateMsg(msg.x)) {return false;}
  if (!validateMsg(msg.y)) {return false;}
  if (!validateMsg(msg.z)) {return false;}
  if (!validateMsg(msg.w)) {return false;}

  if (abs(msg.x * msg.x + msg.y * msg.y + msg.z * msg.z + msg.w * msg.w - 1.0) >= epsilon) {
    return false;
  }

  return true;
}

inline bool validateMsg(const geometry_msgs::msg::Pose & msg)
{
  // check sub-type
  if (!validateMsg(msg.position)) {return false;}
  if (!validateMsg(msg.orientation)) {return false;}
  return true;
}

inline bool validateMsg(const geometry_msgs::msg::PoseStamped & msg)
{
  // check sub-type
  if (!validateMsg(msg.header)) {return false;}
  if (!validateMsg(msg.pose)) {return false;}
  return true;
}

inline bool validateMsg(const nav_msgs::msg::Path & msg)
{
  if (!validateMsg(msg.header)) {return false;}
  for (const auto & pose : msg.poses) {
    if (!validateMsg(pose.pose.position)) {return false;}

    // Some planners do not set an orientation, so the quaternion is not required to be
    // normalized here. Only reject components that are NaN or inf.
    const auto & q = pose.pose.orientation;
    if (!validateMsg(q.x) || !validateMsg(q.y) || !validateMsg(q.z) || !validateMsg(q.w)) {
      return false;
    }
  }
  return true;
}

inline bool validateMsg(const nav_msgs::msg::Goals & msg)
{
  // check sub-type
  if (!validateMsg(msg.header)) {return false;}
  if (msg.goals.empty()) {return false;}
  for (const auto & goal : msg.goals) {
    if (!validateMsg(goal)) {return false;}
  }
  return true;
}

inline bool validateMsg(const geometry_msgs::msg::PoseWithCovariance & msg)
{
  // check sub-type
  if (!validateMsg(msg.pose)) {return false;}
  if (!validateMsg(msg.covariance)) {return false;}

  return true;
}

inline bool validateMsg(const geometry_msgs::msg::PoseWithCovarianceStamped & msg)
{
  // check sub-type
  if (!validateMsg(msg.header)) {return false;}
  if (!validateMsg(msg.pose)) {return false;}
  if (!validateMsg(msg.pose.covariance)) {return false;}
  return true;
}


inline bool validateMsg(const nav2_msgs::msg::CostmapFilterInfo & msg)
{
  // The header is not checked: the frame that matters is the one on the filter mask,
  // and the info server publishes this message with an empty frame_id
  if (msg.filter_mask_topic.empty()) {return false;}
  if (!std::isfinite(msg.base) || !std::isfinite(msg.multiplier)) {return false;}
  return true;
}

inline bool validateMsg(const nav2_msgs::msg::SpeedLimit & msg)
{
  if (!validateMsg(msg.header)) {return false;}
  if (!std::isfinite(msg.speed_limit) || msg.speed_limit < 0.0) {return false;}
  if (msg.percentage && msg.speed_limit > 100.0) {return false;}
  return true;
}

inline bool validateMsg(const geometry_msgs::msg::Point32 & msg)
{
  if (!validateMsg(msg.x)) {return false;}
  if (!validateMsg(msg.y)) {return false;}
  if (!validateMsg(msg.z)) {return false;}
  return true;
}

inline bool validateMsg(const geometry_msgs::msg::Polygon & msg)
{
  if (msg.points.size() < 3) {return false;}
  for (const auto & point : msg.points) {
    if (!validateMsg(point)) {return false;}
  }
  return true;
}

inline bool validateMsg(const geometry_msgs::msg::PolygonStamped & msg)
{
  if (!validateMsg(msg.header)) {return false;}
  if (!validateMsg(msg.polygon)) {return false;}
  return true;
}

inline bool validateMsg(const geometry_msgs::msg::PolygonInstanceStamped & msg)
{
  if (!validateMsg(msg.header)) {return false;}
  if (!validateMsg(msg.polygon.polygon)) {return false;}
  return true;
}

inline bool validateMsg(const geometry_msgs::msg::Vector3 & msg)
{
  if (!validateMsg(msg.x)) {return false;}
  if (!validateMsg(msg.y)) {return false;}
  if (!validateMsg(msg.z)) {return false;}
  return true;
}

inline bool validateMsg(const geometry_msgs::msg::Twist & msg)
{
  if (!validateMsg(msg.linear)) {return false;}
  if (!validateMsg(msg.angular)) {return false;}
  return true;
}

inline bool validateMsg(const geometry_msgs::msg::TwistStamped & msg)
{
  // frame_id is not required: a velocity command may leave the header empty
  if (!validateMsg(msg.header.stamp)) {return false;}
  if (!validateMsg(msg.twist)) {return false;}
  return true;
}

inline bool validateMsg(const geometry_msgs::msg::TwistWithCovariance & msg)
{
  if (!validateMsg(msg.twist)) {return false;}
  if (!validateMsg(msg.covariance)) {return false;}
  return true;
}

inline bool validateMsg(const nav_msgs::msg::Odometry & msg)
{
  // Consumers only read the stamp and the twist, so the frames, pose and covariances
  // are not checked: velocity-only sources may leave them unset
  if (!validateMsg(msg.header.stamp)) {return false;}
  if (!validateMsg(msg.twist.twist)) {return false;}
  return true;
}

inline bool validateMsg(const nav2_msgs::msg::ExclusionZoneDescription & msg)
{
  if (msg.zone_name.empty()) {return false;}

  // only the fields that belong to the zone type are checked
  if (msg.type == "circle") {
    if (!validateMsg(msg.radius) || msg.radius <= 0.0) {return false;}
  } else if (msg.type == "polygon") {
    if (msg.points.size() < 3) {return false;}
    for (const auto & point : msg.points) {
      if (!validateMsg(point)) {return false;}
    }
  } else {
    return false;
  }

  if (std::isnan(msg.min_height) || std::isnan(msg.max_height)) {return false;}
  if (msg.min_height > msg.max_height) {return false;}

  if (!validateMsg(msg.transform_staleness_threshold) || msg.transform_staleness_threshold < 0.0) {
    return false;
  }

  return true;
}

inline bool validateMsg(const nav2_msgs::msg::CircleObject & msg)
{
  if (!validateMsg(msg.header.stamp)) {return false;}
  if (!validateMsg(msg.center)) {return false;}
  if (!validateMsg(msg.radius) || msg.radius < 0.0f) {return false;}
  return true;
}

inline bool validateMsg(const nav2_msgs::msg::PolygonObject & msg)
{
  if (!validateMsg(msg.header.stamp)) {return false;}
  if (msg.points.size() < 3) {return false;}
  for (const auto & point : msg.points) {
    if (!validateMsg(point)) {return false;}
  }
  return true;
}

inline bool validateMsg(const nav2_msgs::srv::AddShapes::Request & msg)
{
  for (const auto & polygon : msg.polygons) {
    if (!validateMsg(polygon)) {return false;}
  }
  for (const auto & circle : msg.circles) {
    if (!validateMsg(circle)) {return false;}
  }
  return true;
}

inline bool validateMsg(const nav2_msgs::srv::DynamicEdges::Request & msg)
{
  for (const auto & edge : msg.adjust_edges) {
    if (!validateMsg(edge.cost) || edge.cost < 0.0f) {return false;}
  }
  return true;
}

inline bool validateMsg(const nav2_msgs::srv::IsPathValid::Request & msg)
{
  return validateMsg(msg.path);
}

inline bool validateMsg(const nav2_msgs::action::ComputePathToPose::Goal & msg)
{
  if (!validateMsg(msg.goal)) {return false;}

  // the start pose is only used when use_start is true
  if (msg.use_start && !validateMsg(msg.start)) {return false;}

  for (const auto & viapoint : msg.viapoints) {
    if (!validateMsg(viapoint)) {return false;}
  }
  return true;
}

inline bool validateMsg(const nav2_msgs::action::ComputePathThroughPoses::Goal & msg)
{
  if (!validateMsg(msg.goals)) {return false;}

  // the start pose is only used when use_start is true
  if (msg.use_start && !validateMsg(msg.start)) {return false;}

  return true;
}

inline bool validateMsg(const nav2_msgs::action::FollowPath::Goal & msg)
{
  return validateMsg(msg.path);
}

inline bool validateMsg(const nav2_msgs::action::SmoothPath::Goal & msg)
{
  if (!validateMsg(msg.path)) {return false;}
  if (msg.max_smoothing_duration.sec < 0) {return false;}
  if (msg.max_smoothing_duration.nanosec >= NANOSECONDS_PER_SECOND) {return false;}
  return true;
}

inline bool validateMsg(const nav2_msgs::action::NavigateToPose::Goal & msg)
{
  return validateMsg(msg.pose);
}

inline bool validateMsg(const nav2_msgs::action::NavigateThroughPoses::Goal & msg)
{
  return validateMsg(msg.poses);
}

inline bool validateMsg(const nav2_msgs::action::Spin::Goal & msg)
{
  if (!validateMsg(msg.target_yaw)) {return false;}
  if (msg.time_allowance.sec < 0) {return false;}
  if (msg.time_allowance.nanosec >= NANOSECONDS_PER_SECOND) {return false;}
  return true;
}

inline bool validateMsg(const nav2_msgs::action::BackUp::Goal & msg)
{
  if (!validateMsg(msg.target.x) || !validateMsg(msg.target.y) ||
    !validateMsg(msg.target.z))
  {
    return false;
  }
  if (!validateMsg(msg.speed)) {return false;}
  if (msg.time_allowance.sec < 0) {return false;}
  if (msg.time_allowance.nanosec >= NANOSECONDS_PER_SECOND) {return false;}
  return true;
}

inline bool validateMsg(const nav2_msgs::action::DriveOnHeading::Goal & msg)
{
  if (!validateMsg(msg.target.x) || !validateMsg(msg.target.y) ||
    !validateMsg(msg.target.z))
  {
    return false;
  }
  if (!validateMsg(msg.speed)) {return false;}
  if (msg.time_allowance.sec < 0) {return false;}
  if (msg.time_allowance.nanosec >= NANOSECONDS_PER_SECOND) {return false;}
  return true;
}

inline bool validateMsg(const nav2_msgs::action::Wait::Goal & msg)
{
  if (msg.time.sec < 0) {return false;}
  if (msg.time.nanosec >= NANOSECONDS_PER_SECOND) {return false;}
  return true;
}

inline bool validateMsg(const nav2_msgs::action::AssistedTeleop::Goal & msg)
{
  if (msg.time_allowance.sec < 0) {return false;}
  if (msg.time_allowance.nanosec >= NANOSECONDS_PER_SECOND) {return false;}
  return true;
}

// The command is a free-form string, so there is nothing to validate
inline bool validateMsg(const nav2_msgs::action::DummyBehavior::Goal & /*msg*/)
{
  return true;
}

inline bool validateMsg(const nav2_msgs::action::FollowWaypoints::Goal & msg)
{
  if (msg.poses.empty()) {return false;}
  if (msg.goal_index >= msg.poses.size()) {return false;}
  for (const auto & pose : msg.poses) {
    if (!validateMsg(pose)) {return false;}
  }
  return true;
}

inline bool validateMsg(const nav2_msgs::action::FollowGPSWaypoints::Goal & msg)
{
  if (msg.gps_poses.empty()) {return false;}
  // Waypoints that fail conversion are skipped later, so the follower re-checks the index
  if (msg.goal_index >= msg.gps_poses.size()) {return false;}
  for (const auto & pose : msg.gps_poses) {
    const auto & p = pose.position;
    if (!validateMsg(p.latitude) || p.latitude < -90.0 || p.latitude > 90.0) {return false;}
    if (!validateMsg(p.longitude) || p.longitude < -180.0 || p.longitude > 180.0) {return false;}
    // altitude is NaN when unknown, but never inf
    if (std::isinf(p.altitude)) {return false;}
    // the orientation is copied into a NavigateToPose goal, so it must be a unit quaternion
    if (!validateMsg(pose.orientation)) {return false;}
  }
  return true;
}

inline bool validateMsg(const nav2_msgs::action::DockRobot::Goal & msg)
{
  // the dock pose is only used when not looking the dock up by id
  if (!msg.use_dock_id && !validateMsg(msg.dock_pose)) {return false;}
  if (!validateMsg(msg.max_staging_time) || msg.max_staging_time < 0.0f) {return false;}
  return true;
}

inline bool validateMsg(const nav2_msgs::action::UndockRobot::Goal & msg)
{
  return validateMsg(msg.max_undocking_time) && msg.max_undocking_time >= 0.0f;
}

inline bool validateMsg(const nav2_msgs::action::FollowObject::Goal & msg)
{
  // a zero duration means no timeout
  if (msg.max_duration.sec < 0) {return false;}
  if (msg.max_duration.nanosec >= NANOSECONDS_PER_SECOND) {return false;}
  return true;
}

// ComputeRoute and ComputeAndTrackRoute share the same goal fields
template<typename RouteGoalT>
inline bool validateRouteGoal(const RouteGoalT & msg)
{
  // The ids are looked up in the graph by the server and the poses are ignored
  if (!msg.use_poses) {return true;}

  if (!validateMsg(msg.goal.header)) {return false;}
  if (!validateMsg(msg.goal.pose.position)) {return false;}

  // The start pose is only used when use_start is true, otherwise it comes from TF
  if (msg.use_start) {
    if (!validateMsg(msg.start.header)) {return false;}
    if (!validateMsg(msg.start.pose.position)) {return false;}
  }

  // The orientation is ignored: only the positions are used to find the nearest graph nodes.
  return true;
}

inline bool validateMsg(const nav2_msgs::action::ComputeRoute::Goal & msg)
{
  return validateRouteGoal(msg);
}

inline bool validateMsg(const nav2_msgs::action::ComputeAndTrackRoute::Goal & msg)
{
  return validateRouteGoal(msg);
}

inline bool validateMsg(const nav2_msgs::srv::SaveMap::Request & msg)
{
  if (!validateMsg(msg.free_thresh) || !validateMsg(msg.occupied_thresh)) {return false;}
  if (msg.free_thresh < 0.0f || msg.free_thresh > 1.0f) {return false;}
  if (msg.occupied_thresh < 0.0f || msg.occupied_thresh > 1.0f) {return false;}
  return true;
}

inline bool validateMsg(const nav2_msgs::srv::GetCosts::Request & msg)
{
  for (const auto & pose : msg.poses) {
    if (!validateMsg(pose.header)) {return false;}
    if (!validateMsg(pose.pose.position)) {return false;}
  }

  // The orientation is ignored: it does not matter for the cost lookup.
  return true;
}

inline bool validateMsg(const nav2_msgs::srv::ClearCostmapAroundPose::Request & msg)
{
  if (!validateMsg(msg.pose.header)) {return false;}
  if (!validateMsg(msg.pose.pose.position)) {return false;}

  // The orientation is ignored: only the position is used to place the clearing area.

  if (!validateMsg(msg.reset_distance) || msg.reset_distance < 0.0) {return false;}
  return true;
}

inline bool validateMsg(const nav2_msgs::srv::ClearCostmapAroundRobot::Request & msg)
{
  if (!validateMsg(msg.reset_distance) || msg.reset_distance < 0.0f) {return false;}
  return true;
}

inline bool validateMsg(const nav2_msgs::srv::ClearCostmapExceptRegion::Request & msg)
{
  if (!validateMsg(msg.reset_distance) || msg.reset_distance < 0.0f) {return false;}
  return true;
}

// Function to verify map meta information
inline bool validateMsg(const nav_msgs::msg::MapMetaData & msg)
{
  // check sub-type
  if (!validateMsg(msg.origin)) {return false;}
  if (!validateMsg(msg.resolution)) {return false;}

  if (msg.resolution < MIN_MAP_RESOLUTION) {return false;}

  // logic check
  // 1> we don't need an empty map
  if (msg.height == 0 || msg.width == 0) {return false;}
  return true;
}

// for msg-type like map, costmap and others as `OccupancyGrid`
inline bool validateMsg(const nav_msgs::msg::OccupancyGrid & msg)
{
  // check sub-type
  if (!validateMsg(msg.header)) {return false;}
  // msg.data :  @todo any check for it ?
  if (!validateMsg(msg.info)) {return false;}

  if (msg.info.width > INT16_MAX || msg.info.height > INT16_MAX) {
    // avoid overflow in nav2_amcl::convertMap()
    // because map_t size_x and size_y are int
    return false;
  }

  if (msg.info.width != 0 &&
    msg.info.height > std::numeric_limits<uint32_t>::max() / msg.info.width)
  {
    // avoid overflow msg.info.width * msg.info.height in nav2_amcl::convertMap()
    return false;
  }
  const uint32_t num_cells = msg.info.width * msg.info.height;

  // check logic
  if (msg.data.size() != static_cast<size_t>(num_cells)) {
    return false;                                                          // check map-size
  }

  return true;
}

// for partial map updates as `OccupancyGridUpdate`
inline bool validateMsg(const map_msgs::msg::OccupancyGridUpdate & msg)
{
  // check sub-type
  if (!validateMsg(msg.header)) {return false;}

  // check logic
  if (msg.data.size() != static_cast<size_t>(msg.width) * msg.height) {
    return false;  // check update-size
  }

  // value check: x/y are int32, negative origin is invalid
  if (msg.x < 0 || msg.y < 0) {return false;}

  if (msg.x > INT16_MAX || msg.y > INT16_MAX ||
    msg.width > INT16_MAX || msg.height > INT16_MAX)
  {
    // avoid integer overflow in StaticLayer::incomingUpdate()
    return false;
  }

  if (msg.width != 0 &&
    msg.height > std::numeric_limits<uint32_t>::max() / msg.width)
  {
    // avoid overflow msg.width * msg.height in StaticLayer::incomingUpdate()
    return false;
  }

  return true;
}

inline bool validateMsg(const sensor_msgs::msg::Range & msg)
{
  if (!validateMsg(msg.header)) {return false;}
  if (!validateMsg(static_cast<double>(msg.field_of_view))) {return false;}
  if (!validateMsg(static_cast<double>(msg.min_range))) {return false;}
  if (!validateMsg(static_cast<double>(msg.max_range))) {return false;}
  if (!validateMsgInfValid(static_cast<double>(msg.range))) {return false;}

  if (msg.field_of_view <= 0.0 || msg.field_of_view > MAX_RANGE_FIELD_OF_VIEW) {
    return false;
  }

  if (msg.min_range < 0.0 || msg.max_range <= msg.min_range) {
    return false;
  }

  return true;
}

inline bool validateMsg(const nav2_msgs::msg::CostmapMetaData & msg)
{
  if (!validateMsg(msg.origin)) {return false;}
  if (!validateMsg(msg.resolution)) {return false;}

  if (msg.resolution < MIN_MAP_RESOLUTION) {return false;}
  if (msg.size_x == 0 || msg.size_y == 0) {return false;}

  return true;
}

inline bool validateMsg(const nav2_msgs::msg::Costmap & msg)
{
  if (!validateMsg(msg.header)) {return false;}
  if (!validateMsg(msg.metadata)) {return false;}

  if (msg.metadata.size_x != 0 &&
    msg.metadata.size_y > std::numeric_limits<uint32_t>::max() / msg.metadata.size_x)
  {
    return false;
  }
  const uint32_t num_cells = msg.metadata.size_x * msg.metadata.size_y;

  if (msg.data.size() != static_cast<size_t>(num_cells)) {
    return false;
  }

  return true;
}

inline bool validateMsg(const nav2_msgs::msg::CostmapUpdate & msg)
{
  if (!validateMsg(msg.header)) {return false;}
  if (msg.size_x == 0 || msg.size_y == 0) {return false;}
  if (msg.data.size() != static_cast<size_t>(msg.size_x) * msg.size_y) {
    return false;
  }

  return true;
}

inline bool validateMsg(const sensor_msgs::msg::BatteryState & msg)
{
  // frame_id is not required: drivers commonly leave the header frame empty
  if (!validateMsg(msg.header.stamp)) {return false;}

  // NaN means "unknown" in this message, so only infinite values are rejected
  if (std::isinf(msg.voltage) || std::isinf(msg.current) || std::isinf(msg.percentage)) {
    return false;
  }

  // when known, voltage and percentage cannot be negative
  if (!std::isnan(msg.voltage) && msg.voltage < 0.0f) {return false;}
  if (!std::isnan(msg.percentage) && msg.percentage < 0.0f) {return false;}

  return true;
}

inline bool validateMsg(const sensor_msgs::msg::Image & msg)
{
  // frame_id is not required: the consumer only saves the pixels to disk
  if (!validateMsg(msg.header.stamp)) {return false;}
  if (msg.height == 0 || msg.width == 0) {return false;}
  if (msg.encoding.empty()) {return false;}
  if (msg.step < msg.width) {return false;}
  if (msg.data.size() != static_cast<uint64_t>(msg.step) * msg.height) {return false;}
  return true;
}

inline bool validateMsg(const sensor_msgs::msg::JointState & msg)
{
  // frame_id is not required: joint states are not expressed in a frame
  if (!validateMsg(msg.header.stamp)) {return false;}

  // position, velocity and effort are each either empty or have one value per joint name
  const size_t joints = msg.name.size();
  if (!msg.position.empty() && msg.position.size() != joints) {return false;}
  if (!msg.velocity.empty() && msg.velocity.size() != joints) {return false;}
  if (!msg.effort.empty() && msg.effort.size() != joints) {return false;}

  return true;
}

inline bool validateMsg(const sensor_msgs::msg::LaserScan & msg)
{
  if (!validateMsg(msg.header)) {return false;}
  if (!std::isfinite(msg.angle_min)) {return false;}
  if (!std::isfinite(msg.angle_max)) {return false;}
  if (msg.angle_min >= msg.angle_max) {return false;}
  if (!std::isfinite(msg.angle_increment)) {return false;}
  if (msg.angle_increment == 0.0f) {return false;}
  float intervals = (msg.angle_max - msg.angle_min) / msg.angle_increment;
  if (!std::isfinite(intervals)) {return false;}
  if (msg.ranges.empty()) {return false;}
  const size_t n = std::round(intervals);
  if (msg.ranges.size() - 1 != n && msg.ranges.size() != n) {return false;}
  if (!std::isfinite(msg.time_increment)) {return false;}
  if (msg.time_increment < 0.0f) {return false;}
  if (std::isnan(msg.range_min)) {return false;}
  if (msg.range_min < 0.0f) {return false;}
  if (std::isnan(msg.range_max)) {return false;}
  if (msg.range_max <= msg.range_min) {return false;}
  if (!msg.intensities.empty() && msg.intensities.size() != msg.ranges.size()) {return false;}
  if (!std::isfinite(msg.scan_time)) {return false;}
  if (msg.scan_time < 0.0f) {return false;}

  return true;
}


inline bool validateMsg(const sensor_msgs::msg::PointCloud2 & msg)
{
  if (!validateMsg(msg.header)) {return false;}
  if (msg.height == 0) {return false;}
  if (msg.width == 0) {return false;}
  const uint64_t row_size = static_cast<uint64_t>(msg.width) * msg.point_step;
  if (msg.row_step < row_size) {return false;}  // allow padding

  if (msg.point_step == 0) {return false;}
  if (msg.data.size() != static_cast<uint64_t>(msg.row_step) * msg.height) {return false;}

  return true;
}

}  //  namespace nav2

#endif  // NAV2_ROS_COMMON__VALIDATE_MESSAGES_HPP_
