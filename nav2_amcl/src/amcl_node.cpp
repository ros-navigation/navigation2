/*
 *  Copyright (c) 2008, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  This library is free software; you can redistribute it and/or
 *  modify it under the terms of the GNU Lesser General Public
 *  License as published by the Free Software Foundation; either
 *  version 2.1 of the License, or (at your option) any later version.
 *
 *  This library is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 *  Lesser General Public License for more details.
 *
 *  You should have received a copy of the GNU Lesser General Public
 *  License along with this library; if not, see <https://www.gnu.org/licenses/>.
 *
 */

/* Author: Brian Gerkey */

#include "nav2_amcl/amcl_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <iomanip>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "nav2_ros_common/transform_manager.hpp"
#include "nav2_amcl/angleutils.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_amcl/pf/pf.hpp"
#include "nav2_util/string_utils.hpp"
#include "nav2_amcl/sensors/laser/laser.hpp"
#include "rclcpp/node_options.hpp"
#include "tf2/convert.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "nav2_ros_common/message_filter.hpp"

#include "nav2_amcl/portable_utils.hpp"
#include "nav2_ros_common/validate_messages.hpp"

using rcl_interfaces::msg::ParameterType;
using namespace std::chrono_literals;

namespace nav2_amcl
{
using nav2_util::geometry_utils::orientationAroundZAxis;

AmclNode::AmclNode(const rclcpp::NodeOptions & options)
: nav2::LifecycleNode("amcl", "", options)
{
  RCLCPP_INFO(get_logger(), "Creating");
  init_pose_[0] = 0.0;
  init_pose_[1] = 0.0;
  init_pose_[2] = 0.0;
  init_cov_[0] = 0.0;
  init_cov_[1] = 0.0;
  init_cov_[2] = 0.0;
}

AmclNode::~AmclNode()
{
  motion_model_.reset();
}

nav2::CallbackReturn
AmclNode::on_configure(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Configuring");
  callback_group_ = create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive, false);
  initParameters();
  initTransforms();
  initParticleFilter();
  initLaserScan();
  initMessageFilters();
  initPubSub();
  initServices();
  initOdometry();
  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_callback_group(callback_group_, get_node_base_interface());
  executor_thread_ = std::make_unique<nav2::NodeThread>(executor_);
  return nav2::CallbackReturn::SUCCESS;
}

nav2::CallbackReturn
AmclNode::on_activate(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Activating");

  // Lifecycle publishers must be explicitly activated
  pose_pub_->on_activate();
  particle_cloud_pub_->on_activate();

  first_pose_sent_ = false;

  // Keep track of whether we're in the active state. We won't
  // process incoming callbacks until we are
  active_ = true;

  if (set_initial_pose_) {
    // ROS parameters take priority over saved pose file
    if (initialize_at_saved_pose_) {
      std::ifstream file(saved_pose_filepath_);
      if (file.is_open()) {
        RCLCPP_WARN(
          get_logger(),
          "Both initial_pose parameters and saved pose file exist. Using ROS parameters.");
        file.close();
      }
    }
    auto msg = std::make_shared<geometry_msgs::msg::PoseWithCovarianceStamped>();

    msg->header.stamp = now();
    msg->header.frame_id = global_frame_id_;
    msg->pose.pose.position.x = initial_pose_x_;
    msg->pose.pose.position.y = initial_pose_y_;
    msg->pose.pose.position.z = initial_pose_z_;
    msg->pose.pose.orientation = orientationAroundZAxis(initial_pose_yaw_);

    initialPoseReceived(msg);
  } else if (initialize_at_saved_pose_) {
    geometry_msgs::msg::PoseWithCovarianceStamped saved_pose;
    if (loadPoseFromFile(saved_pose)) {
      auto msg = std::make_shared<geometry_msgs::msg::PoseWithCovarianceStamped>(saved_pose);
      initialPoseReceived(msg);
    } else {
      RCLCPP_WARN(
        get_logger(),
        "initialize_at_saved_pose is true but no saved pose file found at: %s",
        saved_pose_filepath_.c_str());
      return nav2::CallbackReturn::FAILURE;
    }
  } else if (init_pose_received_on_inactive) {
    handleInitialPose(last_published_pose_);
  }

  // Create pose save timer if save_pose_rate > 0
  if (save_pose_rate_ > 0.0) {
    save_pose_timer_ = this->create_timer(
      std::chrono::duration<double>(1.0 / save_pose_rate_),
      std::bind(&AmclNode::savePoseTimerCallback, this));
  }

  auto node = shared_from_this();
  // Add callback for dynamic parameters
  post_set_params_handler_ = node->add_post_set_parameters_callback(
    std::bind(
      &AmclNode::updateParametersCallback,
      this, std::placeholders::_1));
  on_set_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(
      &AmclNode::validateParameterUpdatesCallback,
      this, std::placeholders::_1));

  // create bond connection
  createBond();

  return nav2::CallbackReturn::SUCCESS;
}

nav2::CallbackReturn
AmclNode::on_deactivate(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Deactivating");

  {
    // Wait for in-flight scan processing before deactivating its resources.
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    active_ = false;
  }

  // Lifecycle publishers must be explicitly deactivated
  pose_pub_->on_deactivate();
  particle_cloud_pub_->on_deactivate();

  // Stop pose save timer
  if (save_pose_timer_) {
    save_pose_timer_->cancel();
    save_pose_timer_.reset();
  }

  // shutdown and reset dynamic parameter handler
  remove_post_set_parameters_callback(post_set_params_handler_.get());
  post_set_params_handler_.reset();
  remove_on_set_parameters_callback(on_set_params_handler_.get());
  on_set_params_handler_.reset();

  // destroy bond connection
  destroyBond();

  return nav2::CallbackReturn::SUCCESS;
}

nav2::CallbackReturn
AmclNode::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Cleaning up");

  executor_thread_.reset();

  // Get rid of the inputs first (services and message filter input), so we
  // don't continue to process incoming messages
  global_loc_srv_.reset();
  initial_guess_srv_.reset();
  nomotion_update_srv_.reset();
  initial_pose_sub_.reset();
  laser_scan_connection_.disconnect();
  transform_manager_.reset();
  laser_scan_filter_.reset();
  laser_scan_sub_.reset();

  // Map
  map_sub_.reset();  //  map_sub_ may access map_, so it should be reset earlier
  if (map_ != NULL) {
    map_free(map_);
    map_ = nullptr;
  }
  first_map_received_ = false;
  free_space_indices.resize(0);

  // PubSub
  pose_pub_.reset();
  particle_cloud_pub_.reset();

  // Odometry
  motion_model_.reset();

  // Particle Filter
  pf_free(pf_);
  pf_ = nullptr;

  // Laser Scan
  lasers_.clear();
  lasers_update_.clear();
  frame_to_laser_.clear();
  force_update_ = true;

  // Do not persist an uninitialized pose over configured parameters.
  if (set_initial_pose_ && initial_pose_is_known_) {
    set_parameter(
      rclcpp::Parameter(
        "initial_pose.x",
        rclcpp::ParameterValue(last_published_pose_.pose.pose.position.x)));
    set_parameter(
      rclcpp::Parameter(
        "initial_pose.y",
        rclcpp::ParameterValue(last_published_pose_.pose.pose.position.y)));
    set_parameter(
      rclcpp::Parameter(
        "initial_pose.z",
        rclcpp::ParameterValue(last_published_pose_.pose.pose.position.z)));
    set_parameter(
      rclcpp::Parameter(
        "initial_pose.yaw",
        rclcpp::ParameterValue(tf2::getYaw(last_published_pose_.pose.pose.orientation))));
  }

  return nav2::CallbackReturn::SUCCESS;
}

nav2::CallbackReturn
AmclNode::on_shutdown(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Shutting down");
  return nav2::CallbackReturn::SUCCESS;
}

bool
AmclNode::checkElapsedTime(std::chrono::seconds check_interval, rclcpp::Time last_time)
{
  rclcpp::Duration elapsed_time = now() - last_time;
  if (elapsed_time.nanoseconds() * 1e-9 > check_interval.count()) {
    return true;
  }
  return false;
}

#if NEW_UNIFORM_SAMPLING
std::vector<AmclNode::Point2D> AmclNode::free_space_indices;
#endif

bool
AmclNode::getOdomPose(
  geometry_msgs::msg::PoseStamped & odom_pose,
  double & x, double & y, double & yaw,
  const rclcpp::Time & sensor_timestamp, const std::string & frame_id)
{
  // Get the robot's pose at the sensor timestamp.
  std::string tf_error;
  const auto odom_pose_result = transform_manager_->getStampedPose(
    odom_frame_id_, frame_id, sensor_timestamp, 0.0, &tf_error);
  if (!odom_pose_result) {
    ++scan_error_count_;
    if (scan_error_count_ % 20 == 0) {
      RCLCPP_ERROR(
        get_logger(), "(%d) consecutive laser scan transforms failed: (%s)",
        scan_error_count_, tf_error.c_str());
    }
    return false;
  }
  odom_pose = *odom_pose_result;

  scan_error_count_ = 0;  // reset since we got a good transform
  x = odom_pose.pose.position.x;
  y = odom_pose.pose.position.y;
  yaw = tf2::getYaw(odom_pose.pose.orientation);

  return true;
}

pf_vector_t
AmclNode::uniformPoseGenerator(void * arg)
{
  map_t * map = reinterpret_cast<map_t *>(arg);

#if NEW_UNIFORM_SAMPLING
  unsigned int rand_index = drand48() * free_space_indices.size();
  AmclNode::Point2D free_point = free_space_indices[rand_index];
  pf_vector_t p;
  p.v[0] = MAP_WXGX(map, free_point.x);
  p.v[1] = MAP_WYGY(map, free_point.y);
  p.v[2] = drand48() * 2 * M_PI - M_PI;
#else
  double min_x, max_x, min_y, max_y;

  min_x = (map->size_x * map->scale) / 2.0 - map->origin_x;
  max_x = (map->size_x * map->scale) / 2.0 + map->origin_x;
  min_y = (map->size_y * map->scale) / 2.0 - map->origin_y;
  max_y = (map->size_y * map->scale) / 2.0 + map->origin_y;

  pf_vector_t p;

  RCLCPP_DEBUG(get_logger(), "Generating new uniform sample");
  for (;; ) {
    p.v[0] = min_x + drand48() * (max_x - min_x);
    p.v[1] = min_y + drand48() * (max_y - min_y);
    p.v[2] = drand48() * 2 * M_PI - M_PI;
    // Check that it's a free cell
    int i, j;
    i = MAP_GXWX(map, p.v[0]);
    j = MAP_GYWY(map, p.v[1]);
    if (MAP_VALID(map, i, j) && (map->cells[MAP_INDEX(map, i, j)].occ_state == -1)) {
      break;
    }
  }
#endif
  return p;
}

void
AmclNode::globalLocalizationCallback(
  const std::shared_ptr<rmw_request_id_t>/*request_header*/,
  const std::shared_ptr<std_srvs::srv::Empty::Request>/*req*/,
  std::shared_ptr<std_srvs::srv::Empty::Response>/*res*/)
{
  std::lock_guard<std::recursive_mutex> cfl(mutex_);

  if (!map_) {
    RCLCPP_ERROR(get_logger(), "Cannot initialize globally before a map is received");
    return;
  }

  RCLCPP_INFO(get_logger(), "Initializing with uniform distribution");

  pf_init_model(
    pf_, (pf_init_model_fn_t)AmclNode::uniformPoseGenerator,
    reinterpret_cast<void *>(map_));
  RCLCPP_INFO(get_logger(), "Global initialisation done!");
  initial_pose_is_known_ = true;
  pf_init_ = false;
}

void
AmclNode::initialPoseReceivedSrv(
  const std::shared_ptr<rmw_request_id_t>/*request_header*/,
  const std::shared_ptr<nav2_msgs::srv::SetInitialPose::Request> req,
  std::shared_ptr<nav2_msgs::srv::SetInitialPose::Response>/*res*/)
{
  initialPoseReceived(std::make_shared<geometry_msgs::msg::PoseWithCovarianceStamped>(req->pose));
}

// force nomotion updates (amcl updating without requiring motion)
void
AmclNode::nomotionUpdateCallback(
  const std::shared_ptr<rmw_request_id_t>/*request_header*/,
  const std::shared_ptr<std_srvs::srv::Empty::Request>/*req*/,
  std::shared_ptr<std_srvs::srv::Empty::Response>/*res*/)
{
  RCLCPP_INFO(get_logger(), "Requesting no-motion update");
  force_update_ = true;
}

void
AmclNode::initialPoseReceived(
  const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr & msg)
{
  std::lock_guard<std::recursive_mutex> cfl(mutex_);

  RCLCPP_INFO(get_logger(), "initialPoseReceived");

  if (!nav2::validateMsg(*msg)) {
    RCLCPP_ERROR(get_logger(), "Received initialpose message is malformed. Rejecting.");
    return;
  }
  if (msg->header.frame_id != global_frame_id_) {
    RCLCPP_WARN(
      get_logger(),
      "Ignoring initial pose in frame \"%s\"; initial poses must be in the global frame, \"%s\"",
      msg->header.frame_id.c_str(),
      global_frame_id_.c_str());
    return;
  }
  if (first_map_received_) {
    const int map_x = MAP_GXWX(map_, msg->pose.pose.position.x);
    const int map_y = MAP_GYWY(map_, msg->pose.pose.position.y);
    if (!MAP_VALID(map_, map_x, map_y)) {
      RCLCPP_ERROR(
        get_logger(), "Received initialpose from message is out of the size of map. Rejecting.");
      return;
    }
  }

  // Overriding last published pose to initial pose
  last_published_pose_ = *msg;

  if (!active_) {
    init_pose_received_on_inactive = true;
    RCLCPP_WARN(
      get_logger(), "Received initial pose request, "
      "but AMCL is not yet in the active state");
    return;
  }
  handleInitialPose(last_published_pose_);
}

void
AmclNode::handleInitialPose(geometry_msgs::msg::PoseWithCovarianceStamped & msg)
{
  std::lock_guard<std::recursive_mutex> cfl(mutex_);
  // In case the client sent us a pose estimate in the past, integrate the
  // intervening odometric change.
  geometry_msgs::msg::TransformStamped tx_odom;

  rclcpp::Time rclcpp_time = now();

  // Check if the transform is available
  std::string tx_odom_result_error;
  const auto tx_odom_result = transform_manager_->getStampedTransform(
    base_frame_id_, rclcpp::Time(msg.header.stamp), base_frame_id_, rclcpp_time,
    odom_frame_id_, 0.0, &tx_odom_result_error);
  if (!tx_odom_result) {
    // If we've never sent a transform, then this is normal, because the
    // global_frame_id_ frame doesn't exist.  We only care about in-time
    // transformation for on-the-move pose-setting, so ignoring this
    // startup condition doesn't really cost us anything.
    if (sent_first_transform_) {
      RCLCPP_WARN(get_logger(), "Failed to transform initial pose in time (%s)",
          tx_odom_result_error.c_str());
    }
    tf2::impl::Converter<false, true>::convert(tf2::Transform::getIdentity(), tx_odom.transform);
  } else {
    tx_odom = *tx_odom_result;
  }

  tf2::Transform tx_odom_tf2;
  tf2::impl::Converter<true, false>::convert(tx_odom.transform, tx_odom_tf2);

  tf2::Transform pose_old;
  tf2::impl::Converter<true, false>::convert(msg.pose.pose, pose_old);

  tf2::Transform pose_new = pose_old * tx_odom_tf2;

  // Transform into the global frame

  RCLCPP_INFO(
    get_logger(), "Setting pose (%.6f): %.3f %.3f %.3f",
    now().nanoseconds() * 1e-9,
    pose_new.getOrigin().x(),
    pose_new.getOrigin().y(),
    tf2::getYaw(pose_new.getRotation()));

  // Re-initialize the filter
  pf_vector_t pf_init_pose_mean = pf_vector_zero();
  pf_init_pose_mean.v[0] = pose_new.getOrigin().x();
  pf_init_pose_mean.v[1] = pose_new.getOrigin().y();
  pf_init_pose_mean.v[2] = tf2::getYaw(pose_new.getRotation());

  pf_matrix_t pf_init_pose_cov = pf_matrix_zero();
  // Copy in the covariance, converting from 6-D to 3-D
  for (int i = 0; i < 2; i++) {
    for (int j = 0; j < 2; j++) {
      pf_init_pose_cov.m[i][j] = msg.pose.covariance[6 * i + j];
    }
  }

  pf_init_pose_cov.m[2][2] = msg.pose.covariance[6 * 5 + 5];

  pf_init(pf_, pf_init_pose_mean, pf_init_pose_cov);
  pf_init_ = false;
  init_pose_received_on_inactive = false;
  initial_pose_is_known_ = true;
}

void
AmclNode::laserReceived(sensor_msgs::msg::LaserScan::ConstSharedPtr laser_scan)
{
  std::lock_guard<std::recursive_mutex> cfl(mutex_);

  // Since the sensor data is continually being published by the simulator or robot,
  // we don't want our callbacks to fire until we're in the active state
  if (!active_) {return;}

  if (!nav2::validateMsg(*laser_scan)) {
    RCLCPP_ERROR(get_logger(), "Received laser scan message is malformed. Rejecting.");
    return;
  }

  if (!first_map_received_) {
    if (checkElapsedTime(2s, last_time_printed_msg_)) {
      RCLCPP_WARN(get_logger(), "Waiting for map....");
      last_time_printed_msg_ = now();
    }
    return;
  }

  std::string laser_scan_frame_id = laser_scan->header.frame_id;
  last_laser_received_ts_ = now();
  int laser_index = -1;
  geometry_msgs::msg::PoseStamped laser_pose;

  // Do we have the base->base_laser Tx yet?
  if (frame_to_laser_.find(laser_scan_frame_id) == frame_to_laser_.end()) {
    if (!addNewScanner(laser_index, laser_scan, laser_scan_frame_id, laser_pose)) {
      return;  // could not find transform
    }
  } else {
    // we have the laser pose, retrieve laser index
    laser_index = frame_to_laser_[laser_scan->header.frame_id];
  }

  // Where was the robot when this scan was taken?
  pf_vector_t pose;
  if (!getOdomPose(
      latest_odom_pose_, pose.v[0], pose.v[1], pose.v[2],
      laser_scan->header.stamp, base_frame_id_))
  {
    RCLCPP_ERROR(get_logger(), "Couldn't determine robot's pose associated with laser scan");
    return;
  }

  pf_vector_t delta = pf_vector_zero();
  bool force_publication = false;
  if (!pf_init_) {
    // Pose at last filter update
    pf_odom_pose_ = pose;
    pf_init_ = true;

    for (unsigned int i = 0; i < lasers_update_.size(); i++) {
      lasers_update_[i] = true;
    }

    force_publication = true;
    resample_count_ = 0;
  } else {
    // Set the laser update flags
    if (shouldUpdateFilter(pose, delta)) {
      for (unsigned int i = 0; i < lasers_update_.size(); i++) {
        lasers_update_[i] = true;
      }
    }
    if (lasers_update_[laser_index]) {
      motion_model_->odometryUpdate(pf_, pose, delta);
    }
    force_update_ = false;
  }

  bool resampled = false;

  // If the robot has moved, update the filter
  if (lasers_update_[laser_index]) {
    updateFilter(laser_index, laser_scan, pose);

    // Resample the particles
    if (!(++resample_count_ % resample_interval_)) {
      pf_update_resample(pf_, reinterpret_cast<void *>(map_));
      resampled = true;
    }

    pf_sample_set_t * set = pf_->sets + pf_->current_set;
    RCLCPP_DEBUG(get_logger(), "Num samples: %d\n", set->sample_count);

    if (!force_update_) {
      publishParticleCloud(set);
    }
  }
  if (resampled || force_publication || !first_pose_sent_) {
    amcl_hyp_t max_weight_hyps;
    std::vector<amcl_hyp_t> hyps;
    int max_weight_hyp = -1;
    if (getMaxWeightHyp(hyps, max_weight_hyps, max_weight_hyp)) {
      publishAmclPose(laser_scan, hyps, max_weight_hyp);
      calculateMaptoOdomTransform(laser_scan, hyps, max_weight_hyp);

      if (tf_broadcast_ == true) {
        // We want to send a transform that is good up until a
        // tolerance time so that odom can be used
        const auto transform_expiration = rclcpp::Time(laser_scan->header.stamp) +
          rclcpp::Duration::from_seconds(transform_tolerance_);
        sendMapToOdomTransform(transform_expiration);
        sent_first_transform_ = true;
      }
    } else {
      RCLCPP_ERROR(get_logger(), "No pose!");
    }
  } else if (latest_tf_valid_) {
    if (tf_broadcast_ == true) {
      // Nothing changed, so we'll just republish the last transform, to keep
      // everybody happy.
      const auto transform_expiration = rclcpp::Time(laser_scan->header.stamp) +
        rclcpp::Duration::from_seconds(transform_tolerance_);
      sendMapToOdomTransform(transform_expiration);
    }
  }
}

bool AmclNode::addNewScanner(
  int & laser_index,
  const sensor_msgs::msg::LaserScan::ConstSharedPtr & laser_scan,
  const std::string & laser_scan_frame_id,
  geometry_msgs::msg::PoseStamped & laser_pose)
{
  lasers_.push_back(createLaserObject());
  lasers_update_.push_back(true);
  laser_index = frame_to_laser_.size();

  std::string tf_error_details;
  const auto laser_pose_result = transform_manager_->getStampedPose(
    base_frame_id_, laser_scan_frame_id, rclcpp::Time(0, 0, get_clock()->get_clock_type()),
    transform_tolerance_, &tf_error_details);
  if (!laser_pose_result) {
    RCLCPP_ERROR(
      get_logger(), "Couldn't transform from %s to %s, "
      "even though the message notifier is in use: (%s)",
      laser_scan->header.frame_id.c_str(),
      base_frame_id_.c_str(), tf_error_details.c_str());
    return false;
  }
  laser_pose = *laser_pose_result;

  pf_vector_t laser_pose_v;
  laser_pose_v.v[0] = laser_pose.pose.position.x;
  laser_pose_v.v[1] = laser_pose.pose.position.y;
  // laser mounting angle gets computed later -> set to 0 here!
  laser_pose_v.v[2] = 0;
  lasers_[laser_index]->SetLaserPose(laser_pose_v);
  frame_to_laser_[laser_scan->header.frame_id] = laser_index;
  return true;
}

bool AmclNode::shouldUpdateFilter(const pf_vector_t pose, pf_vector_t & delta)
{
  delta.v[0] = pose.v[0] - pf_odom_pose_.v[0];
  delta.v[1] = pose.v[1] - pf_odom_pose_.v[1];
  delta.v[2] = angleutils::angle_diff(pose.v[2], pf_odom_pose_.v[2]);

  // See if we should update the filter
  bool update = fabs(delta.v[0]) > d_thresh_ ||
    fabs(delta.v[1]) > d_thresh_ ||
    fabs(delta.v[2]) > a_thresh_;
  update = update || force_update_;
  return update;
}

bool AmclNode::convertLaserScan(
  const sensor_msgs::msg::LaserScan::ConstSharedPtr & laser_scan,
  nav2_amcl::LaserData & ldata)
{
  const rclcpp::Time scan_start_time(laser_scan->header.stamp);
  std::string tf_error_details;
  const auto start_transform_msg = transform_manager_->getStampedTransform(
    base_frame_id_, laser_scan->header.frame_id, scan_start_time, 0.0,
    &tf_error_details);
  if (!start_transform_msg) {
    RCLCPP_WARN(
      get_logger(), "Unable to transform min/max laser angles into base frame: %s",
      tf_error_details.c_str());
    return false;
  }

  // Check the validity of range_max, must > 0.0
  if (laser_scan->range_max <= 0.0) {
    RCLCPP_WARN(
      get_logger(), "wrong range_max of laser_scan data: %f. The message could be malformed."
      " Ignore this message and stop updating.",
      laser_scan->range_max);
    return false;
  }

  // Apply range min/max thresholds, if the user supplied them
  if (laser_max_range_ > 0.0) {
    ldata.range_max = std::min(laser_scan->range_max, static_cast<float>(laser_max_range_));
  } else {
    ldata.range_max = laser_scan->range_max;
  }
  double range_min;
  if (laser_min_range_ > 0.0) {
    range_min = std::max(laser_scan->range_min, static_cast<float>(laser_min_range_));
  } else {
    range_min = laser_scan->range_min;
  }

  const size_t n_intervals =
    laser_scan->ranges.size() > 1 ? laser_scan->ranges.size() - 1 : 0;
  std::optional<geometry_msgs::msg::TransformStamped> end_transform_msg;
  if (n_intervals > 0 && std::isfinite(laser_scan->time_increment) &&
    laser_scan->time_increment > 0.0f)
  {
    const double scan_duration_sec =
      static_cast<double>(n_intervals) * static_cast<double>(laser_scan->time_increment);
    const double scan_duration_ns_dbl = scan_duration_sec * 1e9;
    const int64_t start_ns = scan_start_time.nanoseconds();
    const int64_t max_headroom_ns = (start_ns > 0) ?
      (std::numeric_limits<int64_t>::max() - start_ns) :
      std::numeric_limits<int64_t>::max();
    // Bound nanosecond conversion strictly below INT64_MAX to prevent UB and std::overflow_error.
    constexpr double kMaxConvertibleNs = 4.611686e18;
    if (!std::isfinite(scan_duration_ns_dbl) || scan_duration_ns_dbl >= kMaxConvertibleNs ||
      static_cast<int64_t>(scan_duration_ns_dbl) > max_headroom_ns)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Laser scan duration (%g s) exceeds representable timestamp bounds, "
        "falling back to uncompensated scan",
        scan_duration_sec);
    } else {
      const int64_t duration_ns = static_cast<int64_t>(scan_duration_ns_dbl);
      if (duration_ns > max_headroom_ns) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Laser scan end time overflows representable timestamp, "
          "falling back to uncompensated scan");
      } else if (duration_ns > 0) {
        const rclcpp::Time scan_end_time =
          scan_start_time + rclcpp::Duration::from_nanoseconds(duration_ns);
        std::string end_tf_error_details;
        end_transform_msg = transform_manager_->getStampedTransform(
          base_frame_id_, scan_start_time, laser_scan->header.frame_id, scan_end_time,
          odom_frame_id_, 0.0, &end_tf_error_details);
        if (!end_transform_msg) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "Unable to transform laser scan end time into base frame, "
            "falling back to uncompensated scan: %s",
            end_tf_error_details.c_str());
        }
      }
    }
  }

  ldata.range_count = static_cast<int>(laser_scan->ranges.size());
  delete[] ldata.ranges;
  // The LaserData destructor will free this memory
  ldata.ranges = new double[ldata.range_count][2];

  if (!end_transform_msg) {
    // To account for lasers that are mounted upside-down, we determine the
    // min, max, and increment angles of the laser in the base frame.
    //
    // Construct min and max angles of laser, in the base_link frame.
    // Here we set the roll pitch yaw of the lasers.  We assume roll and pitch are zero.
    geometry_msgs::msg::QuaternionStamped min_q, inc_q;
    min_q.header.stamp = laser_scan->header.stamp;
    min_q.header.frame_id = laser_scan->header.frame_id;
    min_q.quaternion = orientationAroundZAxis(laser_scan->angle_min);

    inc_q.header = min_q.header;
    inc_q.quaternion = orientationAroundZAxis(
      laser_scan->angle_min + laser_scan->angle_increment);

    tf2::doTransform(min_q, min_q, *start_transform_msg);
    tf2::doTransform(inc_q, inc_q, *start_transform_msg);
    double angle_min = tf2::getYaw(min_q.quaternion);
    double angle_increment = tf2::getYaw(inc_q.quaternion) - angle_min;

    // wrapping angle to [-pi .. pi]
    angle_increment = fmod(angle_increment + 5 * M_PI, 2 * M_PI) - M_PI;

    RCLCPP_DEBUG(
      get_logger(), "Laser angles in base frame: min: %.3f inc: %.3f",
      angle_min, angle_increment);

    for (int i = 0; i < ldata.range_count; i++) {
      // amcl doesn't (yet) have a concept of min range.  So we'll map short
      // readings to max range.
      if (laser_scan->ranges[i] <= range_min) {
        ldata.ranges[i][0] = ldata.range_max;
      } else {
        ldata.ranges[i][0] = laser_scan->ranges[i];
      }
      // Compute bearing
      ldata.ranges[i][1] = angle_min +
        (i * angle_increment);
    }
    return true;
  }

  // Compensate intra-scan robot motion by interpolating laser->base(t0) across [t0, t_end]
  // using odom as the fixed frame, then re-expressing hits as range and bearing relative to
  // the laser origin at t0 (matching Laser::laser_pose_ in AMCL's sensor models).
  tf2::Transform start_tf, end_tf;
  tf2::fromMsg(start_transform_msg->transform, start_tf);
  tf2::fromMsg(end_transform_msg->transform, end_tf);

  const tf2::Vector3 origin_start = start_tf.getOrigin();
  const tf2::Vector3 origin_end = end_tf.getOrigin();
  const tf2::Quaternion rot_start = start_tf.getRotation();
  const tf2::Quaternion rot_end = end_tf.getRotation();
  const double inv_n_intervals = 1.0 / static_cast<double>(n_intervals);

  for (int i = 0; i < ldata.range_count; i++) {
    const double ratio = static_cast<double>(i) * inv_n_intervals;
    tf2::Vector3 origin_i;
    origin_i.setInterpolate3(origin_start, origin_end, ratio);
    const tf2::Quaternion rot_i = rot_start.slerp(rot_end, ratio);

    const double theta_local =
      static_cast<double>(laser_scan->angle_min) +
      static_cast<double>(i) * static_cast<double>(laser_scan->angle_increment);
    const tf2::Vector3 ray_dir_local(std::cos(theta_local), std::sin(theta_local), 0.0);

    const float raw_range = laser_scan->ranges[i];
    if (std::isnan(raw_range) || raw_range >= ldata.range_max || raw_range <= range_min) {
      ldata.ranges[i][0] = (raw_range <= range_min) ? ldata.range_max : raw_range;
      const tf2::Vector3 ray_dir_base = tf2::quatRotate(rot_i, ray_dir_local);
      ldata.ranges[i][1] = std::atan2(ray_dir_base.y(), ray_dir_base.x());
    } else {
      const tf2::Vector3 point_laser = ray_dir_local * static_cast<double>(raw_range);
      const tf2::Vector3 point_base = tf2::Transform(rot_i, origin_i) * point_laser;
      const double dx = point_base.x() - origin_start.x();
      const double dy = point_base.y() - origin_start.y();
      ldata.ranges[i][0] = std::hypot(dx, dy);
      ldata.ranges[i][1] = std::atan2(dy, dx);
    }
  }

  return true;
}

bool AmclNode::updateFilter(
  const int & laser_index,
  const sensor_msgs::msg::LaserScan::ConstSharedPtr & laser_scan,
  const pf_vector_t & pose)
{
  nav2_amcl::LaserData ldata;
  ldata.laser = lasers_[laser_index].get();
  if (!convertLaserScan(laser_scan, ldata)) {
    return false;
  }
  lasers_[laser_index]->sensorUpdate(pf_, reinterpret_cast<nav2_amcl::LaserData *>(&ldata));
  lasers_update_[laser_index] = false;
  pf_odom_pose_ = pose;
  return true;
}

void
AmclNode::publishParticleCloud(const pf_sample_set_t * set)
{
  // If initial pose is not known, AMCL does not know the current pose
  if (!initial_pose_is_known_) {return;}
  auto cloud_with_weights_msg = std::make_unique<nav2_msgs::msg::ParticleCloud>();
  cloud_with_weights_msg->header.stamp = this->now();
  cloud_with_weights_msg->header.frame_id = global_frame_id_;
  cloud_with_weights_msg->particles.resize(set->sample_count);

  for (int i = 0; i < set->sample_count; i++) {
    cloud_with_weights_msg->particles[i].pose.position.x = set->samples[i].pose.v[0];
    cloud_with_weights_msg->particles[i].pose.position.y = set->samples[i].pose.v[1];
    cloud_with_weights_msg->particles[i].pose.position.z = 0;
    cloud_with_weights_msg->particles[i].pose.orientation = orientationAroundZAxis(
      set->samples[i].pose.v[2]);
    cloud_with_weights_msg->particles[i].weight = set->samples[i].weight;
  }

  particle_cloud_pub_->publish(std::move(cloud_with_weights_msg));
}

bool
AmclNode::getMaxWeightHyp(
  std::vector<amcl_hyp_t> & hyps, amcl_hyp_t & max_weight_hyps,
  int & max_weight_hyp)
{
  // Read out the current hypotheses
  double max_weight = 0.0;
  hyps.resize(pf_->sets[pf_->current_set].cluster_count);
  for (int hyp_count = 0;
    hyp_count < pf_->sets[pf_->current_set].cluster_count; hyp_count++)
  {
    double weight;
    pf_vector_t pose_mean;
    pf_matrix_t pose_cov;
    if (!pf_get_cluster_stats(pf_, hyp_count, &weight, &pose_mean, &pose_cov)) {
      RCLCPP_ERROR(get_logger(), "Couldn't get stats on cluster %d", hyp_count);
      return false;
    }

    hyps[hyp_count].weight = weight;
    hyps[hyp_count].pf_pose_mean = pose_mean;
    hyps[hyp_count].pf_pose_cov = pose_cov;

    if (hyps[hyp_count].weight > max_weight) {
      max_weight = hyps[hyp_count].weight;
      max_weight_hyp = hyp_count;
    }
  }

  if (max_weight > 0.0) {
    RCLCPP_DEBUG(
      get_logger(), "Max weight pose: %.3f %.3f %.3f",
      hyps[max_weight_hyp].pf_pose_mean.v[0],
      hyps[max_weight_hyp].pf_pose_mean.v[1],
      hyps[max_weight_hyp].pf_pose_mean.v[2]);

    max_weight_hyps = hyps[max_weight_hyp];
    return true;
  }
  return false;
}

void
AmclNode::publishAmclPose(
  const sensor_msgs::msg::LaserScan::ConstSharedPtr & laser_scan,
  const std::vector<amcl_hyp_t> & hyps, const int & max_weight_hyp)
{
  // If initial pose is not known, AMCL does not know the current pose
  if (!initial_pose_is_known_) {
    if (checkElapsedTime(2s, last_time_printed_msg_)) {
      RCLCPP_WARN(
        get_logger(), "AMCL cannot publish a pose or update the transform. "
        "Please set the initial pose...");
      last_time_printed_msg_ = now();
    }
    return;
  }

  auto p = std::make_unique<geometry_msgs::msg::PoseWithCovarianceStamped>();
  // Fill in the header
  p->header.frame_id = global_frame_id_;
  p->header.stamp = laser_scan->header.stamp;
  // Copy in the pose
  p->pose.pose.position.x = hyps[max_weight_hyp].pf_pose_mean.v[0];
  p->pose.pose.position.y = hyps[max_weight_hyp].pf_pose_mean.v[1];
  p->pose.pose.orientation = orientationAroundZAxis(hyps[max_weight_hyp].pf_pose_mean.v[2]);
  // Copy in the covariance, converting from 3-D to 6-D
  pf_sample_set_t * set = pf_->sets + pf_->current_set;
  for (int i = 0; i < 2; i++) {
    for (int j = 0; j < 2; j++) {
      // Report the overall filter covariance, rather than the
      // covariance for the highest-weight cluster
      // p->covariance[6*i+j] = hyps[max_weight_hyp].pf_pose_cov.m[i][j];
      p->pose.covariance[6 * i + j] = set->cov.m[i][j];
    }
  }
  p->pose.covariance[6 * 5 + 5] = set->cov.m[2][2];
  float temp = 0.0;
  for (auto covariance_value : p->pose.covariance) {
    temp += covariance_value;
  }
  temp += p->pose.pose.position.x + p->pose.pose.position.y;
  if (!std::isnan(temp)) {
    RCLCPP_DEBUG(get_logger(), "Publishing pose");
    last_published_pose_ = *p;
    first_pose_sent_ = true;
    pose_pub_->publish(std::move(p));
  } else {
    RCLCPP_WARN(
      get_logger(), "AMCL covariance or pose is NaN, likely due to an invalid "
      "configuration or faulty sensor measurements! Pose is not available!");
  }

  RCLCPP_DEBUG(
    get_logger(), "New pose: %6.3f %6.3f %6.3f",
    hyps[max_weight_hyp].pf_pose_mean.v[0],
    hyps[max_weight_hyp].pf_pose_mean.v[1],
    hyps[max_weight_hyp].pf_pose_mean.v[2]);
}

void
AmclNode::calculateMaptoOdomTransform(
  const sensor_msgs::msg::LaserScan::ConstSharedPtr & laser_scan,
  const std::vector<amcl_hyp_t> & hyps, const int & max_weight_hyp)
{
  // subtracting base to odom from map to base and send map to odom instead

  tf2::Quaternion q;
  q.setRPY(0, 0, hyps[max_weight_hyp].pf_pose_mean.v[2]);
  tf2::Transform tmp_tf(q, tf2::Vector3(
        hyps[max_weight_hyp].pf_pose_mean.v[0],
        hyps[max_weight_hyp].pf_pose_mean.v[1],
        0.0));

  geometry_msgs::msg::PoseStamped tmp_tf_stamped;
  tmp_tf_stamped.header.frame_id = base_frame_id_;
  tmp_tf_stamped.header.stamp = laser_scan->header.stamp;
  tf2::toMsg(tmp_tf.inverse(), tmp_tf_stamped.pose);

  std::string tf_error;
  const auto odom_to_map = transform_manager_->transformStampedPose(
    odom_frame_id_, tmp_tf_stamped, 0.0, &tf_error);
  if (!odom_to_map) {
    RCLCPP_DEBUG(get_logger(), "Failed to subtract base to odom transform: (%s)",
      tf_error.c_str());
    return;
  }

  tf2::impl::Converter<true, false>::convert(odom_to_map->pose, latest_tf_);
  latest_tf_valid_ = true;
}

void
AmclNode::sendMapToOdomTransform(const rclcpp::Time & transform_expiration)
{
  // AMCL will update transform only when it has knowledge about robot's initial position
  if (!initial_pose_is_known_) {return;}
  geometry_msgs::msg::TransformStamped tmp_tf_stamped;
  tmp_tf_stamped.header.frame_id = global_frame_id_;
  tmp_tf_stamped.header.stamp = transform_expiration;
  tmp_tf_stamped.child_frame_id = odom_frame_id_;
  tf2::impl::Converter<false, true>::convert(latest_tf_.inverse(), tmp_tf_stamped.transform);
  transform_manager_->sendTransform(tmp_tf_stamped);
}

std::unique_ptr<nav2_amcl::Laser>
AmclNode::createLaserObject()
{
  RCLCPP_INFO(get_logger(), "createLaserObject");

  if (sensor_model_type_ == "beam") {
    return std::make_unique<nav2_amcl::BeamModel>(
      z_hit_, z_short_, z_max_, z_rand_, sigma_hit_, lambda_short_,
      0.0, max_beams_, map_);
  }

  if (sensor_model_type_ == "likelihood_field_prob") {
    return std::make_unique<nav2_amcl::LikelihoodFieldModelProb>(
      z_hit_, z_rand_, sigma_hit_,
      laser_likelihood_max_dist_, do_beamskip_, beam_skip_distance_, beam_skip_threshold_,
      beam_skip_error_threshold_, max_beams_, map_);
  }

  return std::make_unique<nav2_amcl::LikelihoodFieldModel>(
    z_hit_, z_rand_, sigma_hit_,
    laser_likelihood_max_dist_, max_beams_, map_);
}

void
AmclNode::initParameters()
{
  alpha1_ = this->declare_or_get_parameter("alpha1", 0.2);
  alpha2_ = this->declare_or_get_parameter("alpha2", 0.2);
  alpha3_ = this->declare_or_get_parameter("alpha3", 0.2);
  alpha4_ = this->declare_or_get_parameter("alpha4", 0.2);
  alpha5_ = this->declare_or_get_parameter("alpha5", 0.2);
  base_frame_id_ = this->declare_or_get_parameter("base_frame_id", std::string{"base_footprint"});
  beam_skip_distance_ = this->declare_or_get_parameter("beam_skip_distance", 0.5);
  beam_skip_error_threshold_ = this->declare_or_get_parameter("beam_skip_error_threshold", 0.9);
  beam_skip_threshold_ = this->declare_or_get_parameter("beam_skip_threshold", 0.3);
  do_beamskip_ = this->declare_or_get_parameter("do_beamskip", false);
  global_frame_id_ = this->declare_or_get_parameter("global_frame_id", std::string{"map"});
  lambda_short_ = this->declare_or_get_parameter("lambda_short", 0.1);
  laser_likelihood_max_dist_ = this->declare_or_get_parameter("laser_likelihood_max_dist", 2.0);
  laser_max_range_ = this->declare_or_get_parameter("laser_max_range", 100.0);
  laser_min_range_ = this->declare_or_get_parameter("laser_min_range", -1.0);
  sensor_model_type_ = this->declare_or_get_parameter(
    "laser_model_type", std::string{"likelihood_field"});
  set_initial_pose_ = this->declare_or_get_parameter("set_initial_pose", false);
  initial_pose_x_ = this->declare_or_get_parameter("initial_pose.x", 0.0);
  initial_pose_y_ = this->declare_or_get_parameter("initial_pose.y", 0.0);
  initial_pose_z_ = this->declare_or_get_parameter("initial_pose.z", 0.0);
  initial_pose_yaw_ = this->declare_or_get_parameter("initial_pose.yaw", 0.0);
  max_beams_ = this->declare_or_get_parameter("max_beams", 60);
  max_particles_ = this->declare_or_get_parameter("max_particles", 2000);
  min_particles_ = this->declare_or_get_parameter("min_particles", 500);
  odom_frame_id_ = this->declare_or_get_parameter("odom_frame_id", std::string{"odom"});
  pf_err_ = this->declare_or_get_parameter("pf_err", 0.05);
  pf_z_ = this->declare_or_get_parameter("pf_z", 0.99);
  alpha_fast_ = this->declare_or_get_parameter("recovery_alpha_fast", 0.0);
  alpha_slow_ = this->declare_or_get_parameter("recovery_alpha_slow", 0.0);
  resample_interval_ = this->declare_or_get_parameter("resample_interval", 1);
  robot_model_type_ = this->declare_or_get_parameter(
    "robot_model_type", std::string{"nav2_amcl::DifferentialMotionModel"});
  save_pose_rate_ = this->declare_or_get_parameter("save_pose_rate", 0.5);
  initialize_at_saved_pose_ = this->declare_or_get_parameter("initialize_at_saved_pose", false);
  saved_pose_filepath_ = this->declare_or_get_parameter(
    "saved_pose_filepath", std::string("/tmp/amcl_saved_pose"));
  sigma_hit_ = this->declare_or_get_parameter("sigma_hit", 0.2);
  tf_broadcast_ = this->declare_or_get_parameter("tf_broadcast", true);
  transform_tolerance_ = this->declare_or_get_parameter("transform_tolerance", 1.0);
  a_thresh_ = this->declare_or_get_parameter("update_min_a", 0.2);
  d_thresh_ = this->declare_or_get_parameter("update_min_d", 0.25);
  z_hit_ = this->declare_or_get_parameter("z_hit", 0.5);
  z_max_ = this->declare_or_get_parameter("z_max", 0.05);
  z_rand_ = this->declare_or_get_parameter("z_rand", 0.5);
  z_short_ = this->declare_or_get_parameter("z_short", 0.05);
  first_map_only_ = this->declare_or_get_parameter("first_map_only", false);
  always_reset_initial_pose_ = this->declare_or_get_parameter("always_reset_initial_pose", false);
  scan_topic_ = this->declare_or_get_parameter("scan_topic", std::string{"scan"});
  map_topic_ = this->declare_or_get_parameter("map_topic", std::string{"map"});
  freespace_downsampling_ = this->declare_or_get_parameter("freespace_downsampling", false);
  allow_parameter_qos_overrides_ = this->declare_or_get_parameter(
    "allow_parameter_qos_overrides", true);
  random_seed_ = this->declare_or_get_parameter("random_seed", -1);

  last_time_printed_msg_ = now();

  // Semantic checks
  if (laser_likelihood_max_dist_ < 0) {
    RCLCPP_WARN(
      get_logger(), "You've set laser_likelihood_max_dist to be negative,"
      " this isn't allowed so it will be set to default value 2.0.");
    laser_likelihood_max_dist_ = 2.0;
  }
  if (max_particles_ < 0) {
    RCLCPP_WARN(
      get_logger(), "You've set max_particles to be negative,"
      " this isn't allowed so it will be set to default value 2000.");
    max_particles_ = 2000;
  }

  if (min_particles_ < 0) {
    RCLCPP_WARN(
      get_logger(), "You've set min_particles to be negative,"
      " this isn't allowed so it will be set to default value 500.");
    min_particles_ = 500;
  }

  if (min_particles_ > max_particles_) {
    RCLCPP_WARN(
      get_logger(), "You've set min_particles to be greater than max particles,"
      " this isn't allowed so max_particles will be set to min_particles.");
    max_particles_ = min_particles_;
  }

  if (resample_interval_ <= 0) {
    RCLCPP_WARN(
      get_logger(), "You've set resample_interval to be zero or negative,"
      " this isn't allowed so it will be set to default value to 1.");
    resample_interval_ = 1;
  }

  if (always_reset_initial_pose_) {
    initial_pose_is_known_ = false;
  }
}

rcl_interfaces::msg::SetParametersResult AmclNode::validateParameterUpdatesCallback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  for (const auto & parameter : parameters) {
    const auto & param_type = parameter.get_type();
    const auto & param_name = parameter.get_name();
    if (param_name.find('.') != std::string::npos) {
      continue;
    }
    if (param_type == ParameterType::PARAMETER_DOUBLE) {
      if (param_name == "save_pose_rate") {
        // All values are valid
        continue;
      } else if (parameter.as_double() < 0.0 &&  // NOLINT(readability/braces)
        (param_name != "laser_min_range" && param_name != "laser_max_range"))
      {
        RCLCPP_WARN(
          get_logger(), "The value of parameter '%s' is incorrectly set to %f, "
          "it should be >=0. Ignoring parameter update.",
          param_name.c_str(), parameter.as_double());
        result.successful = false;
      }
    } else if (param_type == ParameterType::PARAMETER_INTEGER) {
      if (parameter.as_int() <= 0.0 && param_name == "resample_interval") {
        RCLCPP_WARN(
          get_logger(), "The value of resample_interval is incorrectly set, "
          "it should be >0. Ignoring parameter update.");
        result.successful = false;
      } else if (parameter.as_int() < 0.0) {
        RCLCPP_WARN(
          get_logger(), "The value of parameter '%s' is incorrectly set to %ld, "
          "it should be >=0. Ignoring parameter update.",
          param_name.c_str(), parameter.as_int());
        result.successful = false;
      } else if (param_name == "max_particles" && parameter.as_int() < min_particles_) {
        RCLCPP_WARN(
          get_logger(), "The value of max_particles is incorrectly set, "
          "it should be larger than min_particles. Ignoring parameter update.");
        result.successful = false;
      } else if (param_name == "min_particles" && parameter.as_int() > max_particles_) {
        RCLCPP_WARN(
          get_logger(), "The value of min_particles is incorrectly set, "
          "it should be smaller than max particles. Ignoring parameter update.");
        result.successful = false;
      }
    }
  }
  return result;
}

void
AmclNode::updateParametersCallback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  std::lock_guard<std::recursive_mutex> cfl(mutex_);

  bool reinit_pf = false;
  bool reinit_odom = false;
  bool reinit_laser = false;
  bool reinit_map = false;

  for (const auto & parameter : parameters) {
    const auto & param_type = parameter.get_type();
    const auto & param_name = parameter.get_name();
    if (param_name.find('.') != std::string::npos) {
      continue;
    }
    if (param_type == ParameterType::PARAMETER_DOUBLE) {
      if (param_name == "alpha1") {
        alpha1_ = parameter.as_double();
        reinit_odom = true;
      } else if (param_name == "alpha2") {
        alpha2_ = parameter.as_double();
        reinit_odom = true;
      } else if (param_name == "alpha3") {
        alpha3_ = parameter.as_double();
        reinit_odom = true;
      } else if (param_name == "alpha4") {
        alpha4_ = parameter.as_double();
        reinit_odom = true;
      } else if (param_name == "alpha5") {
        alpha5_ = parameter.as_double();
        reinit_odom = true;
      } else if (param_name == "beam_skip_distance") {
        beam_skip_distance_ = parameter.as_double();
        reinit_laser = true;
      } else if (param_name == "beam_skip_error_threshold") {
        beam_skip_error_threshold_ = parameter.as_double();
        reinit_laser = true;
      } else if (param_name == "beam_skip_threshold") {
        beam_skip_threshold_ = parameter.as_double();
        reinit_laser = true;
      } else if (param_name == "lambda_short") {
        lambda_short_ = parameter.as_double();
        reinit_laser = true;
      } else if (param_name == "laser_likelihood_max_dist") {
        laser_likelihood_max_dist_ = parameter.as_double();
        reinit_laser = true;
      } else if (param_name == "laser_max_range") {
        laser_max_range_ = parameter.as_double();
        reinit_laser = true;
      } else if (param_name == "laser_min_range") {
        laser_min_range_ = parameter.as_double();
        reinit_laser = true;
      } else if (param_name == "pf_err") {
        pf_err_ = parameter.as_double();
        reinit_pf = true;
      } else if (param_name == "pf_z") {
        pf_z_ = parameter.as_double();
        reinit_pf = true;
      } else if (param_name == "recovery_alpha_fast") {
        alpha_fast_ = parameter.as_double();
        reinit_pf = true;
      } else if (param_name == "recovery_alpha_slow") {
        alpha_slow_ = parameter.as_double();
        reinit_pf = true;
      } else if (param_name == "save_pose_rate") {
        save_pose_rate_ = parameter.as_double();
      } else if (param_name == "sigma_hit") {
        sigma_hit_ = parameter.as_double();
        reinit_laser = true;
      } else if (param_name == "transform_tolerance") {
        transform_tolerance_ = parameter.as_double();
        reinit_laser = true;
      } else if (param_name == "update_min_a") {
        a_thresh_ = parameter.as_double();
      } else if (param_name == "update_min_d") {
        d_thresh_ = parameter.as_double();
      } else if (param_name == "z_hit") {
        z_hit_ = parameter.as_double();
        reinit_laser = true;
      } else if (param_name == "z_max") {
        z_max_ = parameter.as_double();
        reinit_laser = true;
      } else if (param_name == "z_rand") {
        z_rand_ = parameter.as_double();
        reinit_laser = true;
      } else if (param_name == "z_short") {
        z_short_ = parameter.as_double();
        reinit_laser = true;
      }
    } else if (param_type == ParameterType::PARAMETER_STRING) {
      if (param_name == "base_frame_id") {
        base_frame_id_ = parameter.as_string();
      } else if (param_name == "global_frame_id") {
        global_frame_id_ = parameter.as_string();
      } else if (param_name == "map_topic") {
        map_topic_ = parameter.as_string();
        reinit_map = true;
      } else if (param_name == "laser_model_type") {
        sensor_model_type_ = parameter.as_string();
        reinit_laser = true;
      } else if (param_name == "odom_frame_id") {
        odom_frame_id_ = parameter.as_string();
        reinit_laser = true;
      } else if (param_name == "scan_topic") {
        scan_topic_ = parameter.as_string();
        reinit_laser = true;
      } else if (param_name == "robot_model_type") {
        robot_model_type_ = parameter.as_string();
        reinit_odom = true;
      } else if (param_name == "saved_pose_filepath") {
        saved_pose_filepath_ = parameter.as_string();
      }
    } else if (param_type == ParameterType::PARAMETER_BOOL) {
      if (param_name == "do_beamskip") {
        do_beamskip_ = parameter.as_bool();
        reinit_laser = true;
      } else if (param_name == "tf_broadcast") {
        tf_broadcast_ = parameter.as_bool();
      } else if (param_name == "set_initial_pose") {
        set_initial_pose_ = parameter.as_bool();
      } else if (param_name == "first_map_only") {
        first_map_only_ = parameter.as_bool();
      } else if (param_name == "initialize_at_saved_pose") {
        initialize_at_saved_pose_ = parameter.as_bool();
      }
    } else if (param_type == ParameterType::PARAMETER_INTEGER) {
      if (param_name == "max_beams") {
        max_beams_ = parameter.as_int();
        reinit_laser = true;
      } else if (param_name == "max_particles") {
        max_particles_ = parameter.as_int();
        reinit_pf = true;
      } else if (param_name == "min_particles") {
        min_particles_ = parameter.as_int();
        reinit_pf = true;
      } else if (param_name == "resample_interval") {
        resample_interval_ = parameter.as_int();
      }
    }
  }

  // Re-initialize the particle filter
  if (reinit_pf) {
    if (pf_ != NULL) {
      pf_free(pf_);
      pf_ = NULL;
    }
    initParticleFilter();
  }

  // Re-initialize the odometry
  if (reinit_odom) {
    motion_model_.reset();
    initOdometry();
  }

  // Re-initialize the lasers and it's filters
  if (reinit_laser) {
    lasers_.clear();
    lasers_update_.clear();
    frame_to_laser_.clear();
    laser_scan_connection_.disconnect();
    laser_scan_filter_.reset();
    laser_scan_sub_.reset();

    initMessageFilters();
  }

  // Re-initialize the map
  if (reinit_map) {
    map_sub_.reset();
    // Treat a new map topic as a new first-map epoch.
    first_map_received_ = false;
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic_,
      std::bind(&AmclNode::mapReceived, this, std::placeholders::_1),
      nav2::qos::LatchedSubscriptionQoS(3));
  }
}

void
AmclNode::mapReceived(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr & msg)
{
  RCLCPP_DEBUG(get_logger(), "AmclNode: A new map was received.");
  if (!nav2::validateMsg(*msg)) {
    RCLCPP_ERROR(get_logger(), "Received map message is malformed. Rejecting.");
    return;
  }
  if (first_map_only_ && first_map_received_) {
    return;
  }
  handleMapMessage(*msg);
  first_map_received_ = true;
}

void
AmclNode::handleMapMessage(const nav_msgs::msg::OccupancyGrid & msg)
{
  std::lock_guard<std::recursive_mutex> cfl(mutex_);

  RCLCPP_INFO(
    get_logger(), "Received a %d X %d map @ %.3f m/pix",
    msg.info.width,
    msg.info.height,
    msg.info.resolution);
  if (msg.header.frame_id != global_frame_id_) {
    RCLCPP_WARN(
      get_logger(), "Frame_id of map received:'%s' doesn't match global_frame_id:'%s'. This could"
      " cause issues with reading published topics",
      msg.header.frame_id.c_str(),
      global_frame_id_.c_str());
  }
  freeMapDependentMemory();
  map_ = convertMap(msg);

#if NEW_UNIFORM_SAMPLING
  createFreeSpaceVector();
#endif
}

void
AmclNode::createFreeSpaceVector()
{
  int delta = freespace_downsampling_ ? 2 : 1;
  // Index of free space
  free_space_indices.resize(0);
  for (int i = 0; i < map_->size_x; i += delta) {
    for (int j = 0; j < map_->size_y; j += delta) {
      if (map_->cells[MAP_INDEX(map_, i, j)].occ_state == -1) {
        AmclNode::Point2D point = {i, j};
        free_space_indices.push_back(point);
      }
    }
  }
}

void
AmclNode::freeMapDependentMemory()
{
  if (map_ != NULL) {
    map_free(map_);
    map_ = NULL;
  }

  // Clear queued laser objects because they hold pointers to the existing
  // map, #5202.
  lasers_.clear();
  lasers_update_.clear();
  frame_to_laser_.clear();
}

// Convert an OccupancyGrid map message into the internal representation. This function
// allocates a map_t and returns it.
map_t *
AmclNode::convertMap(const nav_msgs::msg::OccupancyGrid & map_msg)
{
  map_t * map = map_alloc();

  map->size_x = map_msg.info.width;
  map->size_y = map_msg.info.height;
  map->scale = map_msg.info.resolution;
  map->origin_x = map_msg.info.origin.position.x + (map->size_x / 2) * map->scale;
  map->origin_y = map_msg.info.origin.position.y + (map->size_y / 2) * map->scale;

  map->cells =
    reinterpret_cast<map_cell_t *>(malloc(sizeof(map_cell_t) * map->size_x * map->size_y));

  // Convert to player format
  for (int i = 0; i < map->size_x * map->size_y; i++) {
    if (map_msg.data[i] == 0) {
      map->cells[i].occ_state = -1;
    } else if (map_msg.data[i] == 100) {
      map->cells[i].occ_state = +1;
    } else {
      map->cells[i].occ_state = 0;
    }
  }

  return map;
}

void
AmclNode::initTransforms()
{
  RCLCPP_INFO(get_logger(), "initTransforms");

  // Initialize transform listener and broadcaster
  transform_manager_ = nav2::create_transform_manager(this, true, true, callback_group_);

  sent_first_transform_ = false;
  latest_tf_valid_ = false;
  latest_tf_ = tf2::Transform::getIdentity();
}

void
AmclNode::initMessageFilters()
{
  auto sub_opt = nav2::interfaces::createSubscriptionOptions(
    scan_topic_, allow_parameter_qos_overrides_);

  #if RCLCPP_VERSION_GTE(29, 6, 0)
  laser_scan_sub_ = std::make_unique<message_filters::Subscriber<sensor_msgs::msg::LaserScan>>(
    shared_from_this(), scan_topic_, nav2::qos::SensorDataQoS(), sub_opt);
  #else
  laser_scan_sub_ = std::make_unique<message_filters::Subscriber<sensor_msgs::msg::LaserScan,
      rclcpp_lifecycle::LifecycleNode>>(
    std::static_pointer_cast<rclcpp_lifecycle::LifecycleNode>(shared_from_this()),
    scan_topic_, nav2::qos::SensorDataQoS().get_rmw_qos_profile(), sub_opt);
  #endif

  laser_scan_filter_ = nav2::create_message_filter<sensor_msgs::msg::LaserScan>(
    *laser_scan_sub_, *transform_manager_, odom_frame_id_, 10,
    this, transform_tolerance_);


  laser_scan_connection_ = laser_scan_filter_->registerCallback(
    std::bind(&AmclNode::laserReceived, this, std::placeholders::_1));
}

void
AmclNode::initPubSub()
{
  RCLCPP_INFO(get_logger(), "initPubSub");

  particle_cloud_pub_ = create_publisher<nav2_msgs::msg::ParticleCloud>(
    "particle_cloud",
    nav2::qos::SensorDataQoS());

  pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "amcl_pose",
    nav2::qos::LatchedPublisherQoS());

  initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose",
    std::bind(&AmclNode::initialPoseReceived, this, std::placeholders::_1));

  map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    map_topic_,
    std::bind(&AmclNode::mapReceived, this, std::placeholders::_1),
    nav2::qos::LatchedSubscriptionQoS(3));

  RCLCPP_INFO(get_logger(), "Subscribed to map topic.");
}

void
AmclNode::initServices()
{
  global_loc_srv_ = create_service<std_srvs::srv::Empty>(
    "reinitialize_global_localization",
    std::bind(
      &AmclNode::globalLocalizationCallback, this, std::placeholders::_1,
      std::placeholders::_2, std::placeholders::_3));

  initial_guess_srv_ = create_service<nav2_msgs::srv::SetInitialPose>(
    "set_initial_pose",
    std::bind(
      &AmclNode::initialPoseReceivedSrv, this, std::placeholders::_1, std::placeholders::_2,
      std::placeholders::_3));

  nomotion_update_srv_ = create_service<std_srvs::srv::Empty>(
    "request_nomotion_update",
    std::bind(
      &AmclNode::nomotionUpdateCallback, this, std::placeholders::_1, std::placeholders::_2,
      std::placeholders::_3));
}

void
AmclNode::initOdometry()
{
  // TODO(mjeronimo): We should handle persistence of the last known pose of the robot. We could
  // then read that pose here and initialize using that.

  // When pausing and resuming, remember the last robot pose so we don't start at 0:0 again
  init_pose_[0] = last_published_pose_.pose.pose.position.x;
  init_pose_[1] = last_published_pose_.pose.pose.position.y;
  init_pose_[2] = tf2::getYaw(last_published_pose_.pose.pose.orientation);

  if (!initial_pose_is_known_) {
    init_cov_[0] = 0.5 * 0.5;
    init_cov_[1] = 0.5 * 0.5;
    init_cov_[2] = (M_PI / 12.0) * (M_PI / 12.0);
  } else {
    init_cov_[0] = last_published_pose_.pose.covariance[0];
    init_cov_[1] = last_published_pose_.pose.covariance[7];
    init_cov_[2] = last_published_pose_.pose.covariance[35];
  }

  motion_model_ = plugin_loader_.createSharedInstance(robot_model_type_);
  motion_model_->initialize(alpha1_, alpha2_, alpha3_, alpha4_, alpha5_);

  latest_odom_pose_ = geometry_msgs::msg::PoseStamped();
}

void
AmclNode::initParticleFilter()
{
  // Create the particle filter
  pf_ = pf_alloc(
    min_particles_, max_particles_, alpha_slow_, alpha_fast_,
    (pf_init_model_fn_t)AmclNode::uniformPoseGenerator);

  // Seed RNG used by PF resampling and pose generation.
  // Keep legacy behavior (time-based) unless user explicitly sets a seed.
  if (random_seed_ >= 0) {
    // `srand48` expects a platform `long` seed. We avoid using `long` in our code and accept
    // truncation when seeding.
    srand48(static_cast<int>(random_seed_));
  } else {
    srand48(static_cast<int>(std::time(nullptr)));
  }

  pf_->pop_err = pf_err_;
  pf_->pop_z = pf_z_;

  // Initialize the filter
  pf_vector_t pf_init_pose_mean = pf_vector_zero();
  pf_init_pose_mean.v[0] = init_pose_[0];
  pf_init_pose_mean.v[1] = init_pose_[1];
  pf_init_pose_mean.v[2] = init_pose_[2];

  pf_matrix_t pf_init_pose_cov = pf_matrix_zero();
  pf_init_pose_cov.m[0][0] = init_cov_[0];
  pf_init_pose_cov.m[1][1] = init_cov_[1];
  pf_init_pose_cov.m[2][2] = init_cov_[2];

  pf_init(pf_, pf_init_pose_mean, pf_init_pose_cov);

  pf_init_ = false;
  resample_count_ = 0;
  memset(&pf_odom_pose_, 0, sizeof(pf_odom_pose_));
}

void
AmclNode::initLaserScan()
{
  scan_error_count_ = 0;
  last_laser_received_ts_ = rclcpp::Time(0);
}

void
AmclNode::savePoseTimerCallback()
{
  if (!active_ || !first_pose_sent_) {
    return;
  }
  savePoseToFile();
}

void
AmclNode::savePoseToFile()
{
  std::string tmp_path = saved_pose_filepath_ + ".tmp";
  try {
    std::ofstream file(tmp_path);
    if (!file.is_open()) {
      RCLCPP_WARN(
        get_logger(), "Failed to open pose file for writing: %s",
        tmp_path.c_str());
      return;
    }

    auto & pose = last_published_pose_;
    double timestamp = pose.header.stamp.sec +
      static_cast<double>(pose.header.stamp.nanosec) / 1e9;
    file << std::fixed << std::setprecision(9);
    file << "timestamp: " << timestamp << "\n";
    file << "frame_id: " << pose.header.frame_id << "\n";
    file << std::setprecision(6);
    file << "x: " << pose.pose.pose.position.x << "\n";
    file << "y: " << pose.pose.pose.position.y << "\n";
    file << "z: " << pose.pose.pose.position.z << "\n";
    file << "yaw: " << tf2::getYaw(pose.pose.pose.orientation) << "\n";
    file.close();
    if (file.fail()) {
      RCLCPP_WARN(
        get_logger(), "Failed to write pose file: %s",
        tmp_path.c_str());
      std::remove(tmp_path.c_str());
      return;
    }

    // Atomic rename
    if (std::rename(tmp_path.c_str(), saved_pose_filepath_.c_str()) != 0) {
      RCLCPP_WARN(
        get_logger(), "Failed to rename pose file from %s to %s",
        tmp_path.c_str(), saved_pose_filepath_.c_str());
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(get_logger(), "Failed to save pose to file: %s", e.what());
  }
}

bool
AmclNode::loadPoseFromFile(geometry_msgs::msg::PoseWithCovarianceStamped & pose)
{
  std::ifstream file(saved_pose_filepath_);
  if (!file.is_open()) {
    return false;
  }

  try {
    std::string line;
    double x = 0.0, y = 0.0, z = 0.0, yaw = 0.0;
    double timestamp = 0.0;
    std::string frame_id;

    while (std::getline(file, line)) {
      if (line.empty() || line[0] == '#') {
        continue;
      }
      std::istringstream iss(line);
      std::string key;
      if (std::getline(iss, key, ':')) {
        if (key == "frame_id") {
          iss >> std::ws;
          std::getline(iss, frame_id);
        } else {
          double value;
          iss >> value;
          if (key == "x") {
            x = value;
          } else if (key == "y") {
            y = value;
          } else if (key == "z") {
            z = value;
          } else if (key == "yaw") {
            yaw = value;
          } else if (key == "timestamp") {
            timestamp = value;
          }
        }
      }
    }

    pose.header.frame_id = frame_id.empty() ? global_frame_id_ : frame_id;
    pose.header.stamp = now();  // Always use current time for relocalization
    pose.pose.pose.position.x = x;
    pose.pose.pose.position.y = y;
    pose.pose.pose.position.z = z;
    pose.pose.pose.orientation = orientationAroundZAxis(yaw);

    RCLCPP_INFO(
      get_logger(),
      "Loaded saved pose from file: x=%.3f, y=%.3f, z=%.3f, yaw=%.3f, "
      "originally saved at timestamp=%.3f, frame=%s",
      x, y, z, yaw, timestamp, pose.header.frame_id.c_str());

    return true;
  } catch (const std::exception & e) {
    RCLCPP_WARN(get_logger(), "Failed to parse saved pose file: %s", e.what());
    return false;
  }
}

}  // namespace nav2_amcl

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(nav2_amcl::AmclNode)
