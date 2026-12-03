/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, 2013, Willow Garage, Inc.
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
 *   * Neither the name of Willow Garage, Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * Author: Eitan Marder-Eppstein
 *********************************************************************/
#include "nav2_costmap_2d/observation_buffer.hpp"

#include <algorithm>
#include <list>
#include <string>
#include <vector>
#include <chrono>

#include "nav2_ros_common/tf_manager.hpp"
#include "nav2_ros_common/transform_utils.hpp"
#include "tf2/convert.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
using namespace std::chrono_literals;

namespace nav2_costmap_2d
{
ObservationBuffer::ObservationBuffer(
  const nav2::LifecycleNode::WeakPtr & parent,
  std::string topic_name,
  double observation_keep_time,
  double expected_update_rate,
  double min_obstacle_height, double max_obstacle_height, double obstacle_max_range,
  double obstacle_min_range,
  double raytrace_max_range, double raytrace_min_range, nav2::TransformManager & tf_manager,
  std::string global_frame,
  std::string sensor_frame,
  double tf_tolerance)
: tf_manager_(tf_manager),
  observation_keep_time_(rclcpp::Duration::from_seconds(observation_keep_time)),
  expected_update_rate_(rclcpp::Duration::from_seconds(expected_update_rate)),
  global_frame_(global_frame),
  sensor_frame_(sensor_frame),
  topic_name_(topic_name),
  min_obstacle_height_(min_obstacle_height), max_obstacle_height_(max_obstacle_height),
  obstacle_max_range_(obstacle_max_range), obstacle_min_range_(obstacle_min_range),
  raytrace_max_range_(raytrace_max_range), raytrace_min_range_(
    raytrace_min_range), tf_tolerance_(tf_tolerance)
{
  auto node = parent.lock();
  clock_ = node->get_clock();
  logger_ = node->get_logger();
  last_updated_ = node->now();
}

void ObservationBuffer::bufferCloud(const sensor_msgs::msg::PointCloud2 & cloud)
{
  geometry_msgs::msg::PointStamped global_origin;

  // check whether the origin frame has been set explicitly
  // or whether we should get it from the cloud
  std::string origin_frame = sensor_frame_ == "" ? cloud.header.frame_id : sensor_frame_;

  // create a new observation to  add to the list after being populated
  auto observation = Observation::make_shared();

  // given these observations come from sensors...
  // we'll need to store the origin pt of the sensor
  geometry_msgs::msg::PointStamped local_origin;
  local_origin.header.stamp = cloud.header.stamp;
  local_origin.header.frame_id = origin_frame;
  local_origin.point.x = 0;
  local_origin.point.y = 0;
  local_origin.point.z = 0;
  std::string tf_error_details;
  const auto global_origin_transform = tf_manager_.getStampedTransform(
    global_frame_, local_origin.header.frame_id,
    rclcpp::Time(local_origin.header.stamp), tf_tolerance_, &tf_error_details);
  if (!global_origin_transform) {
    RCLCPP_ERROR(
      logger_,
      "TF Exception that should never happen for sensor frame: %s, cloud frame: %s, %s",
      sensor_frame_.c_str(), cloud.header.frame_id.c_str(), tf_error_details.c_str());
    return;
  }
  nav2::doTransform(local_origin, global_origin, *global_origin_transform);
  tf2::convert(global_origin.point, observation->origin_);

  // make sure to pass on the raytrace/obstacle range
  // of the observation buffer to the observations
  observation->raytrace_max_range_ = raytrace_max_range_;
  observation->raytrace_min_range_ = raytrace_min_range_;
  observation->obstacle_max_range_ = obstacle_max_range_;
  observation->obstacle_min_range_ = obstacle_min_range_;

  sensor_msgs::msg::PointCloud2 global_frame_cloud;

  // transform the point cloud
  const auto global_frame_cloud_transform = tf_manager_.getStampedTransform(
    global_frame_, cloud.header.frame_id, rclcpp::Time(cloud.header.stamp), tf_tolerance_,
      &tf_error_details);
  if (!global_frame_cloud_transform) {
    RCLCPP_ERROR(
      logger_,
      "TF Exception that should never happen for sensor frame: %s, cloud frame: %s, %s",
      sensor_frame_.c_str(), cloud.header.frame_id.c_str(),
        tf_error_details.c_str());
    return;
  }
  nav2::doTransform(cloud, global_frame_cloud, *global_frame_cloud_transform);
  global_frame_cloud.header.stamp = cloud.header.stamp;

  // now we need to remove observations from the cloud that are below
  // or above our height thresholds
  sensor_msgs::msg::PointCloud2 & observation_cloud = observation->cloud_;
  observation_cloud.height = global_frame_cloud.height;
  observation_cloud.width = global_frame_cloud.width;
  observation_cloud.fields = global_frame_cloud.fields;
  observation_cloud.is_bigendian = global_frame_cloud.is_bigendian;
  observation_cloud.point_step = global_frame_cloud.point_step;
  observation_cloud.row_step = global_frame_cloud.row_step;
  observation_cloud.is_dense = global_frame_cloud.is_dense;

  unsigned int cloud_size = global_frame_cloud.height * global_frame_cloud.width;
  sensor_msgs::PointCloud2Modifier modifier(observation_cloud);
  modifier.resize(cloud_size);
  unsigned int point_count = 0;

  // copy over the points that are within our height bounds
  sensor_msgs::PointCloud2Iterator<float> iter_z(global_frame_cloud, "z");
  std::vector<unsigned char>::const_iterator iter_global = global_frame_cloud.data.begin(),
    iter_global_end = global_frame_cloud.data.end();
  std::vector<unsigned char>::iterator iter_obs = observation_cloud.data.begin();
  for (; iter_global != iter_global_end; ++iter_z, iter_global +=
    global_frame_cloud.point_step)
  {
    if ((*iter_z) <= max_obstacle_height_ &&
      (*iter_z) >= min_obstacle_height_)
    {
      std::copy(iter_global, iter_global + global_frame_cloud.point_step, iter_obs);
      iter_obs += global_frame_cloud.point_step;
      ++point_count;
    }
  }

  // resize the cloud for the number of legal points
  modifier.resize(point_count);
  observation_cloud.header.stamp = cloud.header.stamp;
  observation_cloud.header.frame_id = global_frame_cloud.header.frame_id;

  observation_list_.push_front(std::move(observation));

  // if the update was successful, we want to update the last updated time
  last_updated_ = clock_->now();

  // we'll also remove any stale observations from the list
  purgeStaleObservations();
}

// appends the observations from the buffer to the passed vector
void ObservationBuffer::getObservations(std::vector<Observation::ConstSharedPtr> & observations)
{
  // first... let's make sure that we don't have any stale observations
  purgeStaleObservations();

  // now we'll just copy the observation ptrs for the caller
  observations.insert(observations.end(), observation_list_.cbegin(), observation_list_.cend());
}

void ObservationBuffer::purgeStaleObservations()
{
  if (!observation_list_.empty()) {
    // if we're keeping observations for no time... then we'll only keep one observation
    if (observation_keep_time_ == rclcpp::Duration(0.0s)) {
      observation_list_.erase(std::next(observation_list_.begin()), observation_list_.end());
    } else {
      // otherwise remove all observations that are older then the keep time
      observation_list_.remove_if([now = clock_->now(), this](const auto observation){
          return (now - observation->cloud_.header.stamp) > observation_keep_time_;
      });
    }
  }
}

bool ObservationBuffer::isCurrent() const
{
  if (expected_update_rate_ == rclcpp::Duration(0.0s)) {
    return true;
  }

  bool current = (clock_->now() - last_updated_) <=
    expected_update_rate_;
  if (!current) {
    RCLCPP_WARN(
      logger_,
      "The %s observation buffer has not been updated for %.2f seconds, "
      "and it should be updated every %.2f seconds.",
      topic_name_.c_str(),
      (clock_->now() - last_updated_).seconds(),
      expected_update_rate_.seconds());
  }
  return current;
}

void ObservationBuffer::resetLastUpdated()
{
  last_updated_ = clock_->now();
}
}  // namespace nav2_costmap_2d
