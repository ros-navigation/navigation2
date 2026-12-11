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

#include "nav2_collision_monitor/circle.hpp"

#include <math.h>
#include <cmath>
#include <exception>

#include "nav2_ros_common/node_utils.hpp"
#include "nav2_ros_common/transform_manager.hpp"
#include "nav2_ros_common/validate_messages.hpp"

#include "nav2_collision_monitor/polygon_utils.hpp"

namespace nav2_collision_monitor
{

Circle::Circle(
  const nav2::LifecycleNode::WeakPtr & node,
  const std::string & polygon_name,
  const nav2::TransformManager::SharedPtr transform_manager,
  const std::string & base_frame_id,
  double transform_tolerance)
: Polygon::Polygon(node, polygon_name, transform_manager, base_frame_id, transform_tolerance)
{
  RCLCPP_INFO(logger_, "[%s]: Creating Circle", polygon_name_.c_str());
}

Circle::~Circle()
{
  RCLCPP_INFO(logger_, "[%s]: Destroying Circle", polygon_name_.c_str());
}

void Circle::getPolygon(std::vector<Point> & poly) const
{
  // Number of polygon points. More edges means better approximation.
  constexpr int polygon_edges = 16;
  poly = circleToPolygon(radius_, polygon_edges);
}

int Circle::getPointsInside(
  const std::vector<Point> & points,
  std::vector<Point> & out_triggering_points) const
{
  int num = 0;
  for (Point point : points) {
    if (point.x * point.x + point.y * point.y < radius_squared_) {
      out_triggering_points.push_back(point);
      num++;
    }
  }

  return num;
}

int Circle::getPointsInside(
  const std::vector<Point> & points,
  std::vector<std::size_t> & out_triggering_indices) const
{
  int num = 0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const Point & point = points[i];
    if (point.x * point.x + point.y * point.y < radius_squared_) {
      out_triggering_indices.push_back(i);
      num++;
    }
  }
  return num;
}

bool Circle::isShapeSet()
{
  if (radius_squared_ == -1.0) {
    RCLCPP_WARN(logger_, "[%s]: Circle radius is not set yet", polygon_name_.c_str());
    return false;
  }
  return true;
}

bool Circle::getParameters(
  std::string & polygon_sub_topic,
  std::string & polygon_pub_topic,
  std::string & footprint_topic)
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }

  // Clear the polygon subscription topic. It will be set later, if necessary.
  polygon_sub_topic.clear();

  bool use_dynamic_sub = true;  // if getting parameter radius fails, use dynamic subscription
  try {
    // Leave it not initialized: the will cause an error if it will not set
    radius_ = node->declare_or_get_parameter<double>(polygon_name_ + ".radius");
    radius_squared_ = radius_ * radius_;
    use_dynamic_sub = false;
  } catch (const rclcpp::exceptions::InvalidParameterValueException &) {
    RCLCPP_INFO(
      logger_,
      "[%s]: Polygon circle radius is not defined. Using dynamic subscription instead.",
      polygon_name_.c_str());
  }

  bool ret = true;
  if (!getCommonParameters(
      polygon_sub_topic, polygon_pub_topic, footprint_topic, use_dynamic_sub))
  {
    if (use_dynamic_sub && polygon_sub_topic.empty()) {
      RCLCPP_ERROR(
        logger_,
        "[%s]: Error while getting circle parameters: static radius and sub topic both not defined",
        polygon_name_.c_str());
    }
    ret = false;
  }

  // There is no footprint subscription for the Circle. Thus, set string as empty.
  footprint_topic.clear();

  return ret;
}

void Circle::createSubscription(std::string & polygon_sub_topic)
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }

  if (!polygon_sub_topic.empty()) {
    RCLCPP_INFO(
      logger_,
      "[%s]: Subscribing on %s topic for polygon",
      polygon_name_.c_str(), polygon_sub_topic.c_str());
    rclcpp::QoS polygon_qos = nav2::qos::StandardTopicQoS();  // set to default
    if (polygon_subscribe_transient_local_) {
      polygon_qos.transient_local();
    }
    radius_sub_ = node->create_subscription<std_msgs::msg::Float32>(
      polygon_sub_topic,
      std::bind(&Circle::radiusCallback, this, std::placeholders::_1),
      polygon_qos);
  }
}

void Circle::updatePolygonFromRadius(double radius)
{
  // Update circle radius
  radius_ = radius;
  radius_squared_ = radius_ * radius_;

  // Create a polygon from radius and store it
  std::vector<Point> poly;
  getPolygon(poly);
  polygon_.polygon.points.clear();  // clear polygon points
  for (const Point & p : poly) {
    geometry_msgs::msg::Point32 p_s;
    p_s.x = p.x;
    p_s.y = p.y;
    // p_s.z will remain 0.0
    polygon_.polygon.points.push_back(p_s);  // add new points
  }
}

void Circle::radiusCallback(std_msgs::msg::Float32::ConstSharedPtr msg)
{
  if (!nav2::validateMsg(*msg)) {
    RCLCPP_ERROR(
      logger_, "[%s]: Received radius message is malformed. Rejecting.", polygon_name_.c_str());
    return;
  }

  if (msg->data <= 0.0f) {
    RCLCPP_ERROR(
      logger_, "[%s]: Received radius %f must be greater than zero. Rejecting.",
      polygon_name_.c_str(), msg->data);
    return;
  }

  RCLCPP_INFO(
    logger_,
    "[%s]: Polygon circle radius update has been arrived",
    polygon_name_.c_str());
  updatePolygonFromRadius(msg->data);
}

}  // namespace nav2_collision_monitor
