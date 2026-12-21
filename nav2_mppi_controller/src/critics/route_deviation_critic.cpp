// Copyright (c) 2026 Nisarg Panchal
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

#include "nav2_mppi_controller/critics/route_deviation_critic.hpp"

#include <limits>

#include <boost/geometry/algorithms/simplify.hpp>
#include <boost/geometry/geometries/linestring.hpp>
#include <boost/geometry/geometries/point_xy.hpp>

#include "nav2_core/controller_exceptions.hpp"

namespace mppi::critics
{

namespace
{

using Point = boost::geometry::model::d2::point_xy<float>;
using Segment = RouteDeviationCritic::Segment;

Segment makeSegment(const Point & start, const Point & end)
{
  const float dx = end.x() - start.x();
  const float dy = end.y() - start.y();
  const float length_sq = dx * dx + dy * dy;

  return Segment{
    start.x(),
    start.y(),
    dx,
    dy,
    length_sq > 0.0f ? 1.0f / length_sq : 0.0f
  };
}

}  // namespace

void RouteDeviationCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  getParam(power_, "cost_power", 1);
  getParam(weight_, "cost_weight", 5.0f);
  getParam(filter_dist_, "filter_dist", 0.3f);
  getParam(max_route_deviation_, "max_route_deviation", 1.0f);
  getParam(rejection_cost_, "rejection_cost", 1000.0f);
  getParam(trajectory_point_step_, "trajectory_point_step", 4);
  getParam(path_fit_tolerance_, "path_fit_tolerance", 0.005f);
  getParam(visualize_, "visualize", false);

  if (filter_dist_ <= 0.0f || max_route_deviation_ <= filter_dist_) {
    throw nav2_core::ControllerException(
            "RouteDeviationCritic requires 0 < filter_dist < max_route_deviation.");
  }
  if (trajectory_point_step_ < 1) {
    throw nav2_core::ControllerException(
            "RouteDeviationCritic requires trajectory_point_step to be at least 1.");
  }

  if (visualize_) {
    auto node = parent_.lock();
    fit_pub_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(
      "~/route_deviation_fit");
    fit_pub_->on_activate();
  }

  RCLCPP_INFO(
    logger_,
    "RouteDeviationCritic instantiated with %d power and %f weight",
    power_, weight_);
}

void RouteDeviationCritic::fitPath(const models::Path & path)
{
  boost::geometry::model::linestring<Point> poses, vertices;
  poses.reserve(path.x.size());
  for (Eigen::Index i = 0; i < path.x.size(); i++) {
    poses.emplace_back(path.x(i), path.y(i));
  }
  boost::geometry::simplify(poses, vertices, path_fit_tolerance_);

  segments_.clear();
  for (size_t i = 1; i < vertices.size(); i++) {
    segments_.push_back(makeSegment(vertices[i - 1], vertices[i]));
  }
  if (segments_.empty()) {
    segments_.push_back(makeSegment(vertices.front(), vertices.front()));
  }
}

void RouteDeviationCritic::publishFit(const std_msgs::msg::Header & header)
{
  visualization_msgs::msg::Marker marker;
  marker.header = header;
  marker.ns = "route_deviation_fit";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale = utils::createScale(0.03, 0.0, 0.0);
  marker.color = utils::createColor(0.0f, 1.0f, 0.0f, 1.0f);

  geometry_msgs::msg::Point point;
  for (const auto & segment : segments_) {
    point.x = segment.x;
    point.y = segment.y;
    marker.points.push_back(point);
  }
  point.x = segments_.back().x + segments_.back().dx;
  point.y = segments_.back().y + segments_.back().dy;
  marker.points.push_back(point);

  visualization_msgs::msg::MarkerArray markers;
  markers.markers.push_back(marker);
  fit_pub_->publish(markers);
}

void RouteDeviationCritic::score(CriticData & data)
{
  if (!enabled_ || data.path.x.size() == 0) {
    return;
  }

  fitPath(data.path);
  if (fit_pub_ && fit_pub_->get_subscription_count() > 0) {
    publishFit(data.state.pose.header);
  }

  // Stride backwards from the last point, so the trajectory end is always checked
  const int batch_size = data.trajectories.x.rows();
  const int traj_cols = data.trajectories.x.cols();
  const int first_col = (traj_cols - 1) % trajectory_point_step_;
  const int strided_traj_cols = (traj_cols - 1 - first_col) / trajectory_point_step_ + 1;

  // Distance of every checked trajectory point to its closest segment
  Eigen::ArrayXXf distances(batch_size, strided_traj_cols);
  Eigen::ArrayXf closest_sq(batch_size), u(batch_size);
  for (int p = 0; p < strided_traj_cols; p++) {
    const auto T_x = data.trajectories.x.col(first_col + p * trajectory_point_step_);
    const auto T_y = data.trajectories.y.col(first_col + p * trajectory_point_step_);
    closest_sq.setConstant(std::numeric_limits<float>::max());
    for (const auto & s : segments_) {
      u = (((T_x - s.x) * s.dx + (T_y - s.y) * s.dy) * s.inv_length_sq).max(0.0f).min(1.0f);
      closest_sq = closest_sq.min(
        (T_x - s.x - u * s.dx).square() + (T_y - s.y - u * s.dy).square());
    }
    distances.col(p) = closest_sq.sqrt();
  }

  // Quadratic within filter_dist, then a barrier rising towards max_route_deviation
  const auto inner_cost = (distances / filter_dist_).square();
  const auto outer_cost = 1.0f + (distances - filter_dist_) /
    (max_route_deviation_ - distances).max(1e-3f);
  Eigen::ArrayXf cost = (distances <= filter_dist_).select(inner_cost, outer_cost)
    .rowwise().sum() / static_cast<float>(strided_traj_cols);

  if (power_ > 1u) {
    cost = (cost * weight_).pow(power_).eval();
  } else {
    cost = (cost * weight_).eval();
  }

  const auto left_route = (distances > max_route_deviation_).rowwise().any();
  data.costs += left_route.select(rejection_cost_, cost);
}

}  // namespace mppi::critics

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
  mppi::critics::RouteDeviationCritic,
  mppi::critics::CriticFunction)
