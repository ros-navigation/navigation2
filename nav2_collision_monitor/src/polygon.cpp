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

#include "nav2_collision_monitor/polygon.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <utility>

#include "nav2_ros_common/transform_manager.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/point32.hpp"
#include "std_msgs/msg/color_rgba.hpp"
#include "tf2/transform_datatypes.hpp"

#include "nav2_ros_common/node_utils.hpp"
#include "nav2_util/geometry_utils.hpp"

#include "nav2_collision_monitor/kinematics.hpp"
#include "nav2_collision_monitor/polygon_utils.hpp"
#include "nav2_ros_common/validate_messages.hpp"

namespace nav2_collision_monitor
{

Polygon::Polygon(
  const nav2::LifecycleNode::WeakPtr & node,
  const std::string & polygon_name,
  const nav2::TransformManager::SharedPtr transform_manager,
  const std::string & base_frame_id,
  double transform_tolerance)
: node_(node), polygon_name_(polygon_name), action_type_(DO_NOTHING),
  slowdown_ratio_(0.0), linear_limit_(0.0), angular_limit_(0.0),
  footprint_sub_(nullptr), transform_manager_(transform_manager),
  base_frame_id_(base_frame_id), transform_tolerance_(transform_tolerance),
  node_clock_(nullptr), visualize_approach_(false), approach_collision_step_(-1),
  approach_time_before_collision_(0.0), approach_simulation_time_step_(0.0),
  approach_updated_(false)
{
  RCLCPP_INFO(logger_, "[%s]: Creating Polygon", polygon_name_.c_str());
}

Polygon::~Polygon()
{
  RCLCPP_INFO(logger_, "[%s]: Destroying Polygon", polygon_name_.c_str());
  polygon_sub_.reset();
  polygon_pub_.reset();
  approach_pub_.reset();
  poly_.clear();
  node_clock_.reset();
  auto node = node_.lock();
  if (post_set_params_handler_ && node) {
    node->remove_post_set_parameters_callback(post_set_params_handler_.get());
  }
  post_set_params_handler_.reset();
  if (on_set_params_handler_ && node) {
    node->remove_on_set_parameters_callback(on_set_params_handler_.get());
  }
  on_set_params_handler_.reset();
}

bool Polygon::configure()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }

  node_clock_ = node->get_clock();
  std::string polygon_sub_topic, polygon_pub_topic, footprint_topic;

  if (!getParameters(polygon_sub_topic, polygon_pub_topic, footprint_topic)) {
    return false;
  }

  createSubscription(polygon_sub_topic);

  if (!footprint_topic.empty()) {
    RCLCPP_INFO(
      logger_,
      "[%s]: Making footprint subscriber on %s topic",
      polygon_name_.c_str(), footprint_topic.c_str());
    footprint_sub_ = std::make_unique<nav2_costmap_2d::FootprintSubscriber>(
      node, footprint_topic, *transform_manager_,
      base_frame_id_, transform_tolerance_);
  }

  if (visualize_) {
    // Fill polygon_ for future usage
    polygon_.header.frame_id = base_frame_id_;
    std::vector<Point> poly;
    getPolygon(poly);
    for (const Point & p : poly) {
      geometry_msgs::msg::Point32 p_s;
      p_s.x = p.x;
      p_s.y = p.y;
      // p_s.z will remain 0.0
      polygon_.polygon.points.push_back(p_s);
    }

    polygon_pub_ = node->create_publisher<geometry_msgs::msg::PolygonStamped>(
      polygon_pub_topic);
  }

  if (action_type_ == APPROACH) {
    // Created regardless of visualize_approach, so that it could be switched on dynamically
    approach_pub_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(
      approach_pub_topic_);
  }

  // Add callback for dynamic parameters
  post_set_params_handler_ = node->add_post_set_parameters_callback(
    std::bind(
      &Polygon::updateParametersCallback,
      this, std::placeholders::_1));
  on_set_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(
      &Polygon::validateParameterUpdatesCallback,
      this, std::placeholders::_1));

  return true;
}

void Polygon::activate()
{
  resetTriggerState();

  if (visualize_) {
    polygon_pub_->on_activate();
  }
  if (approach_pub_) {
    approach_pub_->on_activate();
  }
}

void Polygon::deactivate()
{
  if (visualize_) {
    polygon_pub_->on_deactivate();
  }
  if (approach_pub_) {
    approach_pub_->on_deactivate();
  }
}

std::string Polygon::getName() const
{
  return polygon_name_;
}

ActionType Polygon::getActionType() const
{
  return action_type_;
}

bool Polygon::getEnabled() const
{
  std::lock_guard<std::mutex> lock_reinit(mutex_);
  return enabled_;
}

int Polygon::getMinPoints() const
{
  return min_points_;
}

bool Polygon::isTriggered(
  const std::unordered_map<std::string, std::vector<Point>> & sources_collision_points_map,
  std::vector<Point> & out_triggering_points)
{
  const int points_inside = getPointsInside(sources_collision_points_map, out_triggering_points);
  return isTriggeredInternal(points_inside);
}

bool Polygon::isTriggeredInternal(int points_inside)
{
  const bool hit_now = points_inside >= min_points_;

  if (trigger_consecutive_points_ == 1 && release_consecutive_points_ == 1) {
    trigger_active_ = hit_now;
    return trigger_active_;
  }

  if (hit_now) {
    trigger_hits_ += 1;
    release_hits_ = 0;
    if (trigger_hits_ >= trigger_consecutive_points_) {
      trigger_active_ = true;
    }
  } else {
    release_hits_ += 1;
    trigger_hits_ = 0;
    if (release_hits_ >= release_consecutive_points_) {
      trigger_active_ = false;
    }
  }

  return trigger_active_;
}

void Polygon::resetTriggerState()
{
  trigger_hits_ = 0;
  release_hits_ = 0;
  trigger_active_ = false;
}

double Polygon::getSlowdownRatio() const
{
  return slowdown_ratio_;
}

double Polygon::getLinearLimit() const
{
  return linear_limit_;
}

double Polygon::getAngularLimit() const
{
  return angular_limit_;
}

double Polygon::getTimeBeforeCollision() const
{
  std::lock_guard<std::mutex> lock_reinit(mutex_);
  return time_before_collision_;
}

bool Polygon::getVisualizeApproach() const
{
  std::lock_guard<std::mutex> lock_reinit(mutex_);
  return visualize_approach_;
}

std::vector<std::string> Polygon::getSourcesNames() const
{
  return sources_names_;
}

void Polygon::getPolygon(std::vector<Point> & poly) const
{
  poly.clear();
  if (poly_.empty()) {
    return;
  }
  poly = poly_;
}

bool Polygon::isShapeSet()
{
  if (poly_.empty()) {
    RCLCPP_WARN(logger_, "[%s]: Polygon shape is not set yet", polygon_name_.c_str());
    return false;
  }
  return true;
}

void Polygon::updatePolygon(const Velocity & /*cmd_vel_in*/)
{
  if (footprint_sub_ != nullptr) {
    // Get latest robot footprint from footprint subscriber
    std::vector<geometry_msgs::msg::Point> footprint_vec;
    std_msgs::msg::Header footprint_header;
    if (!footprint_sub_->getFootprintInRobotFrame(footprint_vec, footprint_header)) {
      // footprint_vec may hold untransformed points on TF failure: treat shape as not set
      poly_.clear();
      polygon_.polygon.points.clear();
      return;
    }

    std::size_t new_size = footprint_vec.size();
    poly_.resize(new_size);
    polygon_.header.frame_id = base_frame_id_;
    polygon_.polygon.points.resize(new_size);

    geometry_msgs::msg::Point32 p_s;
    for (std::size_t i = 0; i < new_size; i++) {
      poly_[i] = {footprint_vec[i].x, footprint_vec[i].y};
      p_s.x = footprint_vec[i].x;
      p_s.y = footprint_vec[i].y;
      polygon_.polygon.points[i] = p_s;
    }
  } else if (!polygon_.header.frame_id.empty() && polygon_.header.frame_id != base_frame_id_) {
    // Polygon is published in another frame: correct poly_ vertices to the latest frame state
    std::size_t new_size = polygon_.polygon.points.size();

    // Get the transform from PolygonStamped frame to base_frame_id_
    tf2::Stamped<tf2::Transform> tf_transform;
    std::string transform_error;
    const auto transform = transform_manager_->getLatestTransform(
      base_frame_id_, polygon_.header.frame_id, transform_staleness_threshold_, &transform_error);
    if (!transform) {
      RCLCPP_ERROR(logger_, "Failed to transform collision monitor polygon into base frame: %s",
        transform_error.c_str());
      return;
    }
    tf2::fromMsg(*transform, tf_transform);

    // Correct main poly_ vertices
    poly_.resize(new_size);
    for (std::size_t i = 0; i < new_size; i++) {
      // Transform point coordinates from PolygonStamped frame -> to base frame
      tf2::Vector3 p_v3_s(polygon_.polygon.points[i].x, polygon_.polygon.points[i].y, 0.0);
      tf2::Vector3 p_v3_b = tf_transform * p_v3_s;

      // Fill poly_ array
      poly_[i] = {p_v3_b.x(), p_v3_b.y()};
    }
  }
}

int Polygon::getPointsInside(
  const std::vector<Point> & points,
  std::vector<Point> & out_triggering_points) const
{
  int num = 0;
  for (const Point & point : points) {
    if (nav2_util::geometry_utils::isPointInsidePolygon(point.x, point.y, poly_)) {
      out_triggering_points.push_back(point);
      num++;
    }
  }
  return num;
}

int Polygon::getPointsInside(
  const std::vector<Point> & points,
  std::vector<std::size_t> & out_triggering_indices) const
{
  int num = 0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (nav2_util::geometry_utils::isPointInsidePolygon(points[i].x, points[i].y, poly_)) {
      out_triggering_indices.push_back(i);
      num++;
    }
  }
  return num;
}

int Polygon::getPointsInside(
  const std::unordered_map<std::string, std::vector<Point>> & sources_collision_points_map,
  std::vector<Point> & out_triggering_points) const
{
  int num = 0;
  std::vector<std::string> polygon_sources_names = getSourcesNames();

  // Sum the number of points from all sources associated with current polygon
  for (const auto & source_name : polygon_sources_names) {
    const auto & iter = sources_collision_points_map.find(source_name);
    if (iter != sources_collision_points_map.end()) {
      num += getPointsInside(iter->second, out_triggering_points);
    }
  }

  return num;
}

double Polygon::getCollisionTime(
  const std::unordered_map<std::string, std::vector<Point>> & sources_collision_points_map,
  const Velocity & velocity,
  std::vector<Point> & out_triggering_points) const
{
  // Take a consistent snapshot of the simulation parameters,
  // as they could be changed dynamically during the simulation
  double time_before_collision, simulation_time_step;
  bool record_simulation;
  {
    std::lock_guard<std::mutex> lock_reinit(mutex_);
    time_before_collision = time_before_collision_;
    simulation_time_step = simulation_time_step_;
    record_simulation = visualize_approach_;
  }

  // Initial robot pose is {0,0} in base_footprint coordinates
  Pose pose = {0.0, 0.0, 0.0};
  Velocity vel = velocity;

  std::vector<std::string> polygon_sources_names = getSourcesNames();
  std::vector<Point> collision_points;

  // Save all points coming from the sources associated with current polygon
  for (const auto & source_name : polygon_sources_names) {
    const auto & iter = sources_collision_points_map.find(source_name);
    if (iter != sources_collision_points_map.end()) {
      collision_points.insert(collision_points.end(), iter->second.begin(), iter->second.end());
    }
  }

  // Array of points transformed to the frame concerned with pose on each simulation step
  std::vector<Point> points_transformed = collision_points;

  // Robot poses passed through the simulation, stored for visualization only
  std::vector<Pose> simulated_poses;
  if (record_simulation) {
    simulated_poses.reserve(
      static_cast<std::size_t>(time_before_collision / simulation_time_step) + 2);
  }

  double collision_time = -1.0;  // No collision by default
  // Check static polygon
  if (getPointsInside(collision_points, out_triggering_points) >= min_points_) {
    collision_time = 0.0;
    if (record_simulation) {
      simulated_poses.push_back(pose);
    }
  } else {
    // Robot movement simulation
    for (double time = 0.0; time <= time_before_collision; time += simulation_time_step) {
      // Shift the robot pose towards to the vel during simulation_time_step time interval
      // NOTE: vel is changing during the simulation
      projectState(simulation_time_step, pose, vel);
      if (record_simulation) {
        simulated_poses.push_back(pose);
      }
      // Transform collision_points to the frame concerned with current robot pose
      points_transformed = collision_points;
      transformPoints(pose, points_transformed);
      // If the collision occurred on this stage, return the actual time before a collision
      // as if robot was moved with given velocity
      std::vector<std::size_t> triggering_indices;
      if (getPointsInside(points_transformed, triggering_indices) >= min_points_) {
        for (std::size_t i : triggering_indices) {
          out_triggering_points.push_back(collision_points[i]);
        }
        collision_time = time;
        break;
      }
    }
  }

  if (record_simulation) {
    std::vector<Point> poly;
    getPolygon(poly);
    std::lock_guard<std::mutex> lock_reinit(mutex_);
    // Pose at index k corresponds to the k * simulation_time_step returned collision time
    approach_collision_step_ =
      collision_time < 0.0 ? -1 : static_cast<int>(simulated_poses.size()) - 1;
    approach_poses_ = std::move(simulated_poses);
    approach_poly_ = std::move(poly);
    approach_time_before_collision_ = time_before_collision;
    approach_simulation_time_step_ = simulation_time_step;
    approach_updated_ = true;
  }

  return collision_time;
}

void Polygon::publish()
{
  const bool visualize_approach = approach_pub_ && getVisualizeApproach();
  if (!visualize_ && !visualize_approach) {
    return;
  }

  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }
  const rclcpp::Time stamp = node->now();

  if (visualize_) {
    // Actualize the time to current and publish the polygon
    polygon_.header.stamp = stamp;
    auto msg = std::make_unique<geometry_msgs::msg::PolygonStamped>(polygon_);
    polygon_pub_->publish(std::move(msg));
  }

  if (visualize_approach) {
    publishApproachSimulation(stamp);
  }
}

void Polygon::publishApproachSimulation(const rclcpp::Time & stamp)
{
  std::vector<Pose> poses;
  std::vector<Point> poly;
  int collision_step;
  double time_before_collision, simulation_time_step;
  {
    std::lock_guard<std::mutex> lock_reinit(mutex_);
    if (!visualize_approach_ || !approach_updated_) {
      return;
    }
    approach_updated_ = false;
    poses.swap(approach_poses_);
    poly.swap(approach_poly_);
    collision_step = approach_collision_step_;
    time_before_collision = approach_time_before_collision_;
    simulation_time_step = approach_simulation_time_step_;
  }

  if (poses.empty() || poly.empty() || approach_pub_->get_subscription_count() == 0) {
    return;
  }

  // Share of the commanded velocity the robot keeps if collision occurs on the given step:
  // red (stop) -> yellow -> green (full velocity)
  auto stepColor = [&](const std::size_t step) {
      const double ratio = std::clamp(
        static_cast<double>(step) * simulation_time_step / time_before_collision, 0.0, 1.0);
      std_msgs::msg::ColorRGBA color;
      color.r = ratio < 0.5 ? 1.0f : static_cast<float>(2.0 * (1.0 - ratio));
      color.g = ratio < 0.5 ? static_cast<float>(2.0 * ratio) : 1.0f;
      color.b = 0.0f;
      color.a = 1.0f;
      return color;
    };
  // Shape vertex from the simulated robot frame to the base frame: p = R * p' + pose
  auto toBaseFrame = [](const Pose & pose, const Point & vertex) {
      geometry_msgs::msg::Point p;
      const double cos_theta = std::cos(pose.theta);
      const double sin_theta = std::sin(pose.theta);
      p.x = pose.x + vertex.x * cos_theta - vertex.y * sin_theta;
      p.y = pose.y + vertex.x * sin_theta + vertex.y * cos_theta;
      return p;
    };

  visualization_msgs::msg::Marker base_marker;
  base_marker.header.frame_id = base_frame_id_;
  base_marker.header.stamp = stamp;
  base_marker.ns = polygon_name_;
  base_marker.pose.orientation.w = 1.0;
  // Markers vanish by themselves once the simulation stops being updated
  base_marker.lifetime = rclcpp::Duration::from_seconds(0.5);

  auto marker_array = std::make_unique<visualization_msgs::msg::MarkerArray>();

  // All simulated footprints in a single marker, colored per step
  visualization_msgs::msg::Marker steps = base_marker;
  steps.id = 0;
  steps.type = visualization_msgs::msg::Marker::LINE_LIST;
  steps.action = visualization_msgs::msg::Marker::ADD;
  steps.scale.x = 0.01;
  steps.points.reserve(poses.size() * poly.size() * 2);
  steps.colors.reserve(poses.size() * poly.size() * 2);
  for (std::size_t step = 0; step < poses.size(); ++step) {
    const std_msgs::msg::ColorRGBA color = stepColor(step);
    for (std::size_t i = 0; i < poly.size(); ++i) {
      steps.points.push_back(toBaseFrame(poses[step], poly[i]));
      steps.points.push_back(toBaseFrame(poses[step], poly[(i + 1) % poly.size()]));
      steps.colors.push_back(color);
      steps.colors.push_back(color);
    }
  }
  marker_array->markers.push_back(std::move(steps));

  // Highlighted footprint and label of the step where the collision occurred
  visualization_msgs::msg::Marker collision = base_marker;
  collision.id = 1;
  collision.type = visualization_msgs::msg::Marker::LINE_STRIP;
  visualization_msgs::msg::Marker label = base_marker;
  label.id = 2;
  label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  if (collision_step >= 0) {
    const Pose & pose = poses[collision_step];
    const std_msgs::msg::ColorRGBA color = stepColor(collision_step);
    const double collision_time = collision_step * simulation_time_step;

    collision.action = visualization_msgs::msg::Marker::ADD;
    collision.scale.x = 0.04;
    collision.color = color;
    for (const Point & vertex : poly) {
      collision.points.push_back(toBaseFrame(pose, vertex));
    }
    collision.points.push_back(collision.points.front());  // Close the shape

    char text[128];
    std::snprintf(
      text, sizeof(text), "%s: %.0f%% speed (t=%.2fs)", polygon_name_.c_str(),
      100.0 * std::clamp(collision_time / time_before_collision, 0.0, 1.0), collision_time);
    label.action = visualization_msgs::msg::Marker::ADD;
    label.text = text;
    label.pose.position.x = pose.x;
    label.pose.position.y = pose.y;
    label.pose.position.z = 0.5;
    label.scale.z = 0.15;
    label.color = color;
  } else {
    collision.action = visualization_msgs::msg::Marker::DELETE;
    label.action = visualization_msgs::msg::Marker::DELETE;
  }
  marker_array->markers.push_back(std::move(collision));
  marker_array->markers.push_back(std::move(label));

  approach_pub_->publish(std::move(marker_array));
}

bool Polygon::getCommonParameters(
  std::string & polygon_sub_topic,
  std::string & polygon_pub_topic,
  std::string & footprint_topic,
  bool use_dynamic_sub_topic)
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }

  try {
    // Get action type.
    // Leave it not initialized: the will cause an error if it will not set.
    const std::string at_str = node->declare_or_get_parameter<std::string>(
      polygon_name_ + ".action_type");
    if (at_str == "stop") {
      action_type_ = STOP;
    } else if (at_str == "slowdown") {
      action_type_ = SLOWDOWN;
    } else if (at_str == "limit") {
      action_type_ = LIMIT;
    } else if (at_str == "approach") {
      action_type_ = APPROACH;
    } else if (at_str == "none") {
      action_type_ = DO_NOTHING;
    } else {  // Error if something else
      RCLCPP_ERROR(logger_, "[%s]: Unknown action type: %s", polygon_name_.c_str(), at_str.c_str());
      return false;
    }

    transform_staleness_threshold_ = node->declare_or_get_parameter(
      "transform_staleness_threshold", 0.0);
    enabled_ = node->declare_or_get_parameter(polygon_name_ + ".enabled", true);
    min_points_ = node->declare_or_get_parameter(polygon_name_ + ".min_points", 4);
    trigger_consecutive_points_ = node->declare_or_get_parameter(
      polygon_name_ + ".trigger_consecutive_points", 1);
    release_consecutive_points_ = node->declare_or_get_parameter(
      polygon_name_ + ".release_consecutive_points", 1);

    if (trigger_consecutive_points_ < 1 || release_consecutive_points_ < 1) {
      RCLCPP_ERROR(
        logger_,
        "[%s]: trigger_consecutive_points and release_consecutive_points must be >= 1",
        polygon_name_.c_str());
      return false;
    }

    resetTriggerState();

    try {
      min_points_ = node->declare_or_get_parameter<int>(polygon_name_ + ".max_points") + 1;
      RCLCPP_WARN(
        logger_,
        "[%s]: \"max_points\" parameter was deprecated. Use \"min_points\" instead to specify "
        "the minimum number of data readings within a zone to trigger the action",
        polygon_name_.c_str());
    } catch (const std::exception &) {
      // This is normal situation: max_points parameter should not being declared
    }

    if (action_type_ == SLOWDOWN) {
      slowdown_ratio_ = node->declare_or_get_parameter(polygon_name_ + ".slowdown_ratio", 0.5);
    }

    if (action_type_ == LIMIT) {
      linear_limit_ = node->declare_or_get_parameter(polygon_name_ + ".linear_limit", 0.5);
      angular_limit_ = node->declare_or_get_parameter(polygon_name_ + ".angular_limit", 0.5);
    }

    if (action_type_ == APPROACH) {
      time_before_collision_ = node->declare_or_get_parameter(
        polygon_name_ + ".time_before_collision", 2.0);
      simulation_time_step_ = node->declare_or_get_parameter(
        polygon_name_ + ".simulation_time_step", 0.1);
      visualize_approach_ = node->declare_or_get_parameter(
        polygon_name_ + ".visualize_approach", false);
      approach_pub_topic_ = node->declare_or_get_parameter(
        polygon_name_ + ".approach_pub_topic", polygon_name_ + "_approach");

      if (time_before_collision_ <= 0.0 || simulation_time_step_ <= 0.0) {
        RCLCPP_ERROR(
          logger_,
          "[%s]: time_before_collision and simulation_time_step must be > 0",
          polygon_name_.c_str());
        return false;
      }
    }

    visualize_ = node->declare_or_get_parameter(polygon_name_ + ".visualize", false);
    if (visualize_) {
      // Get polygon topic parameter in case if it is going to be published
      polygon_pub_topic = node->declare_or_get_parameter(
        polygon_name_ + ".polygon_pub_topic", polygon_name_);
    }

    polygon_subscribe_transient_local_ = node->declare_or_get_parameter(
      polygon_name_ + ".polygon_subscribe_transient_local", false);

    if (use_dynamic_sub_topic) {
      if (action_type_ != APPROACH) {
        // Get polygon sub topic
        polygon_sub_topic = node->declare_or_get_parameter<std::string>(
          polygon_name_ + ".polygon_sub_topic");
      } else {
        // Obtain the footprint topic to make a footprint subscription for approach polygon
        footprint_topic = node->declare_or_get_parameter(
          polygon_name_ + ".footprint_topic",
          std::string("local_costmap/published_footprint"));
      }
    }

    // By default, use all observation sources for polygon
    const std::vector<std::string> observation_sources =
      node->declare_or_get_parameter<std::vector<std::string>>("observation_sources");
    sources_names_ = node->declare_or_get_parameter(
      polygon_name_ + ".sources_names", observation_sources);

    // Check the observation sources configured for polygon are defined
    for (auto source_name : sources_names_) {
      if (std::find(observation_sources.begin(), observation_sources.end(), source_name) ==
        observation_sources.end())
      {
        RCLCPP_ERROR_STREAM(
          logger_,
          "Observation source [" << source_name <<
            "] configured for polygon [" << getName() <<
            "] is not defined as one of the node's observation_source!");
        return false;
      }
    }
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(
      logger_,
      "[%s]: Error while getting common polygon parameters: %s",
      polygon_name_.c_str(), ex.what());
    return false;
  }

  return true;
}

bool Polygon::getParameters(
  std::string & polygon_sub_topic,
  std::string & polygon_pub_topic,
  std::string & footprint_topic)
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }

  // Clear the subscription topics. They will be set later, if necessary.
  polygon_sub_topic.clear();
  footprint_topic.clear();

  bool use_dynamic_sub = true;  // if getting parameter points fails, use dynamic subscription
  try {
    // Leave it uninitialized: it will throw an inner exception if the parameter is not set
    std::string poly_string = node->declare_or_get_parameter<std::string>(
      polygon_name_ + ".points");

    use_dynamic_sub = !getPolygonFromString(poly_string, poly_);
  } catch (const rclcpp::exceptions::InvalidParameterValueException &) {
    RCLCPP_INFO(
      logger_,
      "[%s]: Polygon points are not defined. Using dynamic subscription instead.",
      polygon_name_.c_str());
  }

  if (!getCommonParameters(
      polygon_sub_topic, polygon_pub_topic, footprint_topic, use_dynamic_sub))
  {
    if (use_dynamic_sub && polygon_sub_topic.empty() && footprint_topic.empty()) {
      RCLCPP_ERROR(
        logger_,
        "[%s]: Error while getting polygon parameters:"
        " static points and sub topic both not defined",
        polygon_name_.c_str());
    }
    return false;
  }

  return true;
}

void Polygon::createSubscription(std::string & polygon_sub_topic)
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
    rclcpp::QoS polygon_qos = nav2::qos::StandardTopicQoS();
    if (polygon_subscribe_transient_local_) {
      polygon_qos.transient_local();
    }
    polygon_sub_ = node->create_subscription<geometry_msgs::msg::PolygonStamped>(
      polygon_sub_topic,
      std::bind(&Polygon::polygonCallback, this, std::placeholders::_1),
      polygon_qos);
  }
}

void Polygon::updatePolygon(geometry_msgs::msg::PolygonStamped::ConstSharedPtr msg)
{
  std::size_t new_size = msg->polygon.points.size();

  if (new_size < 3) {
    RCLCPP_ERROR(
      logger_,
      "[%s]: Polygon should have at least 3 points",
      polygon_name_.c_str());
    return;
  }

  // Get the transform from PolygonStamped frame to base_frame_id_
  tf2::Stamped<tf2::Transform> tf_transform;
  std::string transform_error;
  const auto transform = transform_manager_->getLatestTransform(
    base_frame_id_, msg->header.frame_id, transform_staleness_threshold_, &transform_error);
  if (!transform) {
    RCLCPP_ERROR(logger_, "Failed to transform collision monitor polygon into base frame: %s",
      transform_error.c_str());
    return;
  }
  tf2::fromMsg(*transform, tf_transform);

  // Set main poly_ vertices first time
  poly_.resize(new_size);
  for (std::size_t i = 0; i < new_size; i++) {
    // Transform point coordinates from PolygonStamped frame -> to base frame
    tf2::Vector3 p_v3_s(msg->polygon.points[i].x, msg->polygon.points[i].y, 0.0);
    tf2::Vector3 p_v3_b = tf_transform * p_v3_s;

    // Fill poly_ array
    poly_[i] = {p_v3_b.x(), p_v3_b.y()};
  }

  // Store incoming polygon for further (possible) poly_ vertices corrections
  // from PolygonStamped frame -> to base frame
  polygon_ = *msg;

  resetTriggerState();
}

rcl_interfaces::msg::SetParametersResult Polygon::validateParameterUpdatesCallback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  for (const auto & parameter : parameters) {
    const auto & param_name = parameter.get_name();
    if (param_name != polygon_name_ + ".time_before_collision" &&
      param_name != polygon_name_ + ".simulation_time_step" &&
      param_name != polygon_name_ + ".visualize_approach")
    {
      continue;
    }

    if (action_type_ != APPROACH) {
      result.successful = false;
      result.reason = "Parameter '" + param_name +
        "' is only applicable to polygons with 'approach' action type";
      return result;
    }

    if (parameter.get_type() == rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE &&
      parameter.as_double() <= 0.0)
    {
      result.successful = false;
      result.reason = "Parameter '" + param_name + "' must be > 0";
      return result;
    }
  }

  return result;
}

void Polygon::updateParametersCallback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  std::lock_guard<std::mutex> lock_reinit(mutex_);

  for (const auto & parameter : parameters) {
    const auto & param_type = parameter.get_type();
    const auto & param_name = parameter.get_name();
    if (param_name.find(polygon_name_ + ".") != 0) {
      continue;
    }
    if (param_type == rcl_interfaces::msg::ParameterType::PARAMETER_BOOL) {
      if (param_name == polygon_name_ + "." + "enabled") {
        enabled_ = parameter.as_bool();
        resetTriggerState();
      } else if (param_name == polygon_name_ + "." + "visualize_approach") {
        if (action_type_ == APPROACH) {
          visualize_approach_ = parameter.as_bool();
          if (!visualize_approach_) {
            approach_poses_.clear();
            approach_poly_.clear();
            approach_updated_ = false;
          }
        }
      }
    }

    if (param_type == rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER) {
      if (param_name == polygon_name_ + "." + "min_points") {
        min_points_ = std::max(1, static_cast<int>(parameter.as_int()));
        resetTriggerState();
      } else if (param_name == polygon_name_ + "." + "trigger_consecutive_points") {
        const auto value = static_cast<int>(parameter.as_int());
        if (value < 1) {
          throw rclcpp::exceptions::InvalidParameterValueException(
            "Parameter 'trigger_consecutive_points' must be >= 1");
        }
        trigger_consecutive_points_ = value;
        resetTriggerState();
      } else if (param_name == polygon_name_ + "." + "release_consecutive_points") {
        const auto value = static_cast<int>(parameter.as_int());
        if (value < 1) {
          throw rclcpp::exceptions::InvalidParameterValueException(
            "Parameter 'release_consecutive_points' must be >= 1");
        }
        release_consecutive_points_ = value;
        resetTriggerState();
      }
    }

    if (param_type == rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE &&
      action_type_ == APPROACH)
    {
      if (param_name == polygon_name_ + "." + "time_before_collision") {
        time_before_collision_ = parameter.as_double();
      } else if (param_name == polygon_name_ + "." + "simulation_time_step") {
        simulation_time_step_ = parameter.as_double();
      }
    }
  }
}

void Polygon::polygonCallback(geometry_msgs::msg::PolygonStamped::ConstSharedPtr msg)
{
  if (!nav2::validateMsg(*msg)) {
    RCLCPP_ERROR(
      logger_, "[%s]: Received polygon message is malformed. Rejecting.", polygon_name_.c_str());
    return;
  }

  RCLCPP_INFO_THROTTLE(
    logger_,
    *node_clock_,
    2000,
    "[%s]: Polygon shape update has arrived",
    polygon_name_.c_str());
  updatePolygon(msg);
}

bool Polygon::getPolygonFromString(
  std::string & poly_string,
  std::vector<Point> & polygon)
{
  std::string error;
  // Historically the collision-monitor polygon requires at least 4 vertices.
  if (!parsePolygonPoints(poly_string, 4, polygon, error)) {
    RCLCPP_ERROR(
      logger_, "[%s]: %s", polygon_name_.c_str(), error.c_str());
    return false;
  }
  return true;
}

}  // namespace nav2_collision_monitor
