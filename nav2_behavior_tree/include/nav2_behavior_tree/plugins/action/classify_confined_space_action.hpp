// Copyright (c) 2026 Origin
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

#ifndef NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__CLASSIFY_CONFINED_SPACE_ACTION_HPP_
#define NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__CLASSIFY_CONFINED_SPACE_ACTION_HPP_

#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/costmap_subscriber.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_costmap_2d/footprint_subscriber.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2_ros/buffer.h"
#include "nav2_behavior_tree/path_classifier_node.hpp"

namespace nav2_behavior_tree
{

/**
 * @brief Marks the poses of a path where walls hit opposite edges of the inflated footprint
 */
class ClassifyConfinedSpace : public PathClassifierNode
{
public:
  /**
   * @brief A constructor for nav2_behavior_tree::ClassifyConfinedSpace
   * @param xml_tag_name Name for the XML tag for this node
   * @param conf BT node configuration
   */
  ClassifyConfinedSpace(
    const std::string & xml_tag_name,
    const BT::NodeConfiguration & conf);

  /**
   * @brief Creates list of BT ports
   * @return BT::PortsList Containing node-specific ports
   */
  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(
      {
        BT::InputPort<std::string>(
          "costmap_topic", std::string("global_costmap/costmap_raw"), "Costmap topic"),
        BT::InputPort<std::string>(
          "footprint_topic", std::string("global_costmap/published_footprint"),
          "Footprint topic"),
        BT::InputPort<std::string>("global_frame", std::string("map"), "Global frame"),
        BT::InputPort<std::string>(
          "robot_base_frame", std::string("base_link"), "Robot base frame"),
        BT::InputPort<double>("inflation_resolution", 0.05, "Footprint inflation step"),
        BT::InputPort<double>("max_constraint_clearance", 0.5, "Max footprint inflation"),
      });
  }

protected:
  /**
   * @brief Mark the confined poses of the path as CONFINED_SPACE
   * @param path Path to classify
   * @param pose_classes Class of each pose of the path, updated in place
   * @return false if the path is not in the global frame
   */
  bool classify(
    const nav_msgs::msg::Path & path, std::vector<uint16_t> & pose_classes) override;

  /**
   * @brief Take the costmap and footprint subscribers from the blackboard, creating them if empty
   * @param costmap_topic Costmap topic used if the costmap subscriber is created
   * @param footprint_topic Footprint topic used if the footprint subscriber is created
   */
  void initSubscribers(const std::string & costmap_topic, const std::string & footprint_topic);

  /**
   * @brief Get the latest footprint in the robot frame, rebuilding pairs and inflations
   * @return false if no footprint was received or its transform failed
   */
  bool updateFootprint();

  /**
   * @brief Whether walls hit opposite edges of the inflated footprint placed at the pose
   * @param pose Pose to check, in the costmap frame
   * @return true if the pose lies in confined space
   */
  bool isConfined(const geometry_msgs::msg::PoseStamped & pose);

  // Footprint helpers

  /**
   * @brief Mitered outward offset that keeps edge i parallel to footprint edge i
   * @param footprint Footprint polygon, either winding
   * @param delta Offset distance in metres
   * @return Inflated footprint, empty unless convex, simple and with no corner under 60 degrees
   */
  static std::vector<geometry_msgs::msg::Point> inflateFootprint(
    const std::vector<geometry_msgs::msg::Point> & footprint, double delta);

  /**
   * @brief Opposite edge of each edge, by casting a ray from its midpoint through the centroid
   * @param footprint Footprint polygon
   * @return Opposite edge index per edge, or the edge count if none was found
   */
  static std::vector<size_t> buildOppositePairs(
    const std::vector<geometry_msgs::msg::Point> & footprint);

  /**
   * @brief Whether two footprints differ in vertex count or position
   * @param a First footprint
   * @param b Second footprint
   * @return true if the footprints differ
   */
  static bool footprintChanged(
    const std::vector<geometry_msgs::msg::Point> & a,
    const std::vector<geometry_msgs::msg::Point> & b);

  std::shared_ptr<tf2_ros::Buffer> tf_;
  double transform_tolerance_{0.1};
  std::string global_frame_{"map"};
  std::string robot_base_frame_{"base_link"};
  double inflation_resolution_{0.05};
  double max_constraint_clearance_{0.1};

  std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub_;
  std::shared_ptr<nav2_costmap_2d::FootprintSubscriber> footprint_sub_;
  std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap_;
  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> collision_checker_;

  std::vector<geometry_msgs::msg::Point> footprint_;
  std::vector<size_t> opposites_;
  std::vector<std::vector<geometry_msgs::msg::Point>> inflated_footprints_;
};

}  // namespace nav2_behavior_tree

#endif  // NAV2_BEHAVIOR_TREE__PLUGINS__ACTION__CLASSIFY_CONFINED_SPACE_ACTION_HPP_
