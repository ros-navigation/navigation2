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

#ifndef NAV2_COLLISION_MONITOR__SCAN_HPP_
#define NAV2_COLLISION_MONITOR__SCAN_HPP_

#include <memory>
#include <string>
#include <vector>

#include "sensor_msgs/msg/laser_scan.hpp"

#include "nav2_collision_monitor/source.hpp"
#include "nav2_collision_monitor/static_features.hpp"
#include "nav2_collision_monitor/pole_tracker.hpp"
#include "nav2_ros_common/transform_manager.hpp"

namespace nav2_collision_monitor
{

/**
 * @brief Implementation for laser scanner source
 */
class Scan : public Source
{
public:
  /**
   * @brief Scan constructor
   * @param node Collision Monitor node pointer
   * @param source_name Name of data source
   * @param transform_manager Shared pointer to a TF manager
   * @param base_frame_id Robot base frame ID. The output data will be transformed into this frame.
   * @param global_frame_id Global frame ID for correct transform calculation
   * @param transform_tolerance Transform tolerance
   * @param source_timeout Maximum time interval in which data is considered valid
   * @param base_shift_correction Whether to correct source data towards to base frame movement,
   * considering the difference between current time and latest source time
   */
  Scan(
    const nav2::LifecycleNode::WeakPtr & node,
    const std::string & source_name,
    const nav2::TransformManager::SharedPtr transform_manager,
    const std::string & base_frame_id,
    const std::string & global_frame_id,
    double transform_tolerance,
    const rclcpp::Duration & source_timeout,
    const bool base_shift_correction);
  /**
   * @brief Scan destructor
   */
  ~Scan();

  /**
   * @brief Data source configuration routine. Obtains ROS-parameters
   * and creates laser scanner subscriber.
   * @return True in case of everything is configured correctly, or false otherwise
   */
  bool configure();

  /// Clear scan history without changing the surveyed geometry.
  void resetTracking() override;

  /**
   * @brief Adds latest data from laser scanner to the data array.
   * @param curr_time Current node time for data interpolation
   * @param data Array where the data from source to be added.
   * Added data is transformed to base_frame_id_ coordinate system at curr_time.
   * @return false if an invalid source should block the robot
   */
  bool getSourceData(
    const rclcpp::Time & curr_time,
    std::vector<Point> & data) override;

protected:
  /**
   * @brief Laser scanner data callback
   * @param msg Shared pointer to LaserScan message
   */
  void dataCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr msg);

  StaticFeatures static_features_;
  PoleTracker poles_;
  bool track_poles_{false};
  bool track_current_scan_{false};
  std::string feature_frame_;

  // ----- Variables -----

  /// @brief Laser scanner data subscriber
  nav2::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr data_sub_;

  /// @brief Latest data obtained from laser scanner
  sensor_msgs::msg::LaserScan::ConstSharedPtr data_;
};  // class Scan

}  // namespace nav2_collision_monitor

#endif  // NAV2_COLLISION_MONITOR__SCAN_HPP_
