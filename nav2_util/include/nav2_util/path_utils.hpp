// Copyright (c) 2025 Berkan Tali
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

#ifndef NAV2_UTIL__PATH_UTILS_HPP_
#define NAV2_UTIL__PATH_UTILS_HPP_

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_ros_common/transform_manager.hpp"
#include "tf2/utils.hpp"
#include "angles/angles.h"
#include "nav2_util/geometry_utils.hpp"
namespace nav2_util
{

/**
 * @brief Result of searching for the closest segment on a path.
 */
struct PathSearchResult
{
  double distance;
  size_t closest_segment_index;
};
/**
 * @brief Finds the minimum distance from the robot's pose to the closest segment of a path.
 *
 * This function searches for the closest segment on the given path to the robot's pose.
 * By default, it finds the globally nearest path point. Optionally, you can specify
 * the index to start searching from (useful for path tracking tasks) and a maximum
 * search window length (in meters) to limit the search range.
 *
 * @param path The path to search (sequence of poses).
 * @param robot_pose The robot's current pose.
 * @param start_index The index in the path to start searching from (default: 0).
 * @param search_window_length The maximum length (in meters) to search along the path (default: unlimited).
 * @return PathSearchResult Struct containing the minimum distance and the index of the closest segment.
 */
PathSearchResult distance_from_path(
  const nav_msgs::msg::Path & path,
  const geometry_msgs::msg::Pose & robot_pose,
  const size_t start_index = 0,
  const double search_window_length = std::numeric_limits<double>::max());

/**
 * @brief Transform a path into the target frame
 * @param input_path Path to transform
 * @param transformed_path Output transformation
 * @param transform_manager TF manager to use for the transformation
 * @param target_frame Frame to transform into
 * @param transform_timeout TF lookup timeout
 * @return Whether the path could be transformed
 */
bool transformPathInTargetFrame(
  const nav_msgs::msg::Path & input_path,
  nav_msgs::msg::Path & transformed_path,
  nav2::TransformManager & transform_manager, const std::string target_frame,
  const double transform_timeout = 0.1);

/**
 * @brief Find the iterator of the first pose at which there is an inversion or in place rotation on the path,
 * @param path to check for inversion or rotation
 * @param enforce_path_inversion Whether to enable check for inversion
 * @param rotation_threshold Minimum rotation angle to consider an in-place rotation (0 to disable rotation check)
 * @return the first point after the inversion or in place rotation found in the path
 */
unsigned int findFirstPathConstraint(
  nav_msgs::msg::Path & path,
  bool enforce_path_inversion,
  float rotation_threshold);

/**
 * @brief Find and remove poses after the first constraint in the path
 * @param path to check for inversion or rotation
 * @param enforce_path_inversion Whether to enable check for inversion
 * @param rotation_threshold Minimum rotation angle to consider an in-place rotation (0 to disable rotation check)
 * @return The location of the inversion or rotation, return 0 if none exist
 */
unsigned int removePosesAfterFirstConstraint(
  nav_msgs::msg::Path & path,
  bool enforce_path_inversion,
  float rotation_threshold);

/**
 * @brief Checks if the global path is updated but the goal is the same
 * @param new_path new path to the goal
 * @param old_path current path to the goal
 * @return whether the path is updated for the current goal
 */
bool isPathUpdated(
  nav_msgs::msg::Path & new_path,
  nav_msgs::msg::Path & old_path);

/**
 * @brief Checks if the goal pose is updated by comparing the last pose of the new and old paths
 * @param new_path new path to the goal
 * @param old_path current path to the goal
 * @return whether the goal pose is updated
 */
bool isGoalUpdated(
  nav_msgs::msg::Path & new_path,
  nav_msgs::msg::Path & old_path);

/**
 * @brief Adds evenly spaced poses along the straight line from start to end to a path.
 * The poses include start but not end, so consecutive lines can be added without repeating
 * a pose, and face along the line.
 * @param start Start of the line
 * @param end End of the line
 * @param density Maximum distance between consecutive poses (m)
 * @param path Path to add the poses to
 */
void interpolateLine(
  const geometry_msgs::msg::Pose & start,
  const geometry_msgs::msg::Pose & end,
  const float density,
  nav_msgs::msg::Path & path);
}  // namespace nav2_util

#endif  // NAV2_UTIL__PATH_UTILS_HPP_
