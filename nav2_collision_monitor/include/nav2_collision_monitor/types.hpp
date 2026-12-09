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

#ifndef NAV2_COLLISION_MONITOR__TYPES_HPP_
#define NAV2_COLLISION_MONITOR__TYPES_HPP_

#include <algorithm>
#include <map>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace nav2_collision_monitor
{

/// @brief Velocity for 2D model of motion
struct Velocity
{
  double x;  // x-component of linear velocity
  double y;  // y-component of linear velocity
  double tw;  // z-component of angular twist

  inline bool operator<(const Velocity & second) const
  {
    const double first_vel = x * x + y * y + tw * tw;
    const double second_vel = second.x * second.x + second.y * second.y + second.tw * second.tw;
    // This comparison includes rotations in place, where linear velocities are equal to zero
    return first_vel < second_vel;
  }

  inline Velocity operator*(const double & mul) const
  {
    return {x * mul, y * mul, tw * mul};
  }

  inline bool isZero() const
  {
    return x == 0.0 && y == 0.0 && tw == 0.0;
  }
};

/// @brief Point with 2D collision-check coordinates and optional z from the source
struct Point
{
  double x;  // x-coordinate of point
  double y;  // y-coordinate of point
  double z = 0.0;  // z-coordinate of point (0 for inherently-2D sources)
};
static_assert(
  std::is_trivially_copyable_v<Point>,
  "Point is copied for every point of every source: keep it plain data");

/**
 * @brief Point that triggered a polygon, named after its data source.
 * Collision points are not named: they are grouped by source name already,
 * which keeps Point plain data that copies like raw memory.
 */
struct TriggeringPoint : public Point
{
  std::string source = "";  // name of the data source
};

/// @brief 2D Pose
struct Pose
{
  double x;  // x-coordinate of pose
  double y;  // y-coordinate of pose
  double theta;  // rotation angle of pose
};

/// @brief Action type for robot
enum ActionType
{
  DO_NOTHING = 0,  // No action
  STOP = 1,  // Stop the robot
  SLOWDOWN = 2,  // Slowdown in percentage from current operating speed
  APPROACH = 3,  // Keep constant time interval before collision
  LIMIT = 4  // Limit absolute velocity from current operating speed
};

/// @brief Action for robot
struct Action
{
  ActionType action_type;
  Velocity req_vel;
  std::string polygon_name;
  std::vector<TriggeringPoint> triggering_points;
  std::string invalid_source = "";
};

/**
 * @brief Lists the triggering points' sources, most points first,
 * e.g. "scan (34 points), pointcloud (3 points)"
 * @param points Triggering points of a robot action
 * @return Sources with their point counts
 */
inline std::string summariseTriggeringSources(const std::vector<TriggeringPoint> & points)
{
  if (points.empty()) {
    return "no points";
  }

  // Points arrive grouped by source: count runs rather than a map lookup per point.
  std::map<std::string, size_t> counts;
  const std::string * run_source = &points.front().source;
  size_t run_length = 0;
  for (const auto & p : points) {
    if (p.source != *run_source) {
      counts[run_source->empty() ? "unnamed source" : *run_source] += run_length;
      run_source = &p.source;
      run_length = 0;
    }
    ++run_length;
  }
  counts[run_source->empty() ? "unnamed source" : *run_source] += run_length;

  std::vector<std::pair<std::string, size_t>> sorted(counts.begin(), counts.end());
  std::stable_sort(
    sorted.begin(), sorted.end(),
    [](const auto & a, const auto & b) {return a.second > b.second;});

  std::string summary;
  for (const auto & [source, count] : sorted) {
    if (!summary.empty()) {
      summary += ", ";
    }
    summary += source + " (" + std::to_string(count) + (count == 1 ? " point)" : " points)");
  }
  return summary;
}

}  // namespace nav2_collision_monitor

#endif  // NAV2_COLLISION_MONITOR__TYPES_HPP_
