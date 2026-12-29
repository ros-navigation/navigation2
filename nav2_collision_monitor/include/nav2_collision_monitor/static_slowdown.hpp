// Copyright 2026 Navigation2 Contributors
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

#ifndef NAV2_COLLISION_MONITOR__STATIC_SLOWDOWN_HPP_
#define NAV2_COLLISION_MONITOR__STATIC_SLOWDOWN_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "nav2_collision_monitor/types.hpp"

namespace nav2_collision_monitor
{

/// Distances to a confirmed return in the base frame, in metres.
struct StaticObstaclePolicy
{
  double keep_distance{0.0};
  double slowdown_distance{0.0};
  double min_speed_ratio{0.2};

  /// Check the distances and speed fraction for the configured action type.
  bool valid(ActionType action) const
  {
    return std::isfinite(keep_distance) && keep_distance >= 0.0 &&
           (action != APPROACH || keep_distance == 0.0) &&
           std::isfinite(min_speed_ratio) && min_speed_ratio > 0.0 && min_speed_ratio < 1.0 &&
           std::isfinite(slowdown_distance) &&
           (slowdown_distance == 0.0 ||
           (action == STOP && keep_distance > 0.0 && slowdown_distance > keep_distance));
  }

  /// Interpolate the command fraction using distance from the base frame origin.
  double speedRatio(double distance) const
  {
    if (slowdown_distance == 0.0 || distance >= slowdown_distance) {
      return 1.0;
    }
    // Maintain the minimum ratio while waiting for the normal stop trigger.
    const double fraction = std::max(0.0, distance - keep_distance) /
      (slowdown_distance - keep_distance);
    return min_speed_ratio + (1.0 - min_speed_ratio) * fraction;
  }
};

/// Per-cycle result across all sources belonging to one stop polygon.
struct StopZoneResponse
{
  double distance_squared{std::numeric_limits<double>::infinity()};
  Point nearest{};

  /// Only call for returns inside the current shape, before exclusion from the stop count.
  void observe(const Point & point)
  {
    if (point.confirmed_static) {
      const double d2 = point.x * point.x + point.y * point.y;
      if (d2 < distance_squared) {
        distance_squared = d2;
        nearest = point;
      }
    }
  }

  /// Apply a triggered stop or a more restrictive slowdown and report any change.
  bool apply(
    const StaticObstaclePolicy & policy, const std::string & polygon_name,
    const Velocity & command, bool stop_triggered, std::vector<Point> stop_points,
    Action & action) const
  {
    // The regular trigger (including a held stop) takes precedence over any speed scaling.
    if (stop_triggered) {
      action.action_type = STOP;
      action.polygon_name = polygon_name;
      action.req_vel = {};
      action.triggering_points = std::move(stop_points);
      return true;
    }
    // Scale the original command once. A stronger restriction from another shape wins.
    const double ratio = policy.speedRatio(std::sqrt(distance_squared));
    const Velocity reduced = command * ratio;
    if (ratio >= 1.0 || action.action_type == STOP || !(reduced < action.req_vel)) {
      return false;
    }
    action.action_type = SLOWDOWN;
    action.polygon_name = polygon_name;
    action.req_vel = reduced;
    action.slowdown_ratio = ratio;
    action.triggering_points = {nearest};
    return true;
  }
};

/// Bound increases of speed magnitudes after a static feature limits the command.
/// State belongs to the monitor so switching velocity polygons cannot bypass recovery.
class StaticRecovery
{
public:
  /// Set forward/holonomic acceleration (m/s²) and angular acceleration (rad/s²).
  bool configure(double linear, double angular)
  {
    if (!std::isfinite(linear) || !std::isfinite(angular) || linear <= 0 || angular <= 0) {
      return false;
    }
    linear_ = linear;
    angular_ = angular;
    reset();
    return true;
  }

  /// Forget the last command on disable or deactivation.
  void reset()
  {
    active_ = false;
    polygon_.clear();
  }

  /// Apply after polygon arbitration. Never delay a lower command or a stop.
  bool apply(int64_t now, const Velocity & request, bool static_limit, Action & action)
  {
    if (!active_ && !static_limit) {
      return false;
    }
    if (static_limit) {
      polygon_ = action.polygon_name;
    }

    double scale = 1.0;
    const double speed = std::hypot(action.req_vel.x, action.req_vel.y);
    const double turn = std::abs(action.req_vel.tw);
    if (active_ && action.action_type != STOP) {
      // A clock jump or delayed callback must not give an unlimited acceleration budget.
      const double dt = std::clamp((now - stamp_) * 1e-9, 0.0, 0.1);
      if (speed > 0) {
        scale = std::min(scale, (last_speed_ + linear_ * dt) / speed);
      }
      if (turn > 0) {
        scale = std::min(scale, (last_turn_ + angular_ * dt) / turn);
      }
    }
    if (scale < 1.0) {
      action.req_vel = action.req_vel * scale;
      action.action_type = SLOWDOWN;
      action.polygon_name = polygon_;
      const double requested = std::hypot(request.x, request.y);
      action.slowdown_ratio = requested > 0 ? speed * scale / requested :
        turn * scale / std::abs(request.tw);
      if (!static_limit) {
        action.triggering_points.clear();
      }
    }
    stamp_ = now;
    last_speed_ = speed * scale;
    last_turn_ = turn * scale;
    active_ = static_limit || scale < 1.0 || action.action_type != DO_NOTHING;
    return scale < 1.0;
  }

private:
  bool active_{false};
  int64_t stamp_{0};
  double linear_{0.5};
  double angular_{1.0};
  double last_speed_{0.0};
  double last_turn_{0.0};
  std::string polygon_;
};

}  // namespace nav2_collision_monitor

#endif  // NAV2_COLLISION_MONITOR__STATIC_SLOWDOWN_HPP_
