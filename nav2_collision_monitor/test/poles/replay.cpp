// Copyright 2026 Navigation2 Contributors
// SPDX-License-Identifier: Apache-2.0
#include <cmath>
#include <cstdint>
#include <vector>

#include "nav2_collision_monitor/pole_tracker.hpp"
#include "nav2_collision_monitor/static_slowdown.hpp"
#include "nav2_collision_monitor/types.hpp"

// Single-process adapter for offline NumPy arrays. One tracker per recording.
static nav2_collision_monitor::PoleTracker tracker;
static nav2_collision_monitor::StaticRecovery recovery;

extern "C" bool configure(const double * poles, int count)
{
  recovery.reset();
  return tracker.configure(std::vector<double>(poles, poles + 3 * count), 0.02, 2.0, 0.25, 3.0, 10);
}

extern "C" void reset_history()
{
  tracker.reset();
  recovery.reset();
}

// With no recorded request use a unit command and return only the geometric speed ratio.
extern "C" double process(
  int64_t stamp, double x, double y, const double * points, int n,
  double * scores, int count, double * keep, const double * inside, double * distance,
  double request)
{
  const nav2_collision_monitor::StaticObstaclePolicy policy{
    request > 0.6 ? 0.70 : 0.55, request > 0.6 ? 1.90 : 1.75, 0.20};
  nav2_collision_monitor::StopZoneResponse zone;
  int retained = 0;
  tracker.beginScan(stamp, x, y);
  for (int i = 0; i < n; ++i) {
    const auto * p = points + 4 * i;
    nav2_collision_monitor::Point point{p[0], p[1]};
    point.confirmed_static = tracker.observe(p[2], p[3]) >= 1.0;
    keep[i] = point.keepForCollision(policy.keep_distance);
    if (inside[i]) {
      zone.observe(point);
      retained += keep[i] != 0.0;
    }
  }
  for (int i = 0; i < count; ++i) {
    scores[i] = tracker.confidence(i);
  }
  *distance = std::isfinite(zone.distance_squared) ? std::sqrt(zone.distance_squared) : -1.0;
  const nav2_collision_monitor::Velocity command{request > 0 ? request : 1.0, 0, 0};
  nav2_collision_monitor::Action action{nav2_collision_monitor::DO_NOTHING, command, "", {}};
  zone.apply(policy, "Stop", command, retained >= 3, {}, action);
  if (request > 0) {
    recovery.apply(stamp, command, action.action_type == nav2_collision_monitor::SLOWDOWN, action);
  }
  return action.req_vel.x;
}
