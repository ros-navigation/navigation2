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

#ifndef NAV2_COLLISION_MONITOR__POLE_TRACKER_HPP_
#define NAV2_COLLISION_MONITOR__POLE_TRACKER_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace nav2_collision_monitor
{

/// Evidence is collected once per distinct processed scan, independently for each pole.
class PoleTracker
{
public:
  /// Load fixed-frame (x, y, radius) triples and discard any existing scan history.
  bool configure(
    const std::vector<double> & poles, double tolerance, double duration,
    double max_gap, double acquire_distance, int min_scans)
  {
    poles_.clear();
    if (poles.empty() || poles.size() % 3 || !std::isfinite(tolerance) || tolerance <= 0 ||
      !std::isfinite(duration) || duration <= 0 || !std::isfinite(max_gap) || max_gap <= 0 ||
      !std::isfinite(acquire_distance) || acquire_distance <= 0 || min_scans < 2)
    {
      return false;
    }
    for (size_t i = 0; i < poles.size(); i += 3) {
      if (!std::isfinite(poles[i]) || !std::isfinite(poles[i + 1]) ||
        !std::isfinite(poles[i + 2]) || poles[i + 2] <= tolerance)
      {
        poles_.clear();
        return false;
      }
      poles_.push_back({poles[i], poles[i + 1], poles[i + 2], {}, {}});
    }
    tolerance_ = tolerance;
    duration_ = duration;
    max_gap_ = max_gap;
    acquire_distance_ = acquire_distance;
    min_scans_ = min_scans;
    reset();
    return true;
  }

  /// Clear the evidence for all poles without changing their surveyed positions.
  void reset()
  {
    stamp_ = 0;
    for (auto & pole : poles_) {
      pole.previous = {};
      pole.current = {};
    }
  }

  /// Set the scan timestamp in nanoseconds and the sensor origin in the feature frame.
  void beginScan(int64_t stamp, double sensor_x, double sensor_y)
  {
    if (stamp <= 0 || stamp < stamp_ || (stamp - stamp_) * 1e-9 > max_gap_) {
      reset();
    }
    for (auto & pole : poles_) {
      if (stamp != stamp_) {
        pole.previous = pole.current;
      }
      pole.current = {};
    }
    stamp_ = std::max<int64_t>(0, stamp);
    sx_ = sensor_x;
    sy_ = sensor_y;
  }

  /// A match is local to the visible surface. Never mask the entire pole neighborhood.
  double observe(double x, double y)
  {
    if (!stamp_ || !std::isfinite(x) || !std::isfinite(y)) {
      return 0.0;
    }
    for (auto & pole : poles_) {
      const double dx = x - pole.x;
      const double dy = y - pole.y;
      if (std::abs(dx) > pole.radius + tolerance_ ||
        std::abs(std::hypot(dx, dy) - pole.radius) > tolerance_ ||
        !(dx * (sx_ - x) + dy * (sy_ - y) >= 0))
      {
        continue;
      }
      auto & hit = pole.current;
      if (!hit.count) {
        hit = pole.previous;
        if (!hit.count) {
          if (std::hypot(sx_ - pole.x, sy_ - pole.y) < acquire_distance_) {
            return 0.0;
          }
          hit.start = stamp_;
        }
        if (hit.count < min_scans_) {
          ++hit.count;
        }
      }
      return score(hit);
    }
    return 0.0;
  }

  /// Get the current score in [0, 1] for a pole, indexed in configuration order.
  double confidence(size_t index) const
  {
    return score(poles_.at(index).current);
  }

private:
  struct Evidence
  {
    int64_t start = 0;
    int count = 0;
  };
  struct Pole
  {
    double x, y, radius;
    Evidence previous, current;
  };

  /// Require both time and distinct scans. The count saturates at min_scans_.
  double score(const Evidence & hit) const
  {
    if (!hit.count) {
      return 0.0;
    }
    return std::min(
      (stamp_ - hit.start) * 1e-9 / duration_, static_cast<double>(hit.count) / min_scans_);
  }

  std::vector<Pole> poles_;
  int64_t stamp_{0};
  double sx_{0}, sy_{0}, duration_{1}, max_gap_{0}, tolerance_{0}, acquire_distance_{0};
  int min_scans_{2};
};

}  // namespace nav2_collision_monitor

#endif  // NAV2_COLLISION_MONITOR__POLE_TRACKER_HPP_
