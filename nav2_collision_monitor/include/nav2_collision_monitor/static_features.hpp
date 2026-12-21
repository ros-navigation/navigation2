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

#ifndef NAV2_COLLISION_MONITOR__STATIC_FEATURES_HPP_
#define NAV2_COLLISION_MONITOR__STATIC_FEATURES_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <utility>
#include <vector>

namespace nav2_collision_monitor
{

/// Track small patches of surveyed line segments in a fixed frame.
/// History is bounded by the number of returns in two processed scans.
class StaticFeatures
{
public:
  /// Load fixed-frame line endpoints (x1, y1, x2, y2) and timing bounds in seconds.
  bool configure(
    const std::vector<double> & segments, double tolerance, double duration, double max_gap)
  {
    reset();
    lines_.clear();
    if (segments.size() % 4 != 0 ||
      !std::isfinite(tolerance) || tolerance <= 0.0 ||
      !std::isfinite(duration) || duration <= 0.0 ||
      !std::isfinite(max_gap) || max_gap <= 0.0)
    {
      return false;
    }
    for (size_t i = 0; i < segments.size(); i += 4) {
      const double x = segments[i];
      const double y = segments[i + 1];
      const double dx = segments[i + 2] - x;
      const double dy = segments[i + 3] - y;
      const double length = std::hypot(dx, dy);
      if (!std::isfinite(length) || length <= 0.0) {
        lines_.clear();
        return false;
      }
      lines_.push_back({x, y, dx / length, dy / length, length});
    }
    tolerance_ = tolerance;
    duration_ = duration;
    max_gap_ = max_gap;
    return true;
  }

  /// Drop all tracked patches and retain the configured line segments.
  void reset()
  {
    previous_.clear();
    current_.clear();
    stamp_ = 0;
  }

  /// Reprocessing the same scan for a new command cannot advance confirmation.
  bool beginScan(int64_t stamp, int64_t now)
  {
    if (stamp <= 0 || now < stamp || (now - stamp) * 1e-9 > max_gap_) {
      reset();
      return false;
    }
    if (stamp != stamp_) {
      previous_.clear();
      if (stamp > stamp_ && (stamp - stamp_) * 1e-9 <= max_gap_) {
        previous_.swap(current_);
      }
      stamp_ = stamp;
    }
    current_.clear();
    return true;
  }

  /// Return true for a fixed-frame point that matches a continuously observed patch.
  bool observe(double x, double y)
  {
    if (stamp_ == 0 || !std::isfinite(x) || !std::isfinite(y)) {
      return false;
    }
    for (size_t i = 0; i < lines_.size(); ++i) {
      const auto & line = lines_[i];
      const double dx = x - line.x;
      const double dy = y - line.y;
      const double along = dx * line.ux + dy * line.uy;
      const double across = dx * line.uy - dy * line.ux;
      if (!(along >= 0 && along <= line.length && std::abs(across) <= tolerance_)) {
        continue;
      }
      // Compare against the original position, avoiding incremental drift.
      const auto key = std::make_pair(i, std::floor(along / tolerance_));
      const auto prior = previous_.find(key);
      if (prior != previous_.end()) {
        const auto & anchor = prior->second;
        if (std::hypot(x - anchor.x, y - anchor.y) <= tolerance_) {
          current_.insert_or_assign(key, anchor);
          return (stamp_ - anchor.start) * 1e-9 >= duration_;
        }
      }
      current_.try_emplace(key, Anchor{x, y, stamp_});
      return false;
    }
    return false;
  }

private:
  struct Line
  {
    double x, y, ux, uy, length;
  };
  struct Anchor
  {
    double x, y;
    int64_t start;
  };
  std::vector<Line> lines_;
  std::map<std::pair<size_t, double>, Anchor> previous_, current_;
  int64_t stamp_{0};
  double tolerance_{0.0};
  double duration_{0.0};
  double max_gap_{0.0};
};

}  // namespace nav2_collision_monitor

#endif  // NAV2_COLLISION_MONITOR__STATIC_FEATURES_HPP_
