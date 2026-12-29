// Copyright (c) 2023 Open Navigation LLC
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

#include "nav2_mppi_controller/critics/path_align_critic.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace mppi::critics
{

namespace
{
// Two-part Cody-Waite 2*pi constants for branchless SIMD float32 angle wrapping.
// kTwoPiHi has 16 significant mantissa bits so k * kTwoPiHi is exact for |k| <= 256.
constexpr float kTwoPiHi = 6.28314208984375f;        // 0x1.921fp+2f
constexpr float kTwoPiLo = 4.3217335836476925e-5f;   // 2*pi - kTwoPiHi
constexpr float kInvTwoPi = 1.0f / (2.0f * M_PIF);

// L1-resident batch tile size and arc-length lookup table resolution.
constexpr size_t kBatchTileSize = 256u;
constexpr uint32_t kPathLutSize = 256u;

inline float wrapAngleFloat(const float diff)
{
  const float k = std::nearbyintf(diff * kInvTwoPi);
  return (diff - k * kTwoPiHi) - k * kTwoPiLo;
}

inline uint32_t findClosestPathPtLinear(
  const float * __restrict path_dist,
  const uint32_t path_size,
  const float dist)
{
  uint32_t i = 1u;
  while (i < path_size && !(path_dist[i] > dist)) {
    ++i;
  }
  if (i == path_size) {
    return path_size - 1u;
  }
  return (dist - path_dist[i - 1u] < path_dist[i] - dist) ? (i - 1u) : i;
}

}  // namespace

void PathAlignCritic::initialize()
{
  auto getParentParam = parameters_handler_->getParamGetter(parent_name_);
  auto getParam = parameters_handler_->getParamGetter(name_);
  getParam(power_, "cost_power", 1);
  getParam(weight_, "cost_weight", 10.0f);
  getParam(max_path_occupancy_ratio_, "max_path_occupancy_ratio", 0.07f);
  getParam(offset_from_furthest_, "offset_from_furthest", 20);
  getParam(trajectory_point_step_, "trajectory_point_step", 4);
  getParam(
    threshold_to_consider_,
    "threshold_to_consider", 0.5f);
  getParam(use_path_orientations_, "use_path_orientations", false);

  RCLCPP_INFO(
    logger_,
    "ReferenceTrajectoryCritic instantiated with %d power and %f weight",
    power_, weight_);
}

void PathAlignCritic::score(CriticData & data)
{
  if (!enabled_ || data.state.local_path_length < threshold_to_consider_) {
    return;
  }

  // Don't apply when first getting bearing w.r.t. the path
  utils::setPathFurthestPointIfNotSet(data);
  // Up to furthest only, closest path point is always 0 from path handler
  const size_t path_segments_count = *data.furthest_reached_path_point;
  float path_segments_flt = static_cast<float>(path_segments_count);
  if (path_segments_count < offset_from_furthest_ || path_segments_count == 0u) {
    return;
  }

  // Don't apply when dynamic obstacles are blocking significant proportions of the local path
  utils::setPathCostsIfNotSet(data, costmap_ros_);
  const std::vector<bool> & path_pts_valid = *data.path_pts_valid;
  float invalid_ctr = 0.0f;
  for (size_t i = 0; i < path_segments_count; i++) {
    if (!path_pts_valid[i]) {invalid_ctr += 1.0f;}
    if (invalid_ctr / path_segments_flt > max_path_occupancy_ratio_ && invalid_ctr > 2.0f) {
      return;
    }
  }

  const size_t batch_size = static_cast<size_t>(data.trajectories.x.rows());
  const int traj_cols = static_cast<int>(data.trajectories.x.cols());
  if (batch_size == 0u || traj_cols < 1 || trajectory_point_step_ < 1) {
    return;
  }

  const int traj_sampled_size = (traj_cols - 1) / trajectory_point_step_ + 1;
  if (traj_sampled_size < 2) {
    return;
  }

  const bool all_path_pts_valid = (invalid_ctr == 0.0f);
  const uint32_t path_size = static_cast<uint32_t>(path_segments_count);
  const uint32_t last_path_idx = path_size - 1u;

  // Reuse thread-local buffers across control cycles to avoid steady-state heap allocations.
  thread_local std::vector<float> path_dist_buf;
  thread_local std::vector<uint8_t> path_valid_buf;
  if (path_dist_buf.size() < path_segments_count) {
    path_dist_buf.resize(path_segments_count);
  }

  const float * __restrict path_x = data.path.x.data();
  const float * __restrict path_y = data.path.y.data();
  const float * __restrict path_yaws = data.path.yaws.data();
  float * __restrict path_dist = path_dist_buf.data();

  // Compute cumulative arc-length along the pruned reference path.
  path_dist[0] = 0.0f;
  for (size_t i = 1; i < path_segments_count; ++i) {
    const float dx = path_x[i] - path_x[i - 1];
    const float dy = path_y[i] - path_y[i - 1];
    path_dist[i] = path_dist[i - 1] + std::sqrt(dx * dx + dy * dy);
  }

  uint8_t * __restrict path_valid = nullptr;
  if (!all_path_pts_valid) {
    if (path_valid_buf.size() < path_segments_count) {
      path_valid_buf.resize(path_segments_count);
    }
    path_valid = path_valid_buf.data();
    for (size_t i = 0; i < path_segments_count; ++i) {
      path_valid[i] = path_pts_valid[i] ? 1u : 0u;
    }
  }

  // Build an O(1) uniform arc-length bucket table mapping integrated trajectory
  // distance directly to a tight lower bound on the upper_bound index in path_dist.
  const float total_path_len = path_dist[last_path_idx];
  const bool path_len_finite = std::isfinite(total_path_len);
  const bool use_lut = (total_path_len > 0.0f && path_len_finite && path_size > 1u);
  const float inv_bucket_width =
    use_lut ? (static_cast<float>(kPathLutSize) / total_path_len) : 0.0f;

  alignas(64) uint32_t lut_lo[kPathLutSize];
  uint32_t max_bucket_span = 0u;
  if (use_lut) {
    uint32_t first_pos = 1u;
    while (first_pos < last_path_idx && !(path_dist[first_pos] > 0.0f)) {
      ++first_pos;
    }
    uint32_t lo = first_pos;
    uint32_t hi = first_pos;
    for (uint32_t b = 0u; b < kPathLutSize; ++b) {
      const float bf = static_cast<float>(b);
      while (lo < last_path_idx && path_dist[lo] * inv_bucket_width < bf) {
        ++lo;
      }
      if (hi < lo) {
        hi = lo;
      }
      if (b + 1u < kPathLutSize) {
        const float bf1 = static_cast<float>(b + 1u);
        while (hi < last_path_idx && !(path_dist[hi] * inv_bucket_width > bf1)) {
          ++hi;
        }
      } else {
        while (hi < last_path_idx && path_dist[hi] < total_path_len) {
          ++hi;
        }
      }
      lut_lo[b] = lo;
      const uint32_t span = hi - lo;
      if (span > max_bucket_span) {
        max_bucket_span = span;
      }
    }
  }

  float * __restrict costs_base = data.costs.data();
  const float weight = weight_;
  const unsigned int power = power_;
  const float all_samples_flt = static_cast<float>(traj_sampled_size - 1);
  const bool use_orient = use_path_orientations_;

  // Stack-allocated L1-resident tile buffers for column-major traversal.
  alignas(64) float summed_dist[kBatchTileSize];
  alignas(64) float traj_dist[kBatchTileSize];
  alignas(64) uint32_t num_samples[kBatchTileSize];
  alignas(64) float ref_x[kBatchTileSize];
  alignas(64) float ref_y[kBatchTileSize];
  alignas(64) float ref_theta[kBatchTileSize];
  alignas(64) uint32_t pt_buf[kBatchTileSize];
  alignas(64) float valid_f[kBatchTileSize];

  for (size_t t0 = 0; t0 < batch_size; t0 += kBatchTileSize) {
    const size_t tile_len = std::min(kBatchTileSize, batch_size - t0);
    for (size_t i = 0; i < tile_len; ++i) {
      summed_dist[i] = 0.0f;
      traj_dist[i] = 0.0f;
    }
    if (!all_path_pts_valid) {
      for (size_t i = 0; i < tile_len; ++i) {
        num_samples[i] = 0u;
      }
    }

    const float * __restrict x_prev = data.trajectories.x.col(0).data() + t0;
    const float * __restrict y_prev = data.trajectories.y.col(0).data() + t0;

    for (int p = 1; p < traj_sampled_size; ++p) {
      const int col = p * trajectory_point_step_;
      const float * __restrict x_curr = data.trajectories.x.col(col).data() + t0;
      const float * __restrict y_curr = data.trajectories.y.col(col).data() + t0;

      // Stage 1: Contiguous stride-1 SIMD trajectory arc-length integration.
      for (size_t i = 0; i < tile_len; ++i) {
        const float dx = x_curr[i] - x_prev[i];
        const float dy = y_curr[i] - y_prev[i];
        traj_dist[i] += std::sqrt(dx * dx + dy * dy);
      }

      // Stage 2a: Exact closest path index lookup (branchless O(1) via LUT).
      if (use_lut) {
        if (max_bucket_span <= 1u) {
          for (size_t i = 0; i < tile_len; ++i) {
            const float d = traj_dist[i];
            const bool in_range = (d < total_path_len);
            const uint32_t b_raw =
              in_range ? static_cast<uint32_t>(d * inv_bucket_width) : (kPathLutSize - 1u);
            const uint32_t bc = (b_raw < kPathLutSize) ? b_raw : (kPathLutSize - 1u);
            uint32_t u = lut_lo[bc];
            u += static_cast<uint32_t>(u < last_path_idx && !(path_dist[u] > d));
            const uint32_t pt_in = (d - path_dist[u - 1u] < path_dist[u] - d) ? (u - 1u) : u;
            pt_buf[i] = in_range ? pt_in : last_path_idx;
          }
        } else if (max_bucket_span == 2u) {
          for (size_t i = 0; i < tile_len; ++i) {
            const float d = traj_dist[i];
            const bool in_range = (d < total_path_len);
            const uint32_t b_raw =
              in_range ? static_cast<uint32_t>(d * inv_bucket_width) : (kPathLutSize - 1u);
            const uint32_t bc = (b_raw < kPathLutSize) ? b_raw : (kPathLutSize - 1u);
            uint32_t u = lut_lo[bc];
            u += static_cast<uint32_t>(u < last_path_idx && !(path_dist[u] > d));
            u += static_cast<uint32_t>(u < last_path_idx && !(path_dist[u] > d));
            const uint32_t pt_in = (d - path_dist[u - 1u] < path_dist[u] - d) ? (u - 1u) : u;
            pt_buf[i] = in_range ? pt_in : last_path_idx;
          }
        } else {
          for (size_t i = 0; i < tile_len; ++i) {
            const float d = traj_dist[i];
            if (!(d < total_path_len)) {
              pt_buf[i] = last_path_idx;
              continue;
            }
            const uint32_t b_raw = static_cast<uint32_t>(d * inv_bucket_width);
            const uint32_t bc = (b_raw < kPathLutSize) ? b_raw : (kPathLutSize - 1u);
            uint32_t u = lut_lo[bc];
            while (u < last_path_idx && !(path_dist[u] > d)) {
              ++u;
            }
            pt_buf[i] = (d - path_dist[u - 1u] < path_dist[u] - d) ? (u - 1u) : u;
          }
        }
      } else if (!path_len_finite) {
        for (size_t i = 0; i < tile_len; ++i) {
          pt_buf[i] = findClosestPathPtLinear(path_dist, path_size, traj_dist[i]);
        }
      } else {
        for (size_t i = 0; i < tile_len; ++i) {
          pt_buf[i] = last_path_idx;
        }
      }

      // Stage 2b: Gather reference poses into L1-resident contiguous tile buffers.
      if (all_path_pts_valid) {
        if (use_orient) {
          for (size_t i = 0; i < tile_len; ++i) {
            const uint32_t pt = pt_buf[i];
            ref_x[i] = path_x[pt];
            ref_y[i] = path_y[pt];
            ref_theta[i] = path_yaws[pt];
          }
        } else {
          for (size_t i = 0; i < tile_len; ++i) {
            const uint32_t pt = pt_buf[i];
            ref_x[i] = path_x[pt];
            ref_y[i] = path_y[pt];
          }
        }
      } else {
        for (size_t i = 0; i < tile_len; ++i) {
          const uint32_t pt = pt_buf[i];
          const uint8_t v = path_valid[pt];
          valid_f[i] = static_cast<float>(v);
          num_samples[i] += v;
          ref_x[i] = path_x[pt];
          ref_y[i] = path_y[pt];
          if (use_orient) {
            ref_theta[i] = path_yaws[pt];
          }
        }
      }

      // Stage 3: Pure SIMD alignment distance (+ float32 orientation wrapping).
      // The nearest path point to align to needs to be not in collision, else
      // let the obstacle critic take over in this region due to dynamic obstacles.
      if (all_path_pts_valid) {
        if (use_orient) {
          const float * __restrict yaw_curr = data.trajectories.yaws.col(col).data() + t0;
          for (size_t i = 0; i < tile_len; ++i) {
            const float dx = ref_x[i] - x_curr[i];
            const float dy = ref_y[i] - y_curr[i];
            const float dyaw = wrapAngleFloat(yaw_curr[i] - ref_theta[i]);
            summed_dist[i] += std::sqrt(dx * dx + dy * dy + dyaw * dyaw);
          }
        } else {
          for (size_t i = 0; i < tile_len; ++i) {
            const float dx = ref_x[i] - x_curr[i];
            const float dy = ref_y[i] - y_curr[i];
            summed_dist[i] += std::sqrt(dx * dx + dy * dy);
          }
        }
      } else {
        if (use_orient) {
          const float * __restrict yaw_curr = data.trajectories.yaws.col(col).data() + t0;
          for (size_t i = 0; i < tile_len; ++i) {
            const float dx = ref_x[i] - x_curr[i];
            const float dy = ref_y[i] - y_curr[i];
            const float dyaw = wrapAngleFloat(yaw_curr[i] - ref_theta[i]);
            const float dist = std::sqrt(dx * dx + dy * dy + dyaw * dyaw);
            summed_dist[i] += (valid_f[i] != 0.0f) ? dist : 0.0f;
          }
        } else {
          for (size_t i = 0; i < tile_len; ++i) {
            const float dx = ref_x[i] - x_curr[i];
            const float dy = ref_y[i] - y_curr[i];
            const float dist = std::sqrt(dx * dx + dy * dy);
            summed_dist[i] += (valid_f[i] != 0.0f) ? dist : 0.0f;
          }
        }
      }

      x_prev = x_curr;
      y_prev = y_curr;
    }

    // Stage 4: Fused in-place accumulation into data.costs without temporary Eigen arrays.
    float * __restrict costs_out = costs_base + t0;
    if (all_path_pts_valid) {
      if (power == 2u) {
        for (size_t i = 0; i < tile_len; ++i) {
          const float wc = (summed_dist[i] / all_samples_flt) * weight;
          costs_out[i] += wc * wc;
        }
      } else if (power > 1u) {
        const float pf = static_cast<float>(power);
        for (size_t i = 0; i < tile_len; ++i) {
          const float wc = (summed_dist[i] / all_samples_flt) * weight;
          costs_out[i] += std::pow(wc, pf);
        }
      } else {
        for (size_t i = 0; i < tile_len; ++i) {
          costs_out[i] += (summed_dist[i] / all_samples_flt) * weight;
        }
      }
    } else {
      if (power == 2u) {
        for (size_t i = 0; i < tile_len; ++i) {
          if (num_samples[i] > 0u) {
            const float wc = (summed_dist[i] / static_cast<float>(num_samples[i])) * weight;
            costs_out[i] += wc * wc;
          }
        }
      } else if (power > 1u) {
        const float pf = static_cast<float>(power);
        for (size_t i = 0; i < tile_len; ++i) {
          if (num_samples[i] > 0u) {
            const float wc = (summed_dist[i] / static_cast<float>(num_samples[i])) * weight;
            costs_out[i] += std::pow(wc, pf);
          }
        }
      } else {
        for (size_t i = 0; i < tile_len; ++i) {
          if (num_samples[i] > 0u) {
            costs_out[i] += (summed_dist[i] / static_cast<float>(num_samples[i])) * weight;
          }
        }
      }
    }
  }
}

}  // namespace mppi::critics

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
  mppi::critics::PathAlignCritic,
  mppi::critics::CriticFunction)
