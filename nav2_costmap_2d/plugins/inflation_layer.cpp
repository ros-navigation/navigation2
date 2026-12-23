// Copyright (c) 2026, Dexory (Tony Najjar)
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

#include "nav2_costmap_2d/inflation_layer.hpp"

#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <vector>
#include <algorithm>
#include <utility>
#include <cmath>

#ifdef _OPENMP
#include <omp.h>
#endif

#include "nav2_costmap_2d/costmap_math.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_costmap_2d/distance_transform.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/parameter_events_filter.hpp"

PLUGINLIB_EXPORT_CLASS(nav2_costmap_2d::InflationLayer, nav2_costmap_2d::Layer)

using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
using nav2_costmap_2d::NO_INFORMATION;
using rcl_interfaces::msg::ParameterType;

namespace nav2_costmap_2d
{

namespace
{

// Distance in cells from every cell to the nearest obstacle in its own column, capped at `cap`.
// Fills `cols` x `rows` cells of `distances` (row stride `dist_stride`) from `costs` (row stride
// `cost_stride`). Returns false if these columns hold no obstacle.
bool computeColumnDistances(
  const unsigned char * costs, unsigned int cost_stride,
  uint16_t * distances, int dist_stride, int cols, int rows,
  uint16_t cap, bool inflate_around_unknown)
{
  // The columns are swept in tiles that keep the running distances in a small local array, so
  // that the compiler can vectorize the sweeps.
  constexpr int kTile = 256;
  uint16_t current[kTile];
  const unsigned char other_obstacle = inflate_around_unknown ? NO_INFORMATION : LETHAL_OBSTACLE;
  bool found_obstacle = false;

  for (int tile_x = 0; tile_x < cols; tile_x += kTile) {
    const int n = std::min(kTile, cols - tile_x);
    uint16_t tile_has_obstacle = 0;
    std::fill_n(current, n, cap);

    // Downward sweep: distance to the nearest obstacle at or above each cell.
    for (int y = 0; y < rows; ++y) {
      const unsigned char * cost_row = costs + static_cast<size_t>(y) * cost_stride + tile_x;
      for (int x = 0; x < n; ++x) {
        const uint16_t is_obstacle =
          (cost_row[x] == LETHAL_OBSTACLE) | (cost_row[x] == other_obstacle);
        const uint16_t from_above = current[x] < cap ? current[x] + 1 : cap;
        current[x] = is_obstacle ? 0 : from_above;
        tile_has_obstacle |= is_obstacle;
      }
      std::copy_n(current, n, distances + static_cast<size_t>(y) * dist_stride + tile_x);
    }
    if (!tile_has_obstacle) {
      continue;
    }
    found_obstacle = true;

    // Upward sweep: also take the nearest obstacle below each cell into account.
    for (int y = rows - 2; y >= 0; --y) {
      uint16_t * dist_row = distances + static_cast<size_t>(y) * dist_stride + tile_x;
      for (int x = 0; x < n; ++x) {
        const uint16_t from_below = current[x] < cap ? current[x] + 1 : cap;
        current[x] = std::min(dist_row[x], from_below);
        dist_row[x] = current[x];
      }
    }
  }
  return found_obstacle;
}

// The squared distance from a cell i of a row to the nearest obstacle in column x is the parabola
// dy^2 + (i - x)^2 = g - 2 * x * i + i^2, with g = dy^2 + x^2.
struct Parabola
{
  int x;
  int64_t dy_squared;
  int64_t g;
};

// Lower envelope of the parabolas of the columns of a row whose obstacle is closer than `cap`
// (Felzenszwalb-Huttenlocher, in exact integer arithmetic). Returns the number of parabolas.
int buildLowerEnvelope(const uint16_t * row_dist, int width, uint16_t cap, Parabola * envelope)
{
  int count = 0;
  for (int x = 0; x < width; ++x) {
    if (row_dist[x] >= cap) {
      continue;
    }
    const int64_t dy_squared = static_cast<int64_t>(row_dist[x]) * row_dist[x];
    const int64_t g = dy_squared + static_cast<int64_t>(x) * x;
    // Drop the last parabola b while the new one overtakes it before b overtakes the one before
    // it (a), i.e. while s(b, new) <= s(a, b) for the intersections s, without dividing.
    while (count >= 2) {
      const Parabola & a = envelope[count - 2];
      const Parabola & b = envelope[count - 1];
      if ((g - b.g) * (b.x - a.x) > (b.g - a.g) * (x - b.x)) {
        break;
      }
      --count;
    }
    envelope[count++] = {x, dy_squared, g};
  }
  return count;
}

// Sets the cost of the cells [begin_x, end_x) of a row that are within `radius` of an obstacle,
// with `inflated_cost(old_cost, distance)`.
template<typename CostFunction>
void inflateRow(
  const uint16_t * row_dist, int width, uint16_t cap, int radius, int begin_x, int end_x,
  Parabola * envelope, unsigned char * row_costs, CostFunction inflated_cost)
{
  const int count = buildLowerEnvelope(row_dist, width, cap, envelope);
  const int64_t radius_squared = static_cast<int64_t>(radius) * radius;
  int x = begin_x;
  for (int k = 0; k < count && x < end_x; ++k) {
    const Parabola & p = envelope[k];
    // Parabola k is the nearest obstacle until the next one takes over, at the first x with
    // 2 * (next.x - p.x) * x >= next.g - p.g. Cells farther than `radius` from it are skipped.
    const bool last = k + 1 == count;
    const int64_t next_dg = last ? 1 : envelope[k + 1].g - p.g;
    const int64_t next_2dx = last ? 0 : 2 * static_cast<int64_t>(envelope[k + 1].x - p.x);
    const int right = std::min(end_x, p.x + radius + 1);
    for (x = std::max(x, p.x - radius); x < right && next_2dx * x < next_dg; ++x) {
      const int64_t dx = x - p.x;
      const int64_t sq_distance = dx * dx + p.dy_squared;
      if (sq_distance <= radius_squared) {
        row_costs[x] = inflated_cost(row_costs[x], std::sqrt(static_cast<float>(sq_distance)));
      }
    }
  }
}

}  // namespace


InflationLayer::InflationLayer()
: inflation_radius_(0),
  inscribed_radius_(0),
  custom_inscribed_radius_(-1.0),
  cost_scaling_factor_(0),
  inflate_unknown_(false),
  inflate_around_unknown_(false),
  cell_inflation_radius_(0),
  num_threads_(-1),
  resolution_(0),
  last_min_x_(std::numeric_limits<double>::lowest()),
  last_min_y_(std::numeric_limits<double>::lowest()),
  last_max_x_(std::numeric_limits<double>::max()),
  last_max_y_(std::numeric_limits<double>::max())
{
  access_ = new mutex_t();
}

InflationLayer::~InflationLayer()
{
  delete access_;
}

void
InflationLayer::updateInscribedRadius()
{
  if (custom_inscribed_radius_ >= 0.0) {
    RCLCPP_WARN(
      logger_,
      "POTENTIAL SAFETY ISSUE!!! Make sure you fully understand the consequences of changing the "
      "inscribed radius! Inflation layer is set to use a custom inscribed radius of %.3f m instead "
      "of the footprint's inscribed radius of %.3f m. This can have serious implications on the "
      "robot's safety and is not recommended unless specifically needed. This practice is intended "
      "only for controllers that are customized explicitly to feed on such data. It is NOT "
      "intended for global path planners or setups that depend on the footprint inscribed radius!",
      custom_inscribed_radius_, layered_costmap_->getInscribedRadius());
    inscribed_radius_ = custom_inscribed_radius_;
  } else {
    inscribed_radius_ = layered_costmap_->getInscribedRadius();
  }
}

void
InflationLayer::onInitialize()
{
  {
    auto node = node_.lock();
    if (!node) {
      throw std::runtime_error{"Failed to lock node"};
    }
    enabled_ = node->declare_or_get_parameter(name_ + "." + "enabled", true);
    inflation_radius_ = node->declare_or_get_parameter(name_ + "." + "inflation_radius", 0.55);
    custom_inscribed_radius_ = node->declare_or_get_parameter(
      name_ + "." + "custom_inscribed_radius", -1.0);
    cost_scaling_factor_ = node->declare_or_get_parameter(
      name_ + "." + "cost_scaling_factor", 10.0);
    inflate_unknown_ = node->declare_or_get_parameter(name_ + "." + "inflate_unknown", false);
    inflate_around_unknown_ = node->declare_or_get_parameter(
      name_ + "." + "inflate_around_unknown", false);
    num_threads_ = node->declare_or_get_parameter(
      name_ + "." + "num_threads", -1);
  }
  updateInscribedRadius();
  setCurrent(true);
  need_reinflation_ = false;
  matchSize();
}

void InflationLayer::activate()
{
  auto node = node_.lock();
  post_set_params_handler_ = node->add_post_set_parameters_callback(
    std::bind(
      &InflationLayer::updateParametersCallback,
      this, std::placeholders::_1));
  on_set_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(
      &InflationLayer::validateParameterUpdatesCallback,
      this, std::placeholders::_1));
}

void InflationLayer::deactivate()
{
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

void
InflationLayer::matchSize()
{
  std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());
  nav2_costmap_2d::Costmap2D * costmap = layered_costmap_->getCostmap();
  resolution_ = costmap->getResolution();
  cell_inflation_radius_ = cellDistance(inflation_radius_);
  computeCaches();
}

void
InflationLayer::updateBounds(
  double /*robot_x*/, double /*robot_y*/, double /*robot_yaw*/, double * min_x,
  double * min_y, double * max_x, double * max_y)
{
  std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());
  if (need_reinflation_) {
    // Reset last_* to "no expansion" values so the next cycle won't
    // merge with these full-map bounds (avoids double full-map update after reset)
    last_min_x_ = last_min_y_ = std::numeric_limits<double>::max();
    last_max_x_ = last_max_y_ = std::numeric_limits<double>::lowest();

    *min_x = std::numeric_limits<double>::lowest();
    *min_y = std::numeric_limits<double>::lowest();
    *max_x = std::numeric_limits<double>::max();
    *max_y = std::numeric_limits<double>::max();
    need_reinflation_ = false;
  } else {
    double tmp_min_x = last_min_x_;
    double tmp_min_y = last_min_y_;
    double tmp_max_x = last_max_x_;
    double tmp_max_y = last_max_y_;
    last_min_x_ = *min_x;
    last_min_y_ = *min_y;
    last_max_x_ = *max_x;
    last_max_y_ = *max_y;
    *min_x = std::min(tmp_min_x, *min_x) - inflation_radius_;
    *min_y = std::min(tmp_min_y, *min_y) - inflation_radius_;
    *max_x = std::max(tmp_max_x, *max_x) + inflation_radius_;
    *max_y = std::max(tmp_max_y, *max_y) + inflation_radius_;
  }
}

int
InflationLayer::getOptimalThreadCount()
{
#ifdef _OPENMP
  // If num_threads parameter is explicitly set (> 0), use it
  if (num_threads_ > 0) {
    RCLCPP_INFO_ONCE(
      logger_,
      "OpenMP: Using configured num_threads: %d",
      num_threads_);
    return num_threads_;
  }

  // Otherwise use auto-detection: half the available cores for memory-bound algorithms
  // Balances performance with memory bandwidth and safety on constrained systems
  // Respects OMP_NUM_THREADS environment variable
  int cpu_cores = omp_get_max_threads();
  int optimal = std::max(1, cpu_cores / 2);

  RCLCPP_INFO_ONCE(
    logger_,
    "OpenMP: %d cores available, using %d threads (auto)",
    cpu_cores, optimal);

  return optimal;
#else
  return 1;
#endif
}

void
InflationLayer::onFootprintChanged()
{
  std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());
  updateInscribedRadius();
  cell_inflation_radius_ = cellDistance(inflation_radius_);
  computeCaches();
  need_reinflation_ = true;

  if (inflation_radius_ < inscribed_radius_) {
    RCLCPP_WARN(
      logger_,
      "The configured inflation radius (%.3f) is smaller than "
      "the computed/custom inscribed radius (%.3f) of your footprint, "
      "it is highly recommended to set inflation radius to be at "
      "least as big as the inscribed radius to avoid collisions",
      inflation_radius_, inscribed_radius_);
  }

  RCLCPP_DEBUG(
    logger_, "InflationLayer::onFootprintChanged(): num footprint points: %zu,"
    " inscribed_radius_ = %.3f, inflation_radius_ = %.3f",
    layered_costmap_->getFootprint().size(), inscribed_radius_, inflation_radius_);
}

void
InflationLayer::applyInflation(
  unsigned char * master_array,
  const MatrixXfRM & distance_map,
  int min_i, int min_j, int max_i, int max_j,
  int roi_min_i, int roi_min_j,
  unsigned int size_x)
{
  const float cell_inflation_radius_f = static_cast<float>(cell_inflation_radius_);
  const int lut_max = static_cast<int>(cost_lut_.size() - 1);
  const unsigned char * lut_data = cost_lut_.data();
  const int lut_precision = COST_LUT_PRECISION;
  const bool inflate_unk = inflate_unknown_;

#ifdef _OPENMP
  const int num_threads = getOptimalThreadCount();
  #pragma omp parallel for num_threads(num_threads) schedule(dynamic, 16)
#endif
  for (int j = min_j; j < max_j; ++j) {
    const int row_offset = j * static_cast<int>(size_x);
    const int dist_row = j - roi_min_j;

    for (int i = min_i; i < max_i; ++i) {
      const float distance_cells = distance_map(dist_row, i - roi_min_i);
      if (distance_cells > cell_inflation_radius_f) {
        continue;
      }

      const unsigned int index = row_offset + i;
      const unsigned char old_cost = master_array[index];
      const unsigned int d_scaled = std::min(
        static_cast<unsigned int>(lut_max),
        static_cast<unsigned int>(distance_cells * lut_precision + 0.5f));
      const unsigned char cost = lut_data[d_scaled];

      if (old_cost == NO_INFORMATION &&
        (inflate_unk ? (cost > FREE_SPACE) : (cost >= INSCRIBED_INFLATED_OBSTACLE)))
      {
        master_array[index] = cost;
      } else {
        master_array[index] = std::max(old_cost, cost);
      }
    }
  }
}

void
InflationLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j,
  int max_i,
  int max_j)
{
  std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());
  if (!enabled_ || (cell_inflation_radius_ == 0)) {
    return;
  }

  unsigned char * master_array = master_grid.getCharMap();
  const unsigned int size_x = master_grid.getSizeInCellsX();
  const unsigned int size_y = master_grid.getSizeInCellsY();

  min_i = std::max(0, min_i);
  min_j = std::max(0, min_j);
  max_i = std::min(static_cast<int>(size_x), max_i);
  max_j = std::min(static_cast<int>(size_y), max_j);
  if (min_i >= max_i || min_j >= max_j) {
    setCurrent(true);
    return;
  }

  // Obstacles farther than the inflation radius cannot change any cost inside the update window,
  // so the distance transform only needs the window padded by that radius.
  const int radius = static_cast<int>(cell_inflation_radius_);
  const int roi_min_i = std::max(0, min_i - radius);
  const int roi_min_j = std::max(0, min_j - radius);
  const int roi_width = std::min(static_cast<int>(size_x), max_i + radius) - roi_min_i;
  const int roi_height = std::min(static_cast<int>(size_y), max_j + radius) - roi_min_j;

  // Vertical distances are capped just above the radius so that they fit in 16 bits.
  const uint16_t cap = static_cast<uint16_t>(
    std::min<int>(radius + 1, std::numeric_limits<uint16_t>::max()));
  // Left uninitialized on purpose: pass 1 writes every cell before reading it.
  std::unique_ptr<uint16_t[]> column_dist(
    new uint16_t[static_cast<size_t>(roi_width) * roi_height]);
  const unsigned char * roi_costs = master_array + static_cast<size_t>(roi_min_j) * size_x +
    roi_min_i;

  // Copied to locals: writes through master_array may alias the members otherwise.
  const unsigned char * cost_lut = cost_lut_.data();
  const int lut_max = static_cast<int>(cost_lut_.size() - 1);
  const bool inflate_unknown = inflate_unknown_;
  auto inflated_cost = [cost_lut, lut_max, inflate_unknown](unsigned char old_cost,
    float distance) {
      const unsigned char cost = cost_lut[std::min(
            lut_max, static_cast<int>(distance * COST_LUT_PRECISION + 0.5f))];
      if (old_cost == NO_INFORMATION &&
        (inflate_unknown ? (cost > FREE_SPACE) : (cost >= INSCRIBED_INFLATED_OBSTACLE)))
      {
        return cost;
      }
      return std::max(old_cost, cost);
    };

  const int num_threads = getOptimalThreadCount();
  const int num_blocks = std::min(num_threads, roi_width);
  bool has_obstacle = false;
#ifdef _OPENMP
  #pragma omp parallel num_threads(num_threads)
#endif
  {
    // Pass 1: vertical distance to the nearest obstacle. Columns are independent, so each thread
    // takes a block of them.
#ifdef _OPENMP
    #pragma omp for reduction(|| : has_obstacle)
#endif
    for (int block = 0; block < num_blocks; ++block) {
      const int first = static_cast<int>(static_cast<int64_t>(roi_width) * block / num_blocks);
      const int last = static_cast<int>(static_cast<int64_t>(roi_width) * (block + 1) / num_blocks);
      if (computeColumnDistances(
          roi_costs + first, size_x, column_dist.get() + first, roi_width, last - first,
          roi_height, cap, inflate_around_unknown_))
      {
        has_obstacle = true;
      }
    }

    // Pass 2: exact distance along each row of the update window, then the cost lookup.
    if (has_obstacle) {
      std::vector<Parabola> envelope(roi_width);
#ifdef _OPENMP
      #pragma omp for schedule(dynamic, 16)
#endif
      for (int j = min_j; j < max_j; ++j) {
        inflateRow(
          column_dist.get() + static_cast<size_t>(j - roi_min_j) * roi_width, roi_width, cap,
          radius, min_i - roi_min_i, max_i - roi_min_i, envelope.data(),
          master_array + static_cast<size_t>(j) * size_x + roi_min_i, inflated_cost);
      }
    }
  }

  setCurrent(true);
}


void
InflationLayer::computeCaches()
{
  std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());
  if (cell_inflation_radius_ == 0) {
    return;
  }

  // Generate cost lookup table for distance -> cost mapping
  const unsigned int max_dist_scaled = cell_inflation_radius_ * COST_LUT_PRECISION + 1;
  cost_lut_.resize(max_dist_scaled + 1);
  for (unsigned int d_scaled = 0; d_scaled <= max_dist_scaled; ++d_scaled) {
    const double distance = static_cast<double>(d_scaled) / COST_LUT_PRECISION;
    cost_lut_[d_scaled] = computeCost(distance);
  }
}


rcl_interfaces::msg::SetParametersResult InflationLayer::validateParameterUpdatesCallback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  for (const auto & parameter : parameters) {
    const auto & param_type = parameter.get_type();
    const auto & param_name = parameter.get_name();
    if (param_name.find(name_ + ".") != 0) {
      continue;
    }
    if (param_type == ParameterType::PARAMETER_DOUBLE) {
      if (param_name != name_ + "." + "custom_inscribed_radius" &&
        parameter.as_double() < 0.0)
      {
        RCLCPP_WARN(
        logger_, "The value of parameter '%s' is incorrectly set to %f, "
        "it should be >=0. Ignoring parameter update.",
        param_name.c_str(), parameter.as_double());
        result.successful = false;
      }
    }
  }
  return result;
}

void
InflationLayer::updateParametersCallback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());

  bool need_cache_recompute = false;

  for (const auto & parameter : parameters) {
    const auto & param_type = parameter.get_type();
    const auto & param_name = parameter.get_name();
    if (param_name.find(name_ + ".") != 0) {
      continue;
    }

    if (param_type == ParameterType::PARAMETER_DOUBLE) {
      if (param_name == name_ + "." + "inflation_radius" &&
        inflation_radius_ != parameter.as_double())
      {
        inflation_radius_ = parameter.as_double();
        need_reinflation_ = true;
        need_cache_recompute = true;
        setCurrent(false);
      } else if (param_name == name_ + "." + "custom_inscribed_radius" && // NOLINT
        custom_inscribed_radius_ != parameter.as_double())
      {
        custom_inscribed_radius_ = parameter.as_double();
        updateInscribedRadius();
        need_reinflation_ = true;
        need_cache_recompute = true;
      } else if (param_name == name_ + "." + "cost_scaling_factor" && // NOLINT
        getCostScalingFactor() != parameter.as_double())
      {
        cost_scaling_factor_ = parameter.as_double();
        need_reinflation_ = true;
        need_cache_recompute = true;
        setCurrent(false);
      }
    } else if (param_type == ParameterType::PARAMETER_INTEGER) {
      if (param_name == name_ + "." + "num_threads" && // NOLINT
        num_threads_ != parameter.as_int())
      {
        int new_value = parameter.as_int();
#ifdef _OPENMP
        if (new_value < -1) {
          RCLCPP_WARN(
            logger_,
            "Invalid num_threads value %d, must be -1 (auto) or > 0. Ignoring.",
            new_value);
        } else {
          int available_cores = omp_get_max_threads();
          if (new_value > available_cores) {
            RCLCPP_WARN(
              logger_,
              "num_threads=%d exceeds available cores (%d). Ignoring.",
              new_value, available_cores);
          } else {
            num_threads_ = new_value;
            RCLCPP_INFO(
              logger_,
              "Updated num_threads to %d %s",
              num_threads_,
              num_threads_ == -1 ? "(auto)" : "");
          }
        }
#else
        RCLCPP_WARN(
          logger_,
          "num_threads parameter ignored - OpenMP support not available. "
          "Inflation layer will use single thread.");
        num_threads_ = new_value;
#endif
      }
    } else if (param_type == ParameterType::PARAMETER_BOOL) {
      if (param_name == name_ + "." + "enabled" && enabled_ != parameter.as_bool()) {
        enabled_ = parameter.as_bool();
        need_reinflation_ = true;
        setCurrent(false);
      } else if (param_name == name_ + "." + "inflate_unknown" && // NOLINT
        inflate_unknown_ != parameter.as_bool())
      {
        inflate_unknown_ = parameter.as_bool();
        need_reinflation_ = true;
        setCurrent(false);
      } else if (param_name == name_ + "." + "inflate_around_unknown" && // NOLINT
        inflate_around_unknown_ != parameter.as_bool())
      {
        inflate_around_unknown_ = parameter.as_bool();
        need_reinflation_ = true;
        setCurrent(false);
      }
    }
  }

  if (need_cache_recompute) {
    matchSize();
  }
}

}  // namespace nav2_costmap_2d
