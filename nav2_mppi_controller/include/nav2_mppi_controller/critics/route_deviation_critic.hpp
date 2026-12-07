// Copyright (c) 2026 Nisarg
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

#ifndef NAV2_MPPI_CONTROLLER__CRITICS__ROUTE_DEVIATION_CRITIC_HPP_
#define NAV2_MPPI_CONTROLLER__CRITICS__ROUTE_DEVIATION_CRITIC_HPP_

#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_mppi_controller/critic_function.hpp"

namespace mppi::critics
{

/**
 * @class mppi::critics::RouteDeviationCritic
 * @brief Critic objective function for bounding the cross track error from the path
 *
 * Each cycle builds a grid around the path holding every cell's distance to the path, so a
 * trajectory pose is scored by one lookup, checking every trajectory_point_step-th pose.
 * Inside filter_dist the cost is (distance / filter_dist)^2, beyond it a barrier rises towards
 * max_route_deviation. A trajectory scores (cost_weight * mean cost)^cost_power, or
 * rejection_cost once any checked pose is beyond max_route_deviation.
 */
class RouteDeviationCritic : public CriticFunction
{
public:
  /**
    * @brief Initialize critic
    */
  void initialize() override;

  /**
   * @brief Evaluate cost related to the cross track error of each trajectory
   *
   * @param costs [out] add route deviation cost values to this tensor
   */
  void score(CriticData & data) override;

protected:
  float filter_dist_{0.3f};
  float max_route_deviation_{1.0f};
  float rejection_cost_{1000.0f};
  unsigned int power_{1};
  float weight_{5.0f};
  int trajectory_point_step_{4};
  float grid_resolution_{0.05f};
  bool publish_grid_{false};

  nav_msgs::msg::Path path_;
  std::vector<float> distance_grid_;
  nav2::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
};

}  // namespace mppi::critics

#endif  // NAV2_MPPI_CONTROLLER__CRITICS__ROUTE_DEVIATION_CRITIC_HPP_
