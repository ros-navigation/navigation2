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

#include "nav_msgs/msg/path.hpp"
#include "nav2_mppi_controller/critic_function.hpp"

namespace mppi::critics
{

/**
 * @class mppi::critics::RouteDeviationCritic
 * @brief Critic objective function for bounding the cross track error from the path
 *
 * Each pose is projected onto the path near the previous pose's projection, so a looping path
 * cannot pull a pose onto a later lap. Inside filter_dist the cost is (distance / filter_dist)^2,
 * beyond it a barrier rises towards max_route_deviation. A trajectory scores
 * (cost_weight * mean cost)^cost_power, or rejection_cost once any pose is beyond max_route_deviation.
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
  float cost(float distance) const;

  float filter_dist_{0.3f};
  float max_route_deviation_{1.0f};
  float route_start_window_{1.0f};
  float projection_margin_{0.3f};
  float rejection_cost_{1000.0f};
  unsigned int power_{1};
  float weight_{5.0f};

  nav_msgs::msg::Path path_;
};

}  // namespace mppi::critics

#endif  // NAV2_MPPI_CONTROLLER__CRITICS__ROUTE_DEVIATION_CRITIC_HPP_
