// Copyright (c) 2026 Nisarg Panchal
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

#include "nav2_mppi_controller/critic_function.hpp"
#include "nav2_mppi_controller/models/state.hpp"
#include "nav2_mppi_controller/tools/utils.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace mppi::critics
{

/**
 * @class mppi::critics::RouteDeviationCritic
 * @brief Critic objective function for bounding the cross track error from the path.
 * The path is fit into line segments with Ramer-Douglas-Peucker, so the distance of a
 * trajectory point to the path is a closed-form minimum over the segments. Inside
 * filter_dist the cost rises quadratically, beyond it a barrier rises towards
 * max_route_deviation. Trajectories leaving max_route_deviation get rejection_cost.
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

  /**
   * @struct mppi::critics::RouteDeviationCritic::Segment
   * @brief Line segment of the fitted path
   */
  struct Segment
  {
    float x{0};
    float y{0};
    float dx{0};
    float dy{0};
    float inv_length_sq{0};
  };

protected:
  /**
    * @brief Fit the path into segments with Ramer-Douglas-Peucker, so that every
    * path point stays within path_fit_tolerance of its segment
    * @param path Path to fit
    */
  void fitPath(const models::Path & path);

  /**
    * @brief Publish the fitted segments
    * @param header Header of the robot pose
    */
  void publishFit(const std_msgs::msg::Header & header);

  std::vector<Segment> segments_;
  nav2::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr fit_pub_;

  float filter_dist_{0};
  float max_route_deviation_{0};
  float rejection_cost_{0};
  float path_fit_tolerance_{0};
  int trajectory_point_step_{0};
  bool visualize_{false};
  unsigned int power_{0};
  float weight_{0};
};

}  // namespace mppi::critics

#endif  // NAV2_MPPI_CONTROLLER__CRITICS__ROUTE_DEVIATION_CRITIC_HPP_
