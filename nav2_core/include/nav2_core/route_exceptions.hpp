// Copyright (c) 2023, Samsung Research America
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

#ifndef NAV2_CORE__ROUTE_EXCEPTIONS_HPP_
#define NAV2_CORE__ROUTE_EXCEPTIONS_HPP_

#include <cstdint>
#include <stdexcept>
#include <string>
#include <memory>

#include "nav2_msgs/action/compute_and_track_route.hpp"

namespace nav2_core
{

using ComputeAndTrackRouteResult = nav2_msgs::action::ComputeAndTrackRoute::Result;

/**
 * @class RouteException
 * @brief Base route exception. It carries the error code that the route server
 * reports in the action result. ComputeRoute and ComputeAndTrackRoute share their error codes.
 * Throw it directly with any ComputeAndTrackRoute error code to abort the goal.
 */
class RouteException : public std::runtime_error
{
public:
  explicit RouteException(
    const std::string & description,
    uint16_t error_code = ComputeAndTrackRouteResult::UNKNOWN)
  : std::runtime_error(description), error_code_(error_code) {}

  uint16_t errorCode() const {return error_code_;}

private:
  uint16_t error_code_;
};

class OperationFailed : public RouteException
{
public:
  explicit OperationFailed(const std::string & description)
  : RouteException(description, ComputeAndTrackRouteResult::OPERATION_FAILED) {}
};

class NoValidRouteCouldBeFound : public RouteException
{
public:
  explicit NoValidRouteCouldBeFound(const std::string & description)
  : RouteException(description, ComputeAndTrackRouteResult::NO_VALID_ROUTE) {}
};

class TimedOut : public RouteException
{
public:
  explicit TimedOut(const std::string & description)
  : RouteException(description, ComputeAndTrackRouteResult::TIMEOUT) {}
};

class RouteTFError : public RouteException
{
public:
  explicit RouteTFError(const std::string & description)
  : RouteException(description, ComputeAndTrackRouteResult::TF_ERROR) {}
};

class NoValidGraph : public RouteException
{
public:
  explicit NoValidGraph(const std::string & description)
  : RouteException(description, ComputeAndTrackRouteResult::NO_VALID_GRAPH) {}
};

class IndeterminantNodesOnGraph : public RouteException
{
public:
  explicit IndeterminantNodesOnGraph(const std::string & description)
  : RouteException(description, ComputeAndTrackRouteResult::INDETERMINANT_NODES_ON_GRAPH) {}
};

class InvalidEdgeScorerUse : public RouteException
{
public:
  explicit InvalidEdgeScorerUse(const std::string & description)
  : RouteException(description, ComputeAndTrackRouteResult::INVALID_EDGE_SCORER_USE) {}
};

}  // namespace nav2_core

#endif  // NAV2_CORE__ROUTE_EXCEPTIONS_HPP_
