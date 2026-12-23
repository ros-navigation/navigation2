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

#include "gtest/gtest.h"
#include "nav2_core/route_exceptions.hpp"

using nav2_core::ComputeAndTrackRouteResult;

TEST(RouteExceptionsTest, DefaultCodes)
{
  EXPECT_EQ(nav2_core::RouteException("").errorCode(), ComputeAndTrackRouteResult::UNKNOWN);
  EXPECT_EQ(
    nav2_core::OperationFailed("").errorCode(), ComputeAndTrackRouteResult::OPERATION_FAILED);
  EXPECT_EQ(
    nav2_core::NoValidRouteCouldBeFound("").errorCode(),
    ComputeAndTrackRouteResult::NO_VALID_ROUTE);
  EXPECT_EQ(nav2_core::TimedOut("").errorCode(), ComputeAndTrackRouteResult::TIMEOUT);
  EXPECT_EQ(nav2_core::RouteTFError("").errorCode(), ComputeAndTrackRouteResult::TF_ERROR);
  EXPECT_EQ(nav2_core::NoValidGraph("").errorCode(), ComputeAndTrackRouteResult::NO_VALID_GRAPH);
  EXPECT_EQ(
    nav2_core::IndeterminantNodesOnGraph("").errorCode(),
    ComputeAndTrackRouteResult::INDETERMINANT_NODES_ON_GRAPH);
  EXPECT_EQ(
    nav2_core::InvalidEdgeScorerUse("").errorCode(),
    ComputeAndTrackRouteResult::INVALID_EDGE_SCORER_USE);
}

TEST(RouteExceptionsTest, CustomCode)
{
  EXPECT_EQ(
    nav2_core::RouteException("", ComputeAndTrackRouteResult::NO_VALID_ROUTE).errorCode(),
    ComputeAndTrackRouteResult::NO_VALID_ROUTE);
}
