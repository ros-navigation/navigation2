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
#include "nav2_core/planner_exceptions.hpp"

using nav2_core::ComputePathThroughPosesResult;
using nav2_core::ComputePathToPoseResult;

void expectCodes(
  const nav2_core::PlannerException & ex, uint16_t to_pose, uint16_t through_poses)
{
  EXPECT_EQ(ex.toPoseErrorCode(), to_pose);
  EXPECT_EQ(ex.throughPosesErrorCode(), through_poses);
}

TEST(PlannerExceptionsTest, DefaultCodes)
{
  expectCodes(
    nav2_core::PlannerException(""),
    ComputePathToPoseResult::UNKNOWN, ComputePathThroughPosesResult::UNKNOWN);
  expectCodes(
    nav2_core::InvalidPlanner(""),
    ComputePathToPoseResult::INVALID_PLANNER, ComputePathThroughPosesResult::INVALID_PLANNER);
  expectCodes(
    nav2_core::StartOccupied(""),
    ComputePathToPoseResult::START_OCCUPIED, ComputePathThroughPosesResult::START_OCCUPIED);
  expectCodes(
    nav2_core::GoalOccupied(""),
    ComputePathToPoseResult::GOAL_OCCUPIED, ComputePathThroughPosesResult::GOAL_OCCUPIED);
  expectCodes(
    nav2_core::StartOutsideMapBounds(""),
    ComputePathToPoseResult::START_OUTSIDE_MAP, ComputePathThroughPosesResult::START_OUTSIDE_MAP);
  expectCodes(
    nav2_core::GoalOutsideMapBounds(""),
    ComputePathToPoseResult::GOAL_OUTSIDE_MAP, ComputePathThroughPosesResult::GOAL_OUTSIDE_MAP);
  expectCodes(
    nav2_core::NoValidPathCouldBeFound(""),
    ComputePathToPoseResult::NO_VALID_PATH, ComputePathThroughPosesResult::NO_VALID_PATH);
  expectCodes(
    nav2_core::PlannerTimedOut(""),
    ComputePathToPoseResult::TIMEOUT, ComputePathThroughPosesResult::TIMEOUT);
  expectCodes(
    nav2_core::PlannerTFError(""),
    ComputePathToPoseResult::TF_ERROR, ComputePathThroughPosesResult::TF_ERROR);
  expectCodes(
    nav2_core::NoViapointsGiven(""),
    ComputePathToPoseResult::UNKNOWN, ComputePathThroughPosesResult::NO_VIAPOINTS_GIVEN);
}

TEST(PlannerExceptionsTest, CustomCodes)
{
  expectCodes(nav2_core::PlannerException("", 250, 350), 250, 350);
}
