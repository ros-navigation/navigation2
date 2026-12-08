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
#include "nav2_core/smoother_exceptions.hpp"

using nav2_core::SmoothPathResult;

TEST(SmootherExceptionsTest, DefaultCodes)
{
  EXPECT_EQ(nav2_core::SmootherException("").errorCode(), SmoothPathResult::UNKNOWN);
  EXPECT_EQ(nav2_core::InvalidSmoother("").errorCode(), SmoothPathResult::INVALID_SMOOTHER);
  EXPECT_EQ(nav2_core::InvalidPath("").errorCode(), SmoothPathResult::INVALID_PATH);
  EXPECT_EQ(nav2_core::SmootherTimedOut("").errorCode(), SmoothPathResult::TIMEOUT);
  EXPECT_EQ(
    nav2_core::SmoothedPathInCollision("").errorCode(),
    SmoothPathResult::SMOOTHED_PATH_IN_COLLISION);
  EXPECT_EQ(nav2_core::FailedToSmoothPath("").errorCode(), SmoothPathResult::FAILED_TO_SMOOTH_PATH);
}

TEST(SmootherExceptionsTest, CustomCode)
{
  EXPECT_EQ(
    nav2_core::SmootherException("", SmoothPathResult::TIMEOUT).errorCode(),
    SmoothPathResult::TIMEOUT);
}
