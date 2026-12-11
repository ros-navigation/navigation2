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
#include "nav2_core/following_exceptions.hpp"

using nav2_core::FollowObjectResult;

TEST(FollowingExceptionsTest, DefaultCodes)
{
  EXPECT_EQ(nav2_core::FollowingException("").errorCode(), FollowObjectResult::UNKNOWN);
  EXPECT_EQ(nav2_core::FollowingTFError("").errorCode(), FollowObjectResult::TF_ERROR);
  EXPECT_EQ(
    nav2_core::FailedToDetectObject("").errorCode(), FollowObjectResult::FAILED_TO_DETECT_OBJECT);
  EXPECT_EQ(nav2_core::FailedToControl("").errorCode(), FollowObjectResult::FAILED_TO_CONTROL);
}

TEST(FollowingExceptionsTest, CustomCode)
{
  EXPECT_EQ(
    nav2_core::FollowingException("", FollowObjectResult::TIMEOUT).errorCode(),
    FollowObjectResult::TIMEOUT);
}
