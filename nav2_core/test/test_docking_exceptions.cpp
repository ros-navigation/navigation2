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
#include "nav2_core/docking_exceptions.hpp"

using nav2_core::DockRobotResult;

TEST(DockingExceptionsTest, DefaultCodes)
{
  EXPECT_EQ(nav2_core::DockingException("").errorCode(), DockRobotResult::UNKNOWN);
  EXPECT_EQ(nav2_core::DockingTFError("").errorCode(), DockRobotResult::UNKNOWN);
  EXPECT_EQ(nav2_core::DockNotInDB("").errorCode(), DockRobotResult::DOCK_NOT_IN_DB);
  EXPECT_EQ(nav2_core::DockNotValid("").errorCode(), DockRobotResult::DOCK_NOT_VALID);
  EXPECT_EQ(nav2_core::FailedToStage("").errorCode(), DockRobotResult::FAILED_TO_STAGE);
  EXPECT_EQ(nav2_core::FailedToDetectDock("").errorCode(), DockRobotResult::FAILED_TO_DETECT_DOCK);
  EXPECT_EQ(nav2_core::FailedToControl("").errorCode(), DockRobotResult::FAILED_TO_CONTROL);
  EXPECT_EQ(nav2_core::FailedToCharge("").errorCode(), DockRobotResult::FAILED_TO_CHARGE);
}

TEST(DockingExceptionsTest, CustomCode)
{
  EXPECT_EQ(
    nav2_core::DockingException("", DockRobotResult::TIMEOUT).errorCode(),
    DockRobotResult::TIMEOUT);
}
