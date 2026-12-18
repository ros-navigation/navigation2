// Copyright (c) 2024 Open Navigation LLC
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

#ifndef NAV2_CORE__DOCKING_EXCEPTIONS_HPP_
#define NAV2_CORE__DOCKING_EXCEPTIONS_HPP_

#include <cstdint>
#include <stdexcept>
#include <string>
#include <memory>

#include "nav2_msgs/action/dock_robot.hpp"

namespace nav2_core
{

using DockRobotResult = nav2_msgs::action::DockRobot::Result;

/**
 * @class DockingException
 * @brief Base docking exception. It carries the error code that the docking server
 * reports in the action result. DockRobot and UndockRobot share their error codes.
 * Throw it directly with any DockRobot error code to abort the goal.
 */
class DockingException : public std::runtime_error
{
public:
  explicit DockingException(
    const std::string & description,
    uint16_t error_code = DockRobotResult::UNKNOWN)
  : std::runtime_error(description), error_code_(error_code) {}

  uint16_t errorCode() const {return error_code_;}

private:
  uint16_t error_code_;
};

/**
 * @class DockingTFError
 * @brief A required transform was unavailable or stale
 */
class DockingTFError : public DockingException
{
public:
  explicit DockingTFError(const std::string & description)
  : DockingException(description) {}
};

/**
 * @class DockNotInDB
 * @brief Dock was not found in the provided dock database
 */
class DockNotInDB : public DockingException
{
public:
  explicit DockNotInDB(const std::string & description)
  : DockingException(description, DockRobotResult::DOCK_NOT_IN_DB) {}
};

/**
 * @class DockNotValid
 * @brief Dock plugin provided in the database or action was invalid
 */
class DockNotValid : public DockingException
{
public:
  explicit DockNotValid(const std::string & description)
  : DockingException(description, DockRobotResult::DOCK_NOT_VALID) {}
};

/**
 * @class FailedToStage
 * @brief Failed to navigate to the staging pose
 */
class FailedToStage : public DockingException
{
public:
  explicit FailedToStage(const std::string & description)
  : DockingException(description, DockRobotResult::FAILED_TO_STAGE) {}
};

/**
 * @class FailedToDetectDock
 * @brief Failed to detect the charging dock
 */
class FailedToDetectDock : public DockingException
{
public:
  explicit FailedToDetectDock(const std::string & description)
  : DockingException(description, DockRobotResult::FAILED_TO_DETECT_DOCK) {}
};

/**
 * @class FailedToControl
 * @brief Failed to control into or out of the dock
 */
class FailedToControl : public DockingException
{
public:
  explicit FailedToControl(const std::string & description)
  : DockingException(description, DockRobotResult::FAILED_TO_CONTROL) {}
};

/**
 * @class FailedToCharge
 * @brief Failed to start charging
 */
class FailedToCharge : public DockingException
{
public:
  explicit FailedToCharge(const std::string & description)
  : DockingException(description, DockRobotResult::FAILED_TO_CHARGE) {}
};

}  // namespace nav2_core

#endif  // NAV2_CORE__DOCKING_EXCEPTIONS_HPP_
