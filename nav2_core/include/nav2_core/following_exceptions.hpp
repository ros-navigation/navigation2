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

#ifndef NAV2_CORE__FOLLOWING_EXCEPTIONS_HPP_
#define NAV2_CORE__FOLLOWING_EXCEPTIONS_HPP_

#include <cstdint>
#include <stdexcept>
#include <string>

#include "nav2_msgs/action/follow_object.hpp"

namespace nav2_core
{

using FollowObjectResult = nav2_msgs::action::FollowObject::Result;

/**
 * @class FollowingException
 * @brief Base following exception. It carries the FollowObject error code
 * that the following server reports in the action result.
 * Throw it directly with any FollowObject error code to abort the goal.
 */
class FollowingException : public std::runtime_error
{
public:
  explicit FollowingException(
    const std::string & description,
    uint16_t error_code = FollowObjectResult::UNKNOWN)
  : std::runtime_error(description), error_code_(error_code) {}

  uint16_t errorCode() const {return error_code_;}

private:
  uint16_t error_code_;
};

/**
 * @class FollowingTFError
 * @brief A required transform was unavailable or stale
 */
class FollowingTFError : public FollowingException
{
public:
  explicit FollowingTFError(const std::string & description)
  : FollowingException(description, FollowObjectResult::TF_ERROR) {}
};

/**
 * @class FailedToDetectObject
 * @brief Failed to detect the object to follow
 */
class FailedToDetectObject : public FollowingException
{
public:
  explicit FailedToDetectObject(const std::string & description)
  : FollowingException(description, FollowObjectResult::FAILED_TO_DETECT_OBJECT) {}
};

/**
 * @class FailedToControl
 * @brief Failed to control the robot to follow object
 */
class FailedToControl : public FollowingException
{
public:
  explicit FailedToControl(const std::string & description)
  : FollowingException(description, FollowObjectResult::FAILED_TO_CONTROL) {}
};

}  // namespace nav2_core

#endif  // NAV2_CORE__FOLLOWING_EXCEPTIONS_HPP_
