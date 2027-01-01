// Copyright (c) 2022 Joshua Wallace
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

#ifndef NAV2_CORE__SMOOTHER_EXCEPTIONS_HPP_
#define NAV2_CORE__SMOOTHER_EXCEPTIONS_HPP_

#include <cstdint>
#include <stdexcept>
#include <string>

#include "nav2_msgs/action/smooth_path.hpp"

namespace nav2_core
{

using SmoothPathResult = nav2_msgs::action::SmoothPath::Result;

/**
 * @class SmootherException
 * @brief Base smoother exception. It carries the SmoothPath error code
 * that the smoother server reports in the action result.
 * Throw it directly with any SmoothPath error code to abort the goal.
 */
class SmootherException : public std::runtime_error
{
public:
  explicit SmootherException(
    const std::string & description,
    uint16_t error_code = SmoothPathResult::UNKNOWN)
  : std::runtime_error(description), error_code_(error_code) {}

  uint16_t errorCode() const {return error_code_;}

private:
  uint16_t error_code_;
};

class InvalidSmoother : public SmootherException
{
public:
  explicit InvalidSmoother(const std::string & description)
  : SmootherException(description, SmoothPathResult::INVALID_SMOOTHER) {}
};

class InvalidPath : public SmootherException
{
public:
  explicit InvalidPath(const std::string & description)
  : SmootherException(description, SmoothPathResult::INVALID_PATH) {}
};

class SmootherTimedOut : public SmootherException
{
public:
  explicit SmootherTimedOut(const std::string & description)
  : SmootherException(description, SmoothPathResult::TIMEOUT) {}
};

class SmoothedPathInCollision : public SmootherException
{
public:
  explicit SmoothedPathInCollision(const std::string & description)
  : SmootherException(description, SmoothPathResult::SMOOTHED_PATH_IN_COLLISION) {}
};

class FailedToSmoothPath : public SmootherException
{
public:
  explicit FailedToSmoothPath(const std::string & description)
  : SmootherException(description, SmoothPathResult::FAILED_TO_SMOOTH_PATH) {}
};

}  // namespace nav2_core
#endif  // NAV2_CORE__SMOOTHER_EXCEPTIONS_HPP_
