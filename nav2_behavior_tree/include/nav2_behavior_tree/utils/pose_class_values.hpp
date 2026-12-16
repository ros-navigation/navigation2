// Copyright (c) 2026 Origin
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

#ifndef NAV2_BEHAVIOR_TREE__UTILS__POSE_CLASS_VALUES_HPP_
#define NAV2_BEHAVIOR_TREE__UTILS__POSE_CLASS_VALUES_HPP_

#include <cstdint>

namespace nav2_behavior_tree::pose_class
{
static constexpr uint16_t UNKNOWN = 0;
static constexpr uint16_t FREE_SPACE = 1;
static constexpr uint16_t CONFINED_SPACE = 2;
static constexpr uint16_t LAST_MILE = 3;
}  // namespace nav2_behavior_tree::pose_class

#endif  // NAV2_BEHAVIOR_TREE__UTILS__POSE_CLASS_VALUES_HPP_
