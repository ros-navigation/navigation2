// Copyright (c) 2026 Dexory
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

#include "nav2_controller/plugins/composite_progress_checker.hpp"

#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_ros_common/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"

namespace nav2_controller
{

CompositeProgressChecker::CompositeProgressChecker()
: loader_("nav2_core", "nav2_core::ProgressChecker")
{
}

void CompositeProgressChecker::initialize(
  const nav2::LifecycleNode::WeakPtr & parent,
  const std::string & plugin_name)
{
  plugin_name_ = plugin_name;
  auto node = parent.lock();
  logger_ = node->get_logger();

  const auto names = node->declare_or_get_parameter(
    plugin_name + ".progress_checker_plugins", std::vector<std::string>{});
  if (names.empty()) {
    // Without any nested progress checker, the lack of progress would never be reported
    throw std::runtime_error(
            "No nested progress checker in parameter '" + plugin_name +
            ".progress_checker_plugins'");
  }

  // The nested progress checkers are loaded again if this one is initialized again
  checkers_.clear();
  for (const auto & name : names) {
    const std::string nested_name = plugin_name + "." + name;
    const std::string type = nav2::get_plugin_type_param(node, nested_name);
    try {
      nav2_core::ProgressChecker::Ptr checker = loader_.createUniqueInstance(type);
      checker->initialize(parent, nested_name);
      checkers_.push_back({name, type, checker, true});
    } catch (const pluginlib::PluginlibException & ex) {
      RCLCPP_FATAL(
        logger_, "%s: failed to create nested progress checker %s of type %s. Exception: %s",
        plugin_name_.c_str(), name.c_str(), type.c_str(), ex.what());
      throw;
    }
    RCLCPP_INFO(
      logger_, "%s: created nested progress checker %s of type %s",
      plugin_name_.c_str(), name.c_str(), type.c_str());
  }
}

bool CompositeProgressChecker::check(const geometry_msgs::msg::PoseStamped & current_pose)
{
  // Every nested progress checker runs at each call, so that each one keeps its state up to date
  bool progress = true;
  for (auto & nested : checkers_) {
    const bool nested_progress = nested.checker->check(current_pose);
    if (!nested_progress && nested.progress) {
      RCLCPP_WARN(
        logger_, "%s: no progress according to nested progress checker %s (%s).",
        plugin_name_.c_str(), nested.name.c_str(), nested.type.c_str());
    }
    nested.progress = nested_progress;
    progress = progress && nested_progress;
  }
  return progress;
}

void CompositeProgressChecker::reset()
{
  for (auto & nested : checkers_) {
    nested.checker->reset();
    nested.progress = true;
  }
}

}  // namespace nav2_controller

PLUGINLIB_EXPORT_CLASS(nav2_controller::CompositeProgressChecker, nav2_core::ProgressChecker)
