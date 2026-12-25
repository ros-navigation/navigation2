# Test test executors
nav2_add_gtest(test_task_executors
  test_task_executors.cpp
)
target_link_libraries(test_task_executors
  ${library_name}
  wait_at_waypoint
  photo_at_waypoint
  input_at_waypoint
  geometry_msgs::geometry_msgs
  nav2_util::nav2_util_core
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  sensor_msgs::sensor_msgs
)

# Test dynamic parameters
nav2_add_gtest(test_dynamic_parameters
  test_dynamic_parameters.cpp
)
target_link_libraries(test_dynamic_parameters
  ${library_name}
  nav2_util::nav2_util_core
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
)

# Test goal index validation
nav2_add_gtest(test_goal_index
  test_goal_index.cpp
)
target_link_libraries(test_goal_index
  ${library_name}
  nav2_msgs::nav2_msgs
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
)
