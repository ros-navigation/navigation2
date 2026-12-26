nav2_add_gtest(test_bt_action_server test_bt_action_server.cpp)
target_link_libraries(test_bt_action_server ${library_name})
target_compile_definitions(test_bt_action_server PRIVATE
  TEST_BT_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees")

nav2_add_gtest(test_bt_utils test_bt_utils.cpp)
target_link_libraries(test_bt_utils
  ${library_name}
  geometry_msgs::geometry_msgs
)

nav2_add_gtest(test_json_utils test_json_utils.cpp)
target_link_libraries(test_json_utils
  ${library_name}
  geometry_msgs::geometry_msgs
)

nav2_add_gtest(test_loop_rate test_loop_rate.cpp)
target_link_libraries(test_loop_rate
  ${library_name}
  behaviortree_cpp::behaviortree_cpp
)

function(plugin_add_test target filename plugin)
  nav2_add_gtest(${target} ${filename})
  target_link_libraries(${target}
    geometry_msgs::geometry_msgs
    nav2_util::nav2_util_core
    behaviortree_cpp::behaviortree_cpp
    ${library_name}
    ${plugin}
  )
  target_include_directories(${target}
    PRIVATE
    "$<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}/test>")
endfunction()

add_subdirectory(plugins/condition)
add_subdirectory(plugins/decorator)
add_subdirectory(plugins/control)
add_subdirectory(plugins/action)
