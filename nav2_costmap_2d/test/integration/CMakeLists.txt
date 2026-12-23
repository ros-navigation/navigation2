nav2_add_gtest(footprint_tests
  footprint_tests.cpp
)
target_link_libraries(footprint_tests
  nav2_costmap_2d_core
  layers
)

ament_add_gtest_executable(test_collision_checker_exec
  test_costmap_topic_collision_checker.cpp
)
target_link_libraries(test_collision_checker_exec
  nav2_costmap_2d_core
  nav2_costmap_2d_client
  layers
)

ament_add_gtest_executable(inflation_tests_exec
  inflation_tests.cpp
)
target_link_libraries(inflation_tests_exec
  nav2_costmap_2d_core
  layers
)

ament_add_gtest_executable(legacy_inflation_tests_exec
  legacy_inflation_tests.cpp
)
target_link_libraries(legacy_inflation_tests_exec
  nav2_costmap_2d_core
  layers
)

ament_add_gtest_executable(asymmetric_inflation_tests_exec
  asymmetric_inflation_tests.cpp
)
target_link_libraries(asymmetric_inflation_tests_exec
  nav2_costmap_2d_core
  layers
)

nav2_add_gtest(obstacle_tests
  obstacle_tests.cpp
)
target_link_libraries(obstacle_tests
  nav2_costmap_2d_core
  layers
)

nav2_add_gtest(range_tests
  range_tests.cpp
)
target_link_libraries(range_tests
  nav2_costmap_2d_core
  layers
)

ament_add_gtest_executable(plugin_container_tests_exec
  plugin_container_tests.cpp
)
target_link_libraries(plugin_container_tests_exec
  nav2_costmap_2d_core
  layers
)


nav2_add_gtest(dyn_params_tests
  dyn_params_tests.cpp
)
target_link_libraries(dyn_params_tests
  nav2_costmap_2d_core
)

ament_add_gtest_executable(test_costmap_publisher_exec
  test_costmap_2d_publisher.cpp
)
target_link_libraries(test_costmap_publisher_exec
  nav2_costmap_2d_core
  nav2_costmap_2d_client
  layers
)

ament_add_gtest_executable(test_costmap_subscriber_exec
  test_costmap_subscriber.cpp
)
target_link_libraries(test_costmap_subscriber_exec
  nav2_costmap_2d_core
  nav2_costmap_2d_client
)

ament_add_gtest_executable(test_costmap_2d_cloud_exec
  costmap_2d_cloud_test.cpp
)
target_link_libraries(test_costmap_2d_cloud_exec
  nav2_msgs::nav2_msgs
  nav2_ros_common::nav2_ros_common
  rclcpp::rclcpp
  sensor_msgs::sensor_msgs
)

nav2_add_test(test_collision_checker
  GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  COMMAND "${CMAKE_CURRENT_SOURCE_DIR}/costmap_tests_launch.py"
  WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
  ENV
    TEST_MAP=${TEST_MAP_DIR}/TenByTen.yaml
    TEST_LAUNCH_DIR=${TEST_LAUNCH_DIR}
    TEST_EXECUTABLE=$<TARGET_FILE:test_collision_checker_exec>
)

nav2_add_test(inflation_tests
  GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  COMMAND "${CMAKE_CURRENT_SOURCE_DIR}/costmap_tests_launch.py"
  WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
  ENV
    TEST_MAP=${TEST_MAP_DIR}/TenByTen.yaml
    TEST_LAUNCH_DIR=${TEST_LAUNCH_DIR}
    TEST_EXECUTABLE=$<TARGET_FILE:inflation_tests_exec>
)

nav2_add_test(asymmetric_inflation_tests
  GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  COMMAND "${CMAKE_CURRENT_SOURCE_DIR}/costmap_tests_launch.py"
  WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
  ENV
    TEST_MAP=${TEST_MAP_DIR}/TenByTen.yaml
    TEST_LAUNCH_DIR=${TEST_LAUNCH_DIR}
    TEST_EXECUTABLE=$<TARGET_FILE:asymmetric_inflation_tests_exec>
)

nav2_add_test(plugin_container_tests
  GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  COMMAND "${CMAKE_CURRENT_SOURCE_DIR}/costmap_tests_launch.py"
  WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
  ENV
    TEST_MAP=${TEST_MAP_DIR}/TenByTen.yaml
    TEST_LAUNCH_DIR=${TEST_LAUNCH_DIR}
    TEST_EXECUTABLE=$<TARGET_FILE:plugin_container_tests_exec>
    STATIC_ODOM_TO_BASE_LINK=true
)

nav2_add_test(test_costmap_publisher_exec
  GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  COMMAND "${CMAKE_CURRENT_SOURCE_DIR}/costmap_tests_launch.py"
  WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
  ENV
    TEST_MAP=${TEST_MAP_DIR}/TenByTen.yaml
    TEST_LAUNCH_DIR=${TEST_LAUNCH_DIR}
    TEST_EXECUTABLE=$<TARGET_FILE:test_costmap_publisher_exec>
    STATIC_ODOM_TO_BASE_LINK=true
)

nav2_add_test(test_costmap_subscriber_exec
  GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  COMMAND "${CMAKE_CURRENT_SOURCE_DIR}/costmap_tests_launch.py"
  WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
  ENV
    TEST_MAP=${TEST_MAP_DIR}/TenByTen.yaml
    TEST_LAUNCH_DIR=${TEST_LAUNCH_DIR}
    TEST_EXECUTABLE=$<TARGET_FILE:test_costmap_subscriber_exec>
)

nav2_add_test(test_costmap_2d_cloud
  GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  COMMAND "${CMAKE_CURRENT_SOURCE_DIR}/costmap_2d_cloud_test_launch.py"
  WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
  ENV
    CLOUD_EXECUTABLE=$<TARGET_FILE:nav2_costmap_2d_cloud>
    TEST_EXECUTABLE=$<TARGET_FILE:test_costmap_2d_cloud_exec>
)

## TODO(bpwilcox): this test (I believe) is intended to be launched with the simple_driving_test.xml,
## which has a dependency on rosbag playback
# ament_add_gtest_executable(costmap_tester
#   costmap_tester.cpp
# )
# target_link_libraries(costmap_tester
#   layers
#   nav2_costmap_2d::nav2_costmap_2d_core
#   nav2_util::nav2_utils_core
#   rclcpp::rclcpp
#   tf2_ros::tf2_ros
# )
