# Copyright 2019 Intel Corporation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

#
# Standard Nav2 project setup
#
# @public
#
macro(nav2_package)
  if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    message(STATUS "Setting build type to Release as none was specified.")
    set(CMAKE_BUILD_TYPE "Release" CACHE
        STRING "Choose the type of build." FORCE)
    # Set the possible values of build type for cmake-gui
    set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS
      "Debug" "Release" "MinSizeRel" "RelWithDebInfo")
  endif()

  # Default to C++20
  if(NOT CMAKE_CXX_STANDARD)
    if("cxx_std_20" IN_LIST CMAKE_CXX_COMPILE_FEATURES)
      set(CMAKE_CXX_STANDARD 20)
    else()
      message(FATAL_ERROR "cxx_std_20 could not be found.")
    endif()
  endif()

  option(NAV2_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" ON)

  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU" OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    set(NAV2_COMPILE_OPTIONS -Wall -Wextra -Wpedantic -Wdeprecated -fPIC -Wshadow -Wnull-dereference)
    if(NAV2_WARNINGS_AS_ERRORS)
      list(APPEND NAV2_COMPILE_OPTIONS -Werror)
    endif()
    add_compile_options(${NAV2_COMPILE_OPTIONS})
    add_compile_options("$<$<COMPILE_LANGUAGE:CXX>:-Wnon-virtual-dtor>")
  endif()

  option(COVERAGE_ENABLED "Enable code coverage" FALSE)
  if(COVERAGE_ENABLED)
    add_compile_options(--coverage)
    set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} --coverage")
    set(CMAKE_SHARED_LINKER_FLAGS "${CMAKE_SHARED_LINKER_FLAGS} --coverage")
  endif()

  set(NAV2_SANITIZER "" CACHE STRING "Sanitizer to build with: address, thread or empty for none")
  set_property(CACHE NAV2_SANITIZER PROPERTY STRINGS "" "address" "thread")
  if(NAV2_SANITIZER)
    if(NOT NAV2_SANITIZER MATCHES "^(address|thread)$")
      message(FATAL_ERROR
        "NAV2_SANITIZER must be 'address' or 'thread', got '${NAV2_SANITIZER}'")
    endif()
    add_compile_options(-fsanitize=${NAV2_SANITIZER} -fno-omit-frame-pointer -g)
    add_link_options(-fsanitize=${NAV2_SANITIZER})
    if(NAV2_SANITIZER STREQUAL "address")
      # Eigen changes how it allocates memory when this macro is set. That crashes when
      # memory is passed to or from ROS libraries that are not built with the sanitizer.
      add_compile_options(-U__SANITIZE_ADDRESS__)
    endif()
  endif()

  # Keep libraries mapped after dlclose().
  # Allows nodes to clean up after entities that a plugin created, after plugin unload.
  include(CheckLinkerFlag)
  check_linker_flag(CXX "LINKER:-z,nodelete" NAV2_LINKER_HAS_NODELETE)
  if(NAV2_LINKER_HAS_NODELETE)
    set(CMAKE_SHARED_LINKER_FLAGS "${CMAKE_SHARED_LINKER_FLAGS} -Wl,-z,nodelete")
    set(CMAKE_MODULE_LINKER_FLAGS "${CMAKE_MODULE_LINKER_FLAGS} -Wl,-z,nodelete")
  endif()

  # Defaults for Microsoft C++ compiler
  if(MSVC)
    # https://blog.kitware.com/create-dlls-on-windows-without-declspec-using-new-cmake-export-all-feature/
    set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)

    # Enable Math Constants
    # https://docs.microsoft.com/en-us/cpp/c-runtime-library/math-constants?view=vs-2019
    add_compile_definitions(
      _USE_MATH_DEFINES
    )
  endif()
endmacro()

# The ros_isolated functions only exist in Kilted and newer releases
option(USE_ISOLATED_TESTS "Enable ros_isolated_test" OFF)

function(nav2_add_test target)
  if(COMMAND ament_add_ros_isolated_test AND USE_ISOLATED_TESTS)
    ament_add_ros_isolated_test(${target} ${ARGN})
  else()
    ament_add_test(${target} ${ARGN})
  endif()
endfunction()

function(nav2_add_gtest target)
  if(COMMAND ament_add_ros_isolated_gtest AND USE_ISOLATED_TESTS)
    ament_add_ros_isolated_gtest(${target} ${ARGN})
  else()
    ament_add_gtest(${target} ${ARGN})
  endif()
endfunction()

function(nav2_add_pytest_test target)
  if(COMMAND ament_add_ros_isolated_pytest_test AND USE_ISOLATED_TESTS)
    ament_add_ros_isolated_pytest_test(${target} ${ARGN})
  else()
    ament_add_pytest_test(${target} ${ARGN})
  endif()
endfunction()

function(nav2_add_gmock target)
  if(COMMAND ament_add_ros_isolated_gmock AND USE_ISOLATED_TESTS)
    ament_add_ros_isolated_gmock(${target} ${ARGN})
  else()
    ament_add_gmock(${target} ${ARGN})
  endif()
endfunction()
