cmake_minimum_required(VERSION 3.8)
project(safety_watchdog)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# Pure C++ core state machine library (unit-tested with gtest)
add_library(watchdog_core
  src/watchdog_core.cpp
)
target_include_directories(watchdog_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# ROS 2 watchdog node executable
add_executable(safety_watchdog_node
  src/safety_watchdog_node.cpp
  src/main.cpp
)
target_include_directories(safety_watchdog_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(safety_watchdog_node
  watchdog_core
)
ament_target_dependencies(safety_watchdog_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  std_msgs
  std_srvs
  action_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

install(TARGETS
  watchdog_core
  safety_watchdog_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_watchdog_core test/test_watchdog_core.cpp)
  if(TARGET test_watchdog_core)
    target_link_libraries(test_watchdog_core watchdog_core)
  endif()
endif()

ament_package()
