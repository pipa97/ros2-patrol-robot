cmake_minimum_required(VERSION 3.8)
project(patrol_scheduler)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# Pure C++17 patrol scheduler state machine (zero ROS dependency, gtest-tested)
add_library(patrol_core
  src/patrol_core.cpp
)
target_include_directories(patrol_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# ROS 2 LifecycleNode executable
add_executable(patrol_scheduler_node
  src/patrol_scheduler_node.cpp
  src/main.cpp
)
target_include_directories(patrol_scheduler_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(patrol_scheduler_node
  patrol_core
)
ament_target_dependencies(patrol_scheduler_node
  rclcpp
  rclcpp_lifecycle
  rclcpp_action
  lifecycle_msgs
  nav2_msgs
  nav_msgs
  sensor_msgs
  geometry_msgs
  std_msgs
  std_srvs
  tf2
  tf2_ros
)

install(TARGETS
  patrol_core
  patrol_scheduler_node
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
  ament_add_gtest(test_patrol_core test/test_patrol_core.cpp)
  if(TARGET test_patrol_core)
    target_link_libraries(test_patrol_core patrol_core)
  endif()
endif()

ament_package()
