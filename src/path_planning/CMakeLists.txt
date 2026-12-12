cmake_minimum_required(VERSION 3.8)
project(path_planning)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav2_util REQUIRED)

include_directories(
  include
)

set(coverage_sources
  src/coverage_grid.cpp
  src/grid_search.cpp
  src/coverage_route.cpp
  src/coverage_boundary.cpp
)

add_library(snake_planner SHARED src/snake_planner.cpp ${coverage_sources})
target_compile_features(snake_planner PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(snake_planner
  rclcpp
  rclcpp_lifecycle
  nav2_core
  nav2_costmap_2d
  nav_msgs
  geometry_msgs
  tf2_ros
  pluginlib
  nav2_util
)

install(TARGETS snake_planner
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(FILES snake_planner.xml
  DESTINATION share/${PROJECT_NAME}
)

pluginlib_export_plugin_description_file(nav2_core snake_planner.xml)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_coverage_grid test/test_coverage_grid.cpp ${coverage_sources})
  target_compile_features(test_coverage_grid PUBLIC cxx_std_17)
endif()

ament_package()
