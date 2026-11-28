cmake_minimum_required(VERSION 3.8)
project(twist_converter)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(twist_to_twist_stamped src/main.cpp src/velocity_safety_node.cpp)
target_compile_features(twist_to_twist_stamped PUBLIC c_std_99 cxx_std_17)
target_include_directories(twist_to_twist_stamped PRIVATE include)
ament_target_dependencies(twist_to_twist_stamped rclcpp geometry_msgs sensor_msgs nav_msgs tf2 tf2_ros)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_braking_guard test/test_braking_guard.cpp)
  target_include_directories(test_braking_guard PRIVATE include)
  target_compile_features(test_braking_guard PUBLIC cxx_std_17)
endif()

install(TARGETS
  twist_to_twist_stamped
  DESTINATION lib/${PROJECT_NAME})

ament_package()
