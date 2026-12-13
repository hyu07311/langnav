cmake_minimum_required(VERSION 3.8)
project(langnav_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(gazebo_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED jsoncpp)

# 검증 로직 (ROS 무관, 단위 테스트 대상)
add_library(langnav_validator src/validator.cpp)
target_include_directories(langnav_validator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> ${JSONCPP_INCLUDE_DIRS})
target_link_libraries(langnav_validator ${JSONCPP_LIBRARIES} yaml-cpp)

add_executable(command_validator src/command_validator_node.cpp)
target_link_libraries(command_validator langnav_validator ${JSONCPP_LIBRARIES})
ament_target_dependencies(command_validator rclcpp rclcpp_action std_msgs geometry_msgs nav2_msgs)

add_executable(validate_cli src/validate_cli.cpp)
target_link_libraries(validate_cli langnav_validator)

add_executable(odom_noise src/odom_noise_node.cpp)
ament_target_dependencies(odom_noise rclcpp nav_msgs geometry_msgs tf2 tf2_ros)

add_executable(moving_obstacle src/moving_obstacle_node.cpp)
ament_target_dependencies(moving_obstacle rclcpp gazebo_msgs geometry_msgs)

install(TARGETS langnav_validator command_validator validate_cli odom_noise moving_obstacle
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_validator test/test_validator.cpp)
  target_link_libraries(test_validator langnav_validator)
endif()

ament_package()
