cmake_minimum_required(VERSION 3.16)
project(bones_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(safety_monitor src/safety_monitor.cpp)
target_compile_features(safety_monitor PUBLIC cxx_std_17)
target_link_libraries(safety_monitor
  rclcpp::rclcpp
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
)

install(TARGETS
  safety_monitor
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
