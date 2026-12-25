cmake_minimum_required(VERSION 3.16)
project(bones_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

find_package(ament_cmake REQUIRED)
find_package(bones_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(safety_monitor src/safety_monitor.cpp)
target_include_directories(safety_monitor PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(safety_monitor PUBLIC cxx_std_17)
target_link_libraries(safety_monitor
  rclcpp::rclcpp
  ${bones_interfaces_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
)

install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS
  safety_monitor
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_safety_rules test/test_safety_rules.cpp)
  target_include_directories(test_safety_rules PRIVATE include)
  target_compile_features(test_safety_rules PRIVATE cxx_std_17)
  add_test(NAME test_safety_rules COMMAND test_safety_rules)
endif()

ament_package()
