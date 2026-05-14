cmake_minimum_required(VERSION 3.8)
project(mag658_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(mag658_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(mag658_node src/mag658_node.cpp)
target_include_directories(mag658_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(mag658_node rclcpp mag658_msgs std_srvs)

install(TARGETS mag658_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)
ament_package()
