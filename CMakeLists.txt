cmake_minimum_required(VERSION 3.5)
project(ouster_angle_dist_calculator)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(PCL REQUIRED)

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/../lio_sam_ouster/include
)

add_executable(angle_dist_calculator_node src/angle_dist_calculator_node.cpp)
ament_target_dependencies(angle_dist_calculator_node rclcpp sensor_msgs pcl_conversions pcl_ros)
target_link_libraries(angle_dist_calculator_node ${PCL_LIBRARIES})

install(TARGETS angle_dist_calculator_node
  DESTINATION lib/${PROJECT_NAME})

ament_package()
