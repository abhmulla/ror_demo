cmake_minimum_required(VERSION 3.14.4)
project(ror_demo)

# C++ standard + warnings
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS filters)

# Executable
add_executable(ror_node main.cpp)
target_link_libraries (ror_node ${PCL_LIBRARIES})

add_executable(sor_node SOR.cpp)
target_link_libraries (sor_node ${PCL_LIBRARIES})

ament_target_dependencies(ror_node
  rclcpp
  sensor_msgs
  pcl_conversions
)

ament_target_dependencies(sor_node
  rclcpp
  sensor_msgs
  pcl_conversions
)


ament_package()