cmake_minimum_required(VERSION 3.8)
project(pc2_to_livox2)

# Detect Raspberry-like architectures and skip build there
set(TARGET_RASPBERRY FALSE)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "armv7|aarch64")
  set(TARGET_RASPBERRY TRUE)
endif()

if(TARGET_RASPBERRY)
  message(WARNING
    "Package '${PROJECT_NAME}' will NOT be compiled because a Raspberry/ARM "
    "architecture was detected "
    "(CMAKE_SYSTEM_PROCESSOR='${CMAKE_SYSTEM_PROCESSOR}')."
  )
  find_package(ament_cmake REQUIRED)
  ament_package()
  return()
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(livox_ros_driver2 REQUIRED)

add_executable(pc2_to_livox2_node src/pc2_to_livox2_node.cpp)
ament_target_dependencies(pc2_to_livox2_node rclcpp sensor_msgs livox_ros_driver2)

install(TARGETS pc2_to_livox2_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
