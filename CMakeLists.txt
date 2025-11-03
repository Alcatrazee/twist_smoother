cmake_minimum_required(VERSION 3.8)
project(smooth_teleop_twist)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclpy REQUIRED)


add_executable(vel_smoother src/smoother.cpp)
ament_target_dependencies(vel_smoother rclcpp geometry_msgs rclcpp)


install(TARGETS
  vel_smoother
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY 
  launch 
  config
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
