cmake_minimum_required(VERSION 3.8)
project(fpv_camera_control)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ros_gz_bridge REQUIRED)
find_package(gz-msgs10 REQUIRED)
find_package(gz-transport13 REQUIRED)

add_executable(camera_control_node
    src/main.cpp
    src/camera_control_node.cpp
)
target_include_directories(camera_control_node PRIVATE include)
target_compile_features(camera_control_node PRIVATE cxx_std_17)
target_compile_options(camera_control_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(camera_control_node rclcpp sensor_msgs std_msgs ros_gz_bridge)
target_link_libraries(camera_control_node gz-msgs10::gz-msgs10 gz-transport13::gz-transport13)

install(TARGETS camera_control_node DESTINATION lib/${PROJECT_NAME})
ament_package()
