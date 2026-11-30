cmake_minimum_required(VERSION 3.16)
project(fpv_target_sim)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(std_msgs REQUIRED)
add_executable(target_sim_node
    src/main.cpp
    src/target_sim_node.cpp
)
ament_target_dependencies(target_sim_node rclcpp px4_msgs std_msgs)
target_include_directories(target_sim_node PRIVATE include)
target_compile_features(target_sim_node PRIVATE cxx_std_17)
target_compile_options(target_sim_node PRIVATE -Wall -Wextra -Wpedantic)
install(TARGETS target_sim_node DESTINATION lib/${PROJECT_NAME})
ament_package()
