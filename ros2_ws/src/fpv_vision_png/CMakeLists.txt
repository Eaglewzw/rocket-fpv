cmake_minimum_required(VERSION 3.16)
project(fpv_vision_png)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(fpv_msgs REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(vision_png_node
    src/main.cpp
    src/vision_png.cpp
)
target_include_directories(vision_png_node PRIVATE include)
target_compile_features(vision_png_node PRIVATE cxx_std_17)
target_compile_options(vision_png_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(vision_png_node rclcpp px4_msgs sensor_msgs std_msgs fpv_msgs)
target_link_libraries(vision_png_node Eigen3::Eigen)

install(TARGETS vision_png_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(vision_png_test test/vision_png_test.cpp src/vision_png.cpp SKIP_LINKING_MAIN_LIBRARIES)
    target_include_directories(vision_png_test PRIVATE include)
    target_compile_features(vision_png_test PRIVATE cxx_std_17)
    ament_target_dependencies(vision_png_test rclcpp px4_msgs sensor_msgs std_msgs fpv_msgs)
    target_link_libraries(vision_png_test Eigen3::Eigen)
endif()

ament_package()
