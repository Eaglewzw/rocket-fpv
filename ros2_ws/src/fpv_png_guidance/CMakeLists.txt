cmake_minimum_required(VERSION 3.16)
project(fpv_png_guidance)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(gz-msgs10 REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(png_guidance_node
    src/main.cpp
    src/png_guidance_node.cpp
    src/png_guidance.cpp
)
target_include_directories(png_guidance_node PRIVATE include)
target_compile_features(png_guidance_node PRIVATE cxx_std_17)
target_compile_options(png_guidance_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(png_guidance_node rclcpp px4_msgs std_msgs)
target_link_libraries(png_guidance_node
    Eigen3::Eigen
    gz-msgs10::gz-msgs10
    gz-transport13::gz-transport13
)

install(TARGETS png_guidance_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(png_guidance_test test/png_guidance_test.cpp src/png_guidance.cpp)
    target_include_directories(png_guidance_test PRIVATE include)
    target_compile_features(png_guidance_test PRIVATE cxx_std_17)
    target_link_libraries(png_guidance_test Eigen3::Eigen)
endif()

ament_package()
