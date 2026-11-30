cmake_minimum_required(VERSION 3.16)
project(fpv_keyboard_control)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(gz-gui8 REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Quick)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-transport13 REQUIRED)
add_executable(keyboard_control_node
    src/main.cpp
    src/keyboard_control_node.cpp
    src/flight_targets.cpp
    src/px4_offboard.cpp
)
ament_target_dependencies(keyboard_control_node rclcpp px4_msgs std_msgs)

add_library(GazeboKeyboard SHARED src/gazebo_keyboard.cpp include/fpv_keyboard_control/gazebo_keyboard.h gui/gazebo_keyboard.qrc)
set_target_properties(GazeboKeyboard PROPERTIES AUTOMOC ON AUTORCC ON)
target_include_directories(GazeboKeyboard PRIVATE include)
target_compile_features(GazeboKeyboard PRIVATE cxx_std_17)
target_link_libraries(GazeboKeyboard gz-gui8::gz-gui8 gz-plugin2::register
                      gz-transport13::gz-transport13 Qt5::Quick)
install(TARGETS GazeboKeyboard DESTINATION lib)

target_include_directories(keyboard_control_node PRIVATE include)
target_compile_features(keyboard_control_node PRIVATE cxx_std_17)
target_compile_options(keyboard_control_node PRIVATE -Wall -Wextra -Wpedantic)
install(TARGETS keyboard_control_node DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
    find_package(ament_cmake_test REQUIRED)
    set(fault_results "${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/keyboard_faults.xml")
    ament_add_test(keyboard_faults
        COMMAND "$<TARGET_FILE:Python3::Interpreter>" -B -m pytest -q -p no:cacheprovider
                "${CMAKE_CURRENT_SOURCE_DIR}/test/test_keyboard_faults.py" "--junitxml=${fault_results}"
        RESULT_FILE "${fault_results}"
        ENV "KEYBOARD_NODE=$<TARGET_FILE:keyboard_control_node>" "ROS_DOMAIN_ID=173"
            "ROS_LOCALHOST_ONLY=1" "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1")
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(flight_targets_test test/flight_targets_test.cpp src/flight_targets.cpp)
    target_include_directories(flight_targets_test PRIVATE include)
    ament_target_dependencies(flight_targets_test px4_msgs)
endif()
ament_package()
