#include <memory>
#include <rclcpp/executors.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/utilities.hpp>

#include "fpv_vision_png/vision_png.h"

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<fpv_vision_png::VisionPng>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
