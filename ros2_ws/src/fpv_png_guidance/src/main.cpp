#include <memory>
#include <rclcpp/executors.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/utilities.hpp>

#include "fpv_png_guidance/png_guidance_node.hpp"

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<fpv_png_guidance::PngGuidanceNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
