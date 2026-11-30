//
// FPV 视觉检测节点入口：只启动 VisionDetectNode 单节点
//
#include <memory>
#include <rclcpp/rclcpp.hpp>

#include "vision_detect_node.h"

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    auto vision_detect_node = std::make_shared<VisionDetectNode>();

    rclcpp::spin(vision_detect_node);

    rclcpp::shutdown();
    return 0;
}
