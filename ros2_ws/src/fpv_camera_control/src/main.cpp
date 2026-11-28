#include "fpv_camera_control/camera_control_node.h"

#include <memory>

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<fpv_camera_control::CameraControlNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
