#include "fpv_keyboard_control/keyboard_control_node.h"

#include <memory>

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<fpv_keyboard_control::KeyboardControlNode>());
    rclcpp::shutdown();
    return 0;
}
