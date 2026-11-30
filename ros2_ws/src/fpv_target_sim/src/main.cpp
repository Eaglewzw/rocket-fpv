#include <memory>
#include <rclcpp/node.hpp>
#include <rclcpp/executors.hpp>
#include <rclcpp/utilities.hpp>

#include "fpv_target_sim/target_sim_node.hpp"

int main(int argc, char *argv[])
{
    std::cout << "Starting target sim node..." << std::endl;
    setvbuf(stdout, NULL, _IONBF, BUFSIZ);
    rclcpp::init(argc, argv);
    auto node = std::make_shared<fpv_target_sim::TargetSimNode>();
    rclcpp::spin(node);
    node.reset();
    rclcpp::shutdown();
    return 0;
}
