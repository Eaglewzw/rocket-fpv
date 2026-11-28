#pragma once

#include <chrono>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_rates_setpoint.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>

namespace fpv_keyboard_control
{
class Px4Offboard
{
public:
    explicit Px4Offboard(rclcpp::Node &node);
    bool ready() const;
    bool armed() const;
    bool landed() const
    {
        return landed_;
    }
    void request_land();
    bool offboard() const;
    void request_offboard();
    void request_arm(bool arm);
    void publish_target(px4_msgs::msg::TrajectorySetpoint target, uint64_t stamp);
    void publish_target(px4_msgs::msg::VehicleRatesSetpoint target, uint64_t stamp);

private:
    void vehicle_status_callback(px4_msgs::msg::VehicleStatus::ConstSharedPtr msg);
    void publish_vehicle_command(uint32_t command, float param1, float param2 = 0);
    bool landed_{};
    rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_sub_;
    px4_msgs::msg::VehicleStatus status_{};
    std::chrono::steady_clock::time_point status_time_{};
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_sub_;
    rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr mode_pub_;
    rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr trajectory_pub_;
    rclcpp::Publisher<px4_msgs::msg::VehicleRatesSetpoint>::SharedPtr rates_pub_;
    rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr command_pub_;
};
}
