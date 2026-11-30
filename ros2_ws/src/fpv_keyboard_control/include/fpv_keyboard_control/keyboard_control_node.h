#pragma once

#include <px4_msgs/msg/hover_thrust_estimate.hpp>
#include <chrono>
#include <std_msgs/msg/int32.hpp>
#include "fpv_keyboard_control/flight_targets.h"
#include "fpv_keyboard_control/px4_offboard.h"

namespace fpv_keyboard_control
{
class KeyboardControlNode : public rclcpp::Node
{
public:
    KeyboardControlNode();

private:
    void input_callback(std_msgs::msg::Int32::ConstSharedPtr msg);
    void status_callback(px4_msgs::msg::VehicleStatus::ConstSharedPtr msg);
    void position_callback(px4_msgs::msg::VehicleLocalPosition::ConstSharedPtr msg);
    Px4Offboard px4_;
    FlightTargets targets_;
    std::chrono::steady_clock::time_point last_input_{};
    int held_keys_{};
    bool acro_{}, arm_requested_{}, ready_{}, waiting_for_climb_{}, landing_requested_{};
    float hover_thrust_{0.22f}; // Airframe MPC_THR_HOVER until PX4 supplies a valid estimate.
    uint64_t last_sample_{}, arm_deadline_{}, next_request_{};
    px4_msgs::msg::VehicleLocalPosition position_;
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr position_sub_;
    rclcpp::Subscription<px4_msgs::msg::HoverThrustEstimate>::SharedPtr hover_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr keys_sub_;
};
}
