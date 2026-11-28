#include "fpv_keyboard_control/px4_offboard.h"

#include <cmath>

namespace fpv_keyboard_control
{
using namespace px4_msgs::msg;
using namespace std::chrono_literals;

Px4Offboard::Px4Offboard(rclcpp::Node &node)
{
    status_sub_ = node.create_subscription<VehicleStatus>("fmu/out/vehicle_status_v1", rclcpp::SensorDataQoS(),
                  std::bind(&Px4Offboard::vehicle_status_callback, this, std::placeholders::_1));
    land_sub_ = node.create_subscription<VehicleLandDetected>("fmu/out/vehicle_land_detected", rclcpp::SensorDataQoS(),
                [this](VehicleLandDetected::ConstSharedPtr msg)
    {
        landed_ = msg->landed;
    });
    mode_pub_ = node.create_publisher<OffboardControlMode>("fmu/in/offboard_control_mode", 10);
    trajectory_pub_ = node.create_publisher<TrajectorySetpoint>("fmu/in/trajectory_setpoint", 1);
    rates_pub_ = node.create_publisher<VehicleRatesSetpoint>("fmu/in/vehicle_rates_setpoint", 1);
    command_pub_ = node.create_publisher<VehicleCommand>("fmu/in/vehicle_command", 10);
}

void Px4Offboard::vehicle_status_callback(VehicleStatus::ConstSharedPtr msg)
{
    status_ = *msg;
    status_time_ = std::chrono::steady_clock::now();
}

bool Px4Offboard::ready() const
{
    return std::chrono::steady_clock::now() - status_time_ < 2s && status_.pre_flight_checks_pass;
}

bool Px4Offboard::armed() const
{
    return status_.arming_state == VehicleStatus::ARMING_STATE_ARMED;
}

bool Px4Offboard::offboard() const
{
    return status_.nav_state == VehicleStatus::NAVIGATION_STATE_OFFBOARD;
}

void Px4Offboard::publish_target(TrajectorySetpoint target, uint64_t stamp)
{
    OffboardControlMode mode{};
    mode.timestamp = target.timestamp = stamp;
    mode.position = std::isfinite(target.position[2]);
    mode.velocity = !mode.position;
    mode_pub_->publish(mode);
    if (offboard())
    {
        trajectory_pub_->publish(target);
    }
}

void Px4Offboard::publish_target(VehicleRatesSetpoint target, uint64_t stamp)
{
    OffboardControlMode mode{};
    mode.timestamp = target.timestamp = stamp;
    mode.body_rate = true;
    mode_pub_->publish(mode);
    if (offboard())
    {
        rates_pub_->publish(target);
    }
}

void Px4Offboard::publish_vehicle_command(uint32_t command, float param1, float param2)
{
    VehicleCommand msg{};
    msg.timestamp = status_.timestamp;
    msg.command = command;
    msg.param1 = param1;
    msg.param2 = param2;
    msg.target_system = status_.system_id;
    msg.target_component = 1;
    msg.source_system = 250;
    msg.source_component = 1;
    msg.from_external = true;
    command_pub_->publish(msg);
}

void Px4Offboard::request_offboard()
{
    publish_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6);
}

void Px4Offboard::request_land()
{
    publish_vehicle_command(VehicleCommand::VEHICLE_CMD_NAV_LAND, 0);
}

void Px4Offboard::request_arm(bool arm)
{
    publish_vehicle_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, arm ? 1 : 0);
}
}
