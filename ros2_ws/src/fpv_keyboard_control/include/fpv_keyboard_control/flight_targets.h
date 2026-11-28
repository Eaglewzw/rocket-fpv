#pragma once

#include <string>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_rates_setpoint.hpp>

namespace fpv_keyboard_control
{
struct FlightProfile
{
    float horizontal_speed, vertical_speed, yaw_rate, roll_pitch_rate, throttle_rate;
};

FlightProfile flight_profile(const std::string &name);

class FlightTargets
{
public:
    explicit FlightTargets(FlightProfile profile);
    void capture(const px4_msgs::msg::VehicleLocalPosition &position);
    px4_msgs::msg::TrajectorySetpoint trajectory(int keys, const px4_msgs::msg::VehicleLocalPosition &position, float dt);
    px4_msgs::msg::VehicleRatesSetpoint rates(int keys, float dt);
    void set_throttle(float throttle);

private:
    FlightProfile profile_;
    float height_z_{}, yaw_{}, throttle_{};
    bool climbing_{};
    uint8_t z_reset_{}, heading_reset_{};
};
}
