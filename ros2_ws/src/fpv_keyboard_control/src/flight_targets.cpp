#include "fpv_keyboard_control/flight_targets.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include "fpv_keyboard_control/flight_keys.h"

namespace fpv_keyboard_control
{
using namespace px4_msgs::msg;
namespace
{
constexpr float rad = 0.01745329252f;
constexpr float unused = std::numeric_limits<float>::quiet_NaN();

int axis(int keys, FlightKey positive, FlightKey negative)
{
    return int(bool(keys & positive)) - int(bool(keys & negative));
}
}

FlightProfile flight_profile(const std::string &name)
{
    if (name == "medium")
    {
        return {10, 0.9f, 120 * rad, 180 * rad, 0.16f};
    }
    if (name == "slow")
    {
        return {1, 0.5f, 60 * rad, 90 * rad, 0.10f};
    }
    if (name == "unity")
    {
        return {0, 1.2f, 240 * rad, 360 * rad, 0.24f};
    }
    throw std::invalid_argument("flight_profile must be medium, slow or unity");
}

FlightTargets::FlightTargets(FlightProfile profile) : profile_(profile)
{
}

void FlightTargets::capture(const VehicleLocalPosition &position)
{
    height_z_ = position.z;
    yaw_ = position.heading;
    climbing_ = false;
    z_reset_ = position.z_reset_counter;
    heading_reset_ = position.heading_reset_counter;
}

TrajectorySetpoint FlightTargets::trajectory(int keys, const VehicleLocalPosition &position, float dt)
{
    TrajectorySetpoint target{};
    target.position.fill(unused);
    target.velocity.fill(unused);
    target.acceleration.fill(unused);
    target.jerk.fill(unused);

    if (position.heading_reset_counter != heading_reset_)
    {
        yaw_ += position.delta_heading;
        heading_reset_ = position.heading_reset_counter;
    }
    if (position.z_reset_counter != z_reset_)
    {
        height_z_ += position.delta_z;
        z_reset_ = position.z_reset_counter;
    }
    target.yawspeed = axis(keys, yaw_right, yaw_left) * profile_.yaw_rate;
    yaw_ = std::remainder(yaw_ + target.yawspeed * dt, 360 * rad);
    target.yaw = yaw_;

    const float forward = axis(keys, pitch_forward, pitch_back);
    const float right = axis(keys, roll_right, roll_left);
    const float norm = std::max(1.0f, std::hypot(forward, right));
    const float c = std::cos(position.heading);
    const float s = std::sin(position.heading);
    // Unity Angle requests a lean through horizontal acceleration. PX4 controls attitude.
    const bool unity = profile_.horizontal_speed == 0;
    auto &horizontal = unity ? target.acceleration : target.velocity;
    const float magnitude = unity ? 9.81f * std::tan(60 * rad) : profile_.horizontal_speed;
    horizontal[0] = magnitude * (c * forward - s * right) / norm;
    horizontal[1] = magnitude * (s * forward + c * right) / norm;

    const int vertical = axis(keys, descend, climb);
    if (vertical)
    {
        target.velocity[2] = vertical * profile_.vertical_speed;
    }
    else
    {
        if (climbing_)
        {
            height_z_ = position.z;
        }
        target.position[2] = height_z_;
    }
    climbing_ = vertical != 0;
    return target;
}

void FlightTargets::set_throttle(float throttle)
{
    throttle_ = std::clamp(throttle, 0.0f, 1.0f);
}

VehicleRatesSetpoint FlightTargets::rates(int keys, float dt)
{
    VehicleRatesSetpoint target{};
    target.roll = axis(keys, roll_right, roll_left) * profile_.roll_pitch_rate;
    target.pitch = axis(keys, pitch_back, pitch_forward) * profile_.roll_pitch_rate;
    target.yaw = axis(keys, yaw_right, yaw_left) * profile_.yaw_rate;
    set_throttle(throttle_ + axis(keys, climb, descend) * profile_.throttle_rate * dt);
    target.thrust_body[2] = -throttle_;
    return target;
}
}
