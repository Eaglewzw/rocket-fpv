#include "fpv_keyboard_control/keyboard_control_node.h"

#include <cmath>
#include "fpv_keyboard_control/flight_keys.h"

namespace fpv_keyboard_control
{
using namespace px4_msgs::msg;
using std_msgs::msg::Int32;

KeyboardControlNode::KeyboardControlNode()
    : Node("keyboard_control_node"), px4_(*this),
      targets_(flight_profile(declare_parameter<std::string>("flight_profile", "medium")))
{
    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    position_sub_ = create_subscription<VehicleLocalPosition>("fmu/out/vehicle_local_position", qos,
                    std::bind(&KeyboardControlNode::position_callback, this, std::placeholders::_1));
    hover_sub_ = create_subscription<HoverThrustEstimate>("fmu/out/hover_thrust_estimate", qos,
                 [this](HoverThrustEstimate::ConstSharedPtr msg)
    {
        if (msg->valid)
        {
            hover_thrust_ = msg->hover_thrust;
        }
    });
    keys_sub_ = create_subscription<Int32>("/flight_bench/keys", 20,
                std::bind(&KeyboardControlNode::input_callback, this, std::placeholders::_1));
}

void KeyboardControlNode::input_callback(Int32::ConstSharedPtr msg)
{
    const int pressed = msg->data & ~held_keys_;
    held_keys_ = msg->data;
    if ((pressed & arm) && !landing_requested_)
    {
        if (ready_ || want_arm_ || armed_)
        {
            want_arm_ = !want_arm_;
            landing_requested_ = armed_ && !want_arm_;
            arm_deadline_ = last_sample_ + 8000000;
            next_request_ = 0;
        }
        else
        {
            RCLCPP_WARN(get_logger(), "Waiting for PX4 preflight checks.");
        }
    }
    if (pressed & mode)
    {
        acro_ = !acro_;
        targets_.capture(position_);
        targets_.set_throttle(armed_ ? hover_thrust_ : 0.0f);
        waiting_for_climb_ = false;
        RCLCPP_INFO(get_logger(), "Flight mode: %s", acro_ ? "ACRO" : "ANGLE");
    }
    if ((pressed & hover) && acro_ && armed_)
    {
        targets_.set_throttle(hover_thrust_);
    }
}

void KeyboardControlNode::position_callback(VehicleLocalPosition::ConstSharedPtr msg)
{
    position_ = *msg;
    const uint64_t sample = msg->timestamp_sample;
    const float dt = sample > last_sample_ && sample - last_sample_ < 250000 ?
                     (sample - last_sample_) * 1e-6f : 0.0f;
    last_sample_ = sample;
    const bool valid = msg->z_valid && msg->v_z_valid && msg->v_xy_valid && std::isfinite(msg->heading);
    const bool ready = valid && px4_.ready();
    if (!ready_ && ready && !armed_)
    {
        RCLCPP_INFO(get_logger(), "PX4 ready. In Gazebo, press Space to arm and hold W to climb.");
    }
    ready_ = ready;
    const bool armed = px4_.armed() && (px4_.offboard() || landing_requested_);
    if (armed != armed_)
    {
        armed_ = armed;
        want_arm_ = armed;
        landing_requested_ = false;
        waiting_for_climb_ = armed && !acro_;
        targets_.capture(*msg);
        targets_.set_throttle(0);
        RCLCPP_INFO(get_logger(), "%s", armed ? "Motors armed." : "Motors disarmed.");
    }
    if (want_arm_ && !armed_ && sample > arm_deadline_)
    {
        want_arm_ = false;
    }
    if (sample >= next_request_)
    {
        if (landing_requested_ && !px4_.landed())
        {
            if (px4_.offboard())
            {
                px4_.request_land();
            }
        }
        else if (landing_requested_)
        {
            px4_.request_arm(false);
        }
        else if (want_arm_ && !px4_.offboard() && ready)
        {
            px4_.request_offboard();
        }
        else if (want_arm_ && !px4_.armed() && px4_.offboard() && ready)
        {
            px4_.request_arm(true);
        }
        next_request_ = sample + 500000;
    }
    if (acro_)
    {
        px4_.publish_target(targets_.rates(armed_ ? held_keys_ : 0, dt), msg->timestamp);
    }
    else if (valid)
    {
        if (!armed_)
        {
            targets_.capture(*msg);
        }
        auto target = targets_.trajectory(armed_ ? held_keys_ : 0, *msg, dt);
        if (held_keys_ & climb)
        {
            waiting_for_climb_ = false;
        }
        if (waiting_for_climb_)
        {
            target.position[2] = NAN;
            target.velocity[2] = 0;
        }
        px4_.publish_target(target, msg->timestamp);
    }
}
}
