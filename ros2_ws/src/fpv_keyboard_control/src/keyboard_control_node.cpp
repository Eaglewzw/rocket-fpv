#include "fpv_keyboard_control/keyboard_control_node.h"

#include <cmath>
#include "fpv_keyboard_control/flight_keys.h"

namespace fpv_keyboard_control
{
using namespace px4_msgs::msg;
using namespace std::chrono_literals;
using std_msgs::msg::Int32;

KeyboardControlNode::KeyboardControlNode()
    : Node("keyboard_control_node"), px4_(*this),
      targets_(flight_profile(declare_parameter<std::string>("flight_profile", "medium")))
{
    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    status_sub_ = create_subscription<VehicleStatus>("fmu/out/vehicle_status_v1", rclcpp::SensorDataQoS(),
                  std::bind(&KeyboardControlNode::status_callback, this, std::placeholders::_1));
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
    last_input_ = std::chrono::steady_clock::now();
    if ((pressed & arm) && !landing_requested_)
    {
        if (px4_.armed())
        {
            landing_requested_ = px4_.offboard();
        }
        else if (ready_ || arm_requested_)
        {
            arm_requested_ = !arm_requested_;
            arm_deadline_ = last_sample_ + 60000000;
        }
        else
        {
            RCLCPP_WARN(get_logger(), "Waiting for PX4 preflight checks.");
        }
        next_request_ = 0;
    }
    if (pressed & mode)
    {
        acro_ = !acro_;
        targets_.capture(position_);
        targets_.set_throttle(px4_.armed() ? hover_thrust_ : 0.0f);
        waiting_for_climb_ = false;
        RCLCPP_INFO(get_logger(), "Flight mode: %s", acro_ ? "ACRO" : "ANGLE");
    }
    if ((pressed & hover) && acro_ && px4_.armed())
    {
        targets_.set_throttle(hover_thrust_);
    }
}

void KeyboardControlNode::status_callback(VehicleStatus::ConstSharedPtr msg)
{
    const bool was_armed = px4_.armed();
    const bool was_offboard = px4_.offboard();
    px4_.update_status(*msg);
    const bool armed = px4_.armed();
    const bool offboard = px4_.offboard();
    if (armed != was_armed)
    {
        arm_requested_ = false;
        landing_requested_ = false;
        waiting_for_climb_ = armed && !acro_;
        targets_.capture(position_);
        targets_.set_throttle(0);
        RCLCPP_INFO(get_logger(), "%s", armed ? "Motors armed." : "Motors disarmed.");
    }
    if (offboard != was_offboard)
    {
        if (!offboard)
        {
            arm_requested_ = false;
        }
        targets_.capture(position_);
        RCLCPP_INFO(get_logger(), "%s", offboard ? "Entered Offboard mode." : "Left Offboard mode.");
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
    if (!ready_ && ready && !px4_.armed())
    {
        RCLCPP_INFO(get_logger(), "PX4 ready. In Gazebo, press Space to arm and hold W to climb.");
    }
    ready_ = ready;
    const bool armed = px4_.armed();
    const bool offboard = px4_.offboard();
    if (arm_requested_ && sample > arm_deadline_)
    {
        arm_requested_ = false;
    }
    if (sample >= next_request_)
    {
        if (landing_requested_ && !px4_.landed())
        {
            if (offboard)
            {
                px4_.request_land();
            }
        }
        else if (landing_requested_)
        {
            px4_.request_arm(false);
        }
        else if (arm_requested_ && !offboard && ready)
        {
            px4_.request_offboard();
        }
        else if (arm_requested_ && !armed && offboard && ready)
        {
            px4_.request_arm(true);
        }
        next_request_ = sample + 500000;
    }
    // The GUI repeats the full key mask every 100 ms. Toggle keys use real press edges.
    const bool active = armed && offboard;
    const int keys = active && std::chrono::steady_clock::now() - last_input_ < 500ms ? held_keys_ : 0;
    if (acro_)
    {
        px4_.publish_target(targets_.rates(keys, dt), msg->timestamp);
    }
    else if (valid)
    {
        if (!active)
        {
            targets_.capture(*msg);
        }
        auto target = targets_.trajectory(keys, *msg, dt);
        if (keys & climb)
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
