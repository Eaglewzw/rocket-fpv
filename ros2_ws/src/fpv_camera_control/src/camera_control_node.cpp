#include "fpv_camera_control/camera_control_node.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <utility>
#include <gz/msgs/double.pb.h>
#include <ros_gz_bridge/convert/sensor_msgs.hpp>

namespace fpv_camera_control
{
constexpr double radians_per_degree = 3.14159265358979323846 / 180.0;

CameraControlNode::CameraControlNode() : Node("camera_control_node", "/fpv_camera")
{
    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    image_pub_ = create_publisher<sensor_msgs::msg::Image>("image_raw", qos);
    camera_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>("camera_info", qos);
    pitch_state_pub_ = create_publisher<std_msgs::msg::Float64>("pitch_state_deg", 1);
    pitch_command_pub_ = transport_.Advertise<gz::msgs::Double>("/rocket_fpv/camera/pitch_cmd_rad");
    pitch_command_sub_ = create_subscription<std_msgs::msg::Float64>(
                             "pitch_cmd_deg", 1, std::bind(&CameraControlNode::pitch_command_callback, this, std::placeholders::_1));

    transport_.Subscribe("/rocket_fpv/fpv", &CameraControlNode::image_callback, this);
    transport_.Subscribe("/rocket_fpv/camera_info", &CameraControlNode::camera_info_callback, this);
    gz::transport::SubscribeOptions options;
    options.SetMsgsPerSec(30);
    transport_.Subscribe("/rocket_fpv/camera/joint_state", &CameraControlNode::joint_state_callback, this, options);
}

void CameraControlNode::image_callback(const gz::msgs::Image &frame)
{
    if (image_pub_->get_subscription_count() == 0)
    {
        return;
    }
    auto image = std::make_unique<sensor_msgs::msg::Image>();
    ros_gz_bridge::convert_gz_to_ros(frame, *image);
    image_pub_->publish(std::move(image));
}

void CameraControlNode::camera_info_callback(const gz::msgs::CameraInfo &info)
{
    sensor_msgs::msg::CameraInfo message;
    ros_gz_bridge::convert_gz_to_ros(info, message);
    camera_info_pub_->publish(message);
}

void CameraControlNode::pitch_command_callback(std_msgs::msg::Float64::ConstSharedPtr command)
{
    if (!std::isfinite(command->data))
    {
        RCLCPP_WARN(get_logger(), "Camera pitch must be a finite number.");
        return;
    }
    gz::msgs::Double angle;
    angle.set_data(std::clamp(command->data, 0.0, 90.0) * radians_per_degree);
    pitch_command_pub_.Publish(angle);
}

void CameraControlNode::joint_state_callback(const gz::msgs::Model &model)
{
    for (const auto &joint : model.joint())
    {
        if (joint.name() == "camera_pitch" && joint.has_axis1())
        {
            std_msgs::msg::Float64 angle;
            angle.data = joint.axis1().position() / radians_per_degree;
            pitch_state_pub_->publish(angle);
            return;
        }
    }
}
}
