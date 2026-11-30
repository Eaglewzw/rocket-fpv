#pragma once

#include <gz/msgs/camera_info.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/model.pb.h>
#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/float64.hpp>

namespace fpv_camera_control
{
    class CameraControlNode : public rclcpp::Node
    {
        public:
            CameraControlNode();

        private:
            void image_callback(const gz::msgs::Image &frame);
            void camera_info_callback(const gz::msgs::CameraInfo &info);
            void joint_state_callback(const gz::msgs::Model &model);
            void pitch_command_callback(std_msgs::msg::Float64::ConstSharedPtr command);

            rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
            rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_pub_;
            rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pitch_state_pub_;
            rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr pitch_command_sub_;
            gz::transport::Node::Publisher pitch_command_pub_;
            gz::transport::Node transport_;
    };
}
