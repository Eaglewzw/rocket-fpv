#pragma once

#include <chrono>
#include <mutex>
#include <string>
#include <Eigen/Core>
#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>

#include "fpv_png_guidance/png_guidance.hpp"

namespace fpv_png_guidance
{

enum class GuidanceState
{
    TAKE_OFF,
    INTERCEPT,
    DONE
};

class PngGuidanceNode : public rclcpp::Node
{
public:
    PngGuidanceNode();

private:
    void OnPose(const gz::msgs::Pose_V &msg);
    void OnPosition(const px4_msgs::msg::VehicleLocalPosition &msg);
    void OnStatus(const px4_msgs::msg::VehicleStatus &msg);
    void OnHit(const std_msgs::msg::Bool &msg);
    void ControlLoop();
    bool Ready() const;
    void PublishMode(bool position, bool velocity, bool acceleration);
    void PublishTrajectory(const Eigen::Vector3d &velocity_ned, double yaw_rate);
    void PublishMissileSetpoint(const Eigen::Vector3d &velocity_ned,
                                const Eigen::Vector3d &acceleration_ned, double yaw_rate);
    void PublishPosition(double x, double y, double z);
    void PublishVehicleCommand(uint16_t command, float param1 = 0.0f, float param2 = 0.0f);

    PngGuidance guidance_;
    GuidanceState state_{GuidanceState::TAKE_OFF};
    std::string self_model_;
    std::string target_model_;
    double takeoff_delay_s_{28.0};
    double standby_altitude_{2.5};
    double min_agl_m_{0.5};
    std::chrono::steady_clock::time_point node_start_;
    int takeoff_ticks_{0};

    gz::transport::Node transport_;
    std::mutex pose_mutex_;
    Eigen::Vector3d self_position_ned_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d prev_self_position_ned_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d gt_self_velocity_ned_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d target_position_ned_{Eigen::Vector3d::Zero()};
    double pose_stamp_s_{0.0};
    double prev_pose_stamp_s_{0.0};
    double last_pose_stamp_s_{0.0};
    bool have_pose_{false};
    bool have_gt_velocity_{false};
    bool logged_pose_{false};
    PngOutput last_output_;

    Eigen::Vector3d self_velocity_ned_{Eigen::Vector3d::Zero()};
    double local_z_{0.0};
    double heading_{0.0};
    bool position_ok_{false};
    px4_msgs::msg::VehicleStatus status_;

    rclcpp::TimerBase::SharedPtr control_timer_;
    rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr mode_pub_;
    rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr trajectory_pub_;
    rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr command_pub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr position_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr hit_sub_;
};

}  // namespace fpv_png_guidance
