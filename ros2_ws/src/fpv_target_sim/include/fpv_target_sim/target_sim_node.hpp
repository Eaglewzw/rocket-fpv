#pragma once

#include <cmath>
#include <random>

#include <rclcpp/rclcpp.hpp>

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

namespace fpv_target_sim
{
enum class MotionMode
{
    CIRCLE,        // 匀速圆周运动
    SINUSOIDAL,    // 正弦机动 (周期性规避)
    RANDOM_WALK,   // 随机游走 (无规律逃逸)
};

// 目标机仿真节点：通过 /px4_1/fmu/in/* 驱动 PX4 instance 1 (system_id 2，DDS 话题自动带 /px4_1 前缀)，
// 按 circle/sinusoidal/random_walk 航线飞行。距离与命中判定由
// Gazebo/px4/intercept_test.py 基于 Gazebo 世界真值完成。
class TargetSimNode : public rclcpp::Node
{
public:
    explicit TargetSimNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

private:
    void timer_callback();
    void status_callback(px4_msgs::msg::VehicleStatus::ConstSharedPtr msg);
    void publish_offboard_control_mode();
    void publish_trajectory_setpoint(float x, float y, float z, float yaw);
    void publish_vehicle_command(uint16_t command, float param1 = 0.0f, float param2 = 0.0f);
    void request_offboard_and_arm();
    void execute_motion();
    void move_in_circle();
    void move_sinusoidal();
    void move_random_walk();
    void apply_boundary();

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_subscription_;
    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_position_subscription_;
    rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_control_mode_publisher_;
    rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr trajectory_setpoint_publisher_;
    rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_command_publisher_;

    // ---- 连接阶段：解锁指令被拒（EKF 未收敛）时周期性重试 ----
    px4_msgs::msg::VehicleStatus status_{};
    px4_msgs::msg::VehicleLocalPosition last_local_{};
    bool have_status_ = false;
    uint64_t retry_counter_ = 0;

    // ---- 运动模式参数 ----
    MotionMode motion_mode_ = MotionMode::CIRCLE;
    float radius_ = 5.0f;
    float angular_speed_ = 0.3f;      // 0.3 rad/s，半径 5 m 时切向约 1.5 m/s
    float circle_altitude_ = -3.0f;   // NED，负值表示海拔以上
    float center_x_ = 0.0f;
    float center_y_ = 0.0f;
    float theta_ = 0.0f;

    // ---- 通用运动状态 ----
    float pos_x_ = 5.0f;
    float pos_y_ = 0.0f;
    float pos_z_ = -3.0f;
    float vel_x_ = 0.0f;
    float vel_y_ = 0.0f;
    float sim_time_ = 0.0f;
    static constexpr float dt_ = 0.1f;

    // ---- 活动范围约束 ----
    float max_range_ = 10.0f;         // 最大活动半径 (m)

    // ---- 正弦机动: a_T = A*sin(ωt) ----
    float sin_amplitude_ = 0.5f;      // A = 0.5 m/s²
    float sin_omega_ = 0.5f;          // ω = 0.5 rad/s
    float base_speed_ = 1.0f;         // 前向基础速度 m/s

    // ---- 随机游走: v_T(t+Δt) = v_T(t) + N(0, σ_v) ----
    float sigma_v_ = 0.2f;
    float max_speed_ = 3.0f;
    std::mt19937 rng_{std::random_device{}()};
    std::normal_distribution<float> normal_dist_{0.0f, 1.0f};

    uint64_t offboard_setpoint_counter_ = 0;
};
}
