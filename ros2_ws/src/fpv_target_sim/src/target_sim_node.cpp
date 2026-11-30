#include "fpv_target_sim/target_sim_node.hpp"

#include <cmath>

namespace fpv_target_sim
{
using namespace std::chrono_literals;
using px4_msgs::msg::OffboardControlMode;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::VehicleCommand;

namespace
{
// PX4 遥测时间戳（微秒），遥测未就绪时退回 ROS 时钟。
uint64_t px4_stamp(const px4_msgs::msg::VehicleLocalPosition &local, rclcpp::Node &node)
{
    return local.timestamp != 0 ? local.timestamp : node.now().nanoseconds() / 1000;
}
}

TargetSimNode::TargetSimNode(const rclcpp::NodeOptions &options)
    : Node("target_sim_node", options)
{
    // --- 参数声明与解析 ---
    const std::string mode_str = declare_parameter<std::string>("motion_mode", "circle");
    if (mode_str == "circle")
    {
        motion_mode_ = MotionMode::CIRCLE;
    }
    else if (mode_str == "sinusoidal")
    {
        motion_mode_ = MotionMode::SINUSOIDAL;
    }
    else if (mode_str == "random_walk")
    {
        motion_mode_ = MotionMode::RANDOM_WALK;
    }
    else
    {
        RCLCPP_WARN(get_logger(), "Unknown motion_mode '%s', defaulting to 'circle'", mode_str.c_str());
    }

    radius_ = static_cast<float>(declare_parameter<double>("radius", 5.0));
    angular_speed_ = static_cast<float>(declare_parameter<double>("angular_speed", 0.3));
    circle_altitude_ = static_cast<float>(declare_parameter<double>("circle_altitude", -3.0));
    center_x_ = static_cast<float>(declare_parameter<double>("center_x", 0.0));
    center_y_ = static_cast<float>(declare_parameter<double>("center_y", 0.0));
    max_range_ = static_cast<float>(declare_parameter<double>("max_range", 10.0));
    sin_amplitude_ = static_cast<float>(declare_parameter<double>("sin_amplitude", 0.5));
    sin_omega_ = static_cast<float>(declare_parameter<double>("sin_omega", 0.5));
    base_speed_ = static_cast<float>(declare_parameter<double>("base_speed", 1.0));
    sigma_v_ = static_cast<float>(declare_parameter<double>("sigma_v", 0.2));
    max_speed_ = static_cast<float>(declare_parameter<double>("max_speed", 3.0));

    RCLCPP_INFO(get_logger(),
                "=== Motion mode: %s | radius: %.1fm | angular_speed: %.2frad/s | altitude: %.1fm | "
                "center: (%.1f, %.1f) | max_range: %.1fm ===",
                mode_str.c_str(), radius_, angular_speed_, circle_altitude_, center_x_, center_y_,
                max_range_);

    // --- 发布者：目标机为 PX4 instance 1 (system_id 2)，命名空间 target ---
    offboard_control_mode_publisher_ =
        create_publisher<OffboardControlMode>("/px4_1/fmu/in/offboard_control_mode", 10);
    trajectory_setpoint_publisher_ =
        create_publisher<TrajectorySetpoint>("/px4_1/fmu/in/trajectory_setpoint", 10);
    vehicle_command_publisher_ =
        create_publisher<VehicleCommand>("/px4_1/fmu/in/vehicle_command", 10);
    status_subscription_ = create_subscription<px4_msgs::msg::VehicleStatus>(
                               "/px4_1/fmu/out/vehicle_status_v1", rclcpp::SensorDataQoS(),
                               std::bind(&TargetSimNode::status_callback, this, std::placeholders::_1));
    local_position_subscription_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
                                       "/px4_1/fmu/out/vehicle_local_position", rclcpp::SensorDataQoS(),
                                       [this](px4_msgs::msg::VehicleLocalPosition::ConstSharedPtr msg)
    {
        // 命令与目标的时间戳用 PX4 自己的时钟：ROS 时钟与 lockstep 仿真时钟
        // 不一致时，uxrce 时间同步会反复跳变，ROS 时间戳的指令会被拒绝。
        last_local_ = *msg;
    });

    // --- 状态变量初始化 ---
    theta_ = 0.0f;
    pos_x_ = center_x_ + radius_;
    pos_y_ = center_y_;
    pos_z_ = circle_altitude_;
    if (motion_mode_ == MotionMode::SINUSOIDAL)
    {
        vel_x_ = base_speed_;
    }

    // --- 定时器：10Hz。前 15 拍发位置目标预热，之后先请求 Offboard/解锁，
    // 确认目标机真的飞起来再执行运动模式 ---
    timer_ = create_wall_timer(100ms, std::bind(&TargetSimNode::timer_callback, this));
}

void TargetSimNode::status_callback(px4_msgs::msg::VehicleStatus::ConstSharedPtr msg)
{
    status_ = *msg;
    have_status_ = true;
}

void TargetSimNode::timer_callback()
{
    publish_offboard_control_mode();

    if (offboard_setpoint_counter_ < 15)
    {
        // 预热：把目标机拉到圆航线起点悬停
        publish_trajectory_setpoint(center_x_ + radius_, center_y_, circle_altitude_, 0.0f);
        offboard_setpoint_counter_++;
        return;
    }

    const bool flying = have_status_ &&
                        status_.nav_state == status_.NAVIGATION_STATE_OFFBOARD &&
                        status_.arming_state == status_.ARMING_STATE_ARMED;
    if (!flying)
    {
        // 解锁指令在 EKF 收敛前会被拒绝，这里每秒重试一次直到目标机起飞。
        if (++retry_counter_ % 10 == 1)
        {
            request_offboard_and_arm();
        }
        publish_trajectory_setpoint(center_x_ + radius_, center_y_, circle_altitude_, 0.0f);
        return;
    }
    if (retry_counter_ > 0)
    {
        RCLCPP_INFO(get_logger(), "Target drone is flying. Starting the motion plan.");
        retry_counter_ = 0;
    }
    execute_motion();
}

void TargetSimNode::request_offboard_and_arm()
{
    publish_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6);
    publish_vehicle_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0);
    RCLCPP_INFO(get_logger(), "Requesting Offboard and arm...");
}

void TargetSimNode::publish_offboard_control_mode()
{
    OffboardControlMode msg{};
    msg.position = true;
    msg.velocity = false;
    msg.acceleration = false;
    msg.attitude = false;
    msg.body_rate = false;
    msg.timestamp = px4_stamp(last_local_, *this);
    offboard_control_mode_publisher_->publish(msg);
}

void TargetSimNode::publish_trajectory_setpoint(float x, float y, float z, float yaw)
{
    TrajectorySetpoint msg{};
    msg.position = {x, y, z};
    msg.velocity = {std::nanf(""), std::nanf(""), std::nanf("")};
    msg.acceleration = {std::nanf(""), std::nanf(""), std::nanf("")};
    msg.jerk = {std::nanf(""), std::nanf(""), std::nanf("")};
    msg.yawspeed = std::nanf("");
    msg.yaw = yaw;
    msg.timestamp = px4_stamp(last_local_, *this);
    trajectory_setpoint_publisher_->publish(msg);
}

void TargetSimNode::publish_vehicle_command(uint16_t command, float param1, float param2)
{
    VehicleCommand msg{};
    msg.param1 = param1;
    msg.param2 = param2;
    msg.command = command;
    msg.target_system = 2;
    msg.target_component = 1;
    msg.source_system = 1;
    msg.source_component = 1;
    msg.from_external = true;
    msg.timestamp = px4_stamp(last_local_, *this);
    vehicle_command_publisher_->publish(msg);
}

// ============================================================
//  边界约束：超出 max_range_ 时施加回复力
//  目标靠近边界会被平滑拉回，保证不飞出拦截机视野
// ============================================================
void TargetSimNode::apply_boundary()
{
    const float dx = pos_x_ - center_x_;
    const float dy = pos_y_ - center_y_;
    const float dist = std::sqrt(dx * dx + dy * dy);

    if (dist > max_range_ * 0.8f && dist > 0.01f)
    {
        // 从80%处开始施加渐进回复力
        const float overshoot = (dist - max_range_ * 0.8f) / (max_range_ * 0.2f);
        const float restore = 3.0f * overshoot * overshoot;
        const float nx = dx / dist;
        const float ny = dy / dist;
        vel_x_ -= restore * nx * dt_;
        vel_y_ -= restore * ny * dt_;
    }
}

// ============================================================
//  运动模式调度
// ============================================================
void TargetSimNode::execute_motion()
{
    switch (motion_mode_)
    {
        case MotionMode::CIRCLE:
            move_in_circle();
            break;
        case MotionMode::SINUSOIDAL:
            move_sinusoidal();
            break;
        case MotionMode::RANDOM_WALK:
            move_random_walk();
            break;
    }
}

// ============================================================
//  1. 匀速圆周运动 (天然有界无需约束)
// ============================================================
void TargetSimNode::move_in_circle()
{
    theta_ += angular_speed_ * dt_;
    if (theta_ > 2 * M_PI)
    {
        theta_ -= 2 * M_PI;
    }

    const float x = center_x_ + radius_ * std::cos(theta_);
    const float y = center_y_ + radius_ * std::sin(theta_);

    publish_trajectory_setpoint(x, y, circle_altitude_, theta_);
}

// ============================================================
//  2. 正弦机动: a_T = A*sin(ωt), A=0.5m/s², ω=0.5rad/s
//     前向匀速 + 侧向正弦加速度 + 边界约束
// ============================================================
void TargetSimNode::move_sinusoidal()
{
    sim_time_ += dt_;

    const float a_y = sin_amplitude_ * std::sin(sin_omega_ * sim_time_);
    vel_y_ += a_y * dt_;

    apply_boundary();

    pos_x_ += vel_x_ * dt_;
    pos_y_ += vel_y_ * dt_;

    publish_trajectory_setpoint(pos_x_, pos_y_, pos_z_, std::atan2(vel_y_, vel_x_));
}

// ============================================================
//  3. 随机游走: v_T(t+Δt) = v_T(t) + N(0, σ_v), σ_v=0.2m/s
//     无规律逃逸 + 边界约束
// ============================================================
void TargetSimNode::move_random_walk()
{
    vel_x_ += sigma_v_ * normal_dist_(rng_);
    vel_y_ += sigma_v_ * normal_dist_(rng_);

    const float speed = std::sqrt(vel_x_ * vel_x_ + vel_y_ * vel_y_);
    if (speed > max_speed_)
    {
        vel_x_ *= max_speed_ / speed;
        vel_y_ *= max_speed_ / speed;
    }

    apply_boundary();

    pos_x_ += vel_x_ * dt_;
    pos_y_ += vel_y_ * dt_;

    publish_trajectory_setpoint(pos_x_, pos_y_, pos_z_, std::atan2(vel_y_, vel_x_));
}
}
