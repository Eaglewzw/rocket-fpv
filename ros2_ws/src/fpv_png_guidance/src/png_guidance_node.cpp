#include "fpv_png_guidance/png_guidance_node.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace fpv_png_guidance
{

PngGuidanceNode::PngGuidanceNode() : Node("png_guidance_node")
{
    PngConfig config;
    config.navigation_constant = declare_parameter<double>("navigation_constant", 4.0);
    config.filter_alpha = declare_parameter<double>("filter_alpha", 0.35);
    config.max_los_rate = declare_parameter<double>("max_los_rate", 5.0);
    config.max_direction_rate = declare_parameter<double>("max_direction_rate", 6.0);
    config.min_speed = declare_parameter<double>("min_speed", 12.0);
    config.max_speed = declare_parameter<double>("max_speed", 32.0);
    config.speed_gain = declare_parameter<double>("speed_gain", 32.0);
    config.slowdown_angle = declare_parameter<double>("slowdown_angle", 1.1);
    config.velocity_track_gain = declare_parameter<double>("velocity_track_gain", 3.5);
    config.max_accel = declare_parameter<double>("max_accel", 38.0);
    guidance_ = PngGuidance(config);

    self_model_ = declare_parameter<std::string>("interceptor_model", "rocket_fpv");
    target_model_ = declare_parameter<std::string>("target_model", "target_drone");
    const std::string world = declare_parameter<std::string>("world_name", "flight_bench");
    takeoff_delay_s_ = declare_parameter<double>("takeoff_delay_s", 28.0);
    standby_altitude_ = declare_parameter<double>("standby_altitude", 2.5);
    min_agl_m_ = declare_parameter<double>("min_agl_m", 0.5);

    mode_pub_ = create_publisher<px4_msgs::msg::OffboardControlMode>("fmu/in/offboard_control_mode", 10);
    trajectory_pub_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>("fmu/in/trajectory_setpoint", 10);
    command_pub_ = create_publisher<px4_msgs::msg::VehicleCommand>("fmu/in/vehicle_command", 10);
    const auto qos = rclcpp::SensorDataQoS();
    position_sub_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
                        "fmu/out/vehicle_local_position", qos,
                        [this](px4_msgs::msg::VehicleLocalPosition::ConstSharedPtr msg)
    {
        OnPosition(*msg);
    });
    status_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
                      "fmu/out/vehicle_status_v1", qos,
                      [this](px4_msgs::msg::VehicleStatus::ConstSharedPtr msg)
    {
        OnStatus(*msg);
    });
    hit_sub_ = create_subscription<std_msgs::msg::Bool>(
                   "/intercept/hit", 10, [this](std_msgs::msg::Bool::ConstSharedPtr msg)
    {
        OnHit(*msg);
    });
    transport_.Subscribe("/world/" + world + "/dynamic_pose/info", &PngGuidanceNode::OnPose, this);

    node_start_ = std::chrono::steady_clock::now();
    control_timer_ = create_wall_timer(std::chrono::milliseconds(10),
                                       [this]()
    {
        ControlLoop();
    });
    RCLCPP_INFO(get_logger(), "Position-based 3D PNG started | N=%.2f speed=%.1f..%.1f m/s",
                config.navigation_constant, config.min_speed, config.max_speed);
}

void PngGuidanceNode::OnPose(const gz::msgs::Pose_V &msg)
{
    Eigen::Vector3d self;
    Eigen::Vector3d target;
    bool have_self = false;
    bool have_target = false;
    for (const auto &pose : msg.pose())
    {
        const auto &position = pose.position();
        const Eigen::Vector3d ned(position.y(), position.x(), -position.z());
        if (pose.name() == self_model_)
        {
            self = ned;
            have_self = true;
        }
        else if (pose.name() == target_model_)
        {
            target = ned;
            have_target = true;
        }
    }
    if (!have_self || !have_target)
    {
        return;
    }

    double stamp = msg.header().stamp().sec() + msg.header().stamp().nsec() * 1e-9;
    if (stamp <= 0.0)
    {
        stamp = now().seconds();
    }
    {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        if (have_pose_ && stamp > prev_pose_stamp_s_ && stamp - prev_pose_stamp_s_ <= 0.5)
        {
            const Eigen::Vector3d inst_vel = (self - prev_self_position_ned_) / (stamp - prev_pose_stamp_s_);
            gt_self_velocity_ned_ = have_gt_velocity_
                                    ? (0.5 * inst_vel + 0.5 * gt_self_velocity_ned_)
                                    : inst_vel;
            have_gt_velocity_ = true;
        }
        prev_self_position_ned_ = self;
        prev_pose_stamp_s_ = stamp;
        self_position_ned_ = self;
        target_position_ned_ = target;
        pose_stamp_s_ = stamp;
        have_pose_ = true;
    }
    if (!logged_pose_)
    {
        RCLCPP_INFO(get_logger(), "Ground truth NED | self=(%.2f %.2f %.2f) target=(%.2f %.2f %.2f)",
                    self.x(), self.y(), self.z(), target.x(), target.y(), target.z());
        logged_pose_ = true;
    }
}

void PngGuidanceNode::OnPosition(const px4_msgs::msg::VehicleLocalPosition &msg)
{
    self_velocity_ned_ = Eigen::Vector3d(msg.vx, msg.vy, msg.vz);
    if (msg.z_valid)
    {
        local_z_ = msg.z;
    }
    if (std::isfinite(msg.heading))
    {
        heading_ = msg.heading;
    }
    position_ok_ = msg.xy_valid && msg.z_valid && msg.v_xy_valid && msg.v_z_valid;
}

void PngGuidanceNode::OnStatus(const px4_msgs::msg::VehicleStatus &msg)
{
    status_ = msg;
}

void PngGuidanceNode::OnHit(const std_msgs::msg::Bool &msg)
{
    if (msg.data && state_ != GuidanceState::DONE)
    {
        state_ = GuidanceState::DONE;
        RCLCPP_WARN(get_logger(), "Intercept hit reported. Holding position.");
    }
}

bool PngGuidanceNode::Ready() const
{
    return status_.arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED &&
           status_.nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
}

void PngGuidanceNode::ControlLoop()
{
    if (state_ == GuidanceState::DONE)
    {
        PublishMode(false, true, false);
        if (Ready())
        {
            PublishTrajectory(Eigen::Vector3d::Zero(), 0.0);
        }
        return;
    }

    if (state_ == GuidanceState::TAKE_OFF)
    {
        const double uptime = std::chrono::duration<double>(
                                  std::chrono::steady_clock::now() - node_start_).count();
        if (uptime < takeoff_delay_s_)
        {
            return;
        }
        ++takeoff_ticks_;
        PublishPosition(0.0, 0.0, -standby_altitude_);
        if (takeoff_ticks_ < 15)
        {
            return;
        }
        if (takeoff_ticks_ % 25 == 0)
        {
            if (status_.nav_state != px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD)
            {
                PublishVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6);
            }
            else if (status_.arming_state != px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED)
            {
                PublishVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1);
                RCLCPP_INFO(get_logger(), "Requesting arm.");
            }
        }
        if (position_ok_ && Ready() && std::abs(local_z_ + standby_altitude_) < 0.5)
        {
            guidance_.Reset();
            last_pose_stamp_s_ = 0.0;
            state_ = GuidanceState::INTERCEPT;
            RCLCPP_INFO(get_logger(), "Takeoff complete at %.2f m. Starting position-based PNG.",
                        -local_z_);
        }
        return;
    }

    if (!Ready())
    {
        PublishMode(false, true, true);
        return;
    }

    Eigen::Vector3d self;
    Eigen::Vector3d target;
    Eigen::Vector3d self_vel = self_velocity_ned_;
    double stamp;
    bool have_pose;
    {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        self = self_position_ned_;
        target = target_position_ned_;
        if (have_gt_velocity_)
        {
            self_vel = gt_self_velocity_ned_;
        }
        stamp = pose_stamp_s_;
        have_pose = have_pose_;
    }
    if (!have_pose)
    {
        PublishMode(false, true, false);
        PublishTrajectory(Eigen::Vector3d::Zero(), 0.0);
        return;
    }

    if (stamp != last_pose_stamp_s_)
    {
        double dt = last_pose_stamp_s_ == 0.0 ? 0.0 : stamp - last_pose_stamp_s_;
        if (dt < 0.0 || dt > 0.5)
        {
            guidance_.Reset();
            dt = 0.0;
        }
        last_output_ = guidance_.Update(self, target, self_vel, dt);
        last_pose_stamp_s_ = stamp;
    }
    if (!last_output_.valid)
    {
        PublishMode(false, true, false);
        PublishTrajectory(Eigen::Vector3d::Zero(), 0.0);
        return;
    }

    Eigen::Vector3d command_vel = last_output_.velocity_ned;
    Eigen::Vector3d command_acc = last_output_.acceleration_ned;
    command_acc.z() = std::min(command_acc.z(), 6.0);
    if (local_z_ > -min_agl_m_)
    {
        command_vel.z() = std::min(command_vel.z(), -0.5);
        command_acc.z() = std::min(command_acc.z(), -5.0);
    }
    const double desired_yaw = std::atan2(last_output_.los_ned.y(), last_output_.los_ned.x());
    const double yaw_error = std::remainder(desired_yaw - heading_, 2.0 * M_PI);
    const double yaw_rate = std::clamp(3.0 * yaw_error, -2.5, 2.5);
    PublishMode(false, true, true);
    PublishMissileSetpoint(command_vel, command_acc, yaw_rate);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                         "PNG range=%.2f m vel=%.2f m/s acc=%.2f m/s^2 LOS rate=%.3f rad/s",
                         last_output_.range_m, self_vel.norm(),
                         command_acc.norm(), last_output_.los_rate_rad_s);
}

void PngGuidanceNode::PublishMode(bool position, bool velocity, bool acceleration)
{
    px4_msgs::msg::OffboardControlMode msg{};
    msg.timestamp = status_.timestamp;
    msg.position = position;
    msg.velocity = velocity;
    msg.acceleration = acceleration;
    mode_pub_->publish(msg);
}

void PngGuidanceNode::PublishTrajectory(const Eigen::Vector3d &velocity_ned, double yaw_rate)
{
    const float unused = std::numeric_limits<float>::quiet_NaN();
    px4_msgs::msg::TrajectorySetpoint msg{};
    msg.position.fill(unused);
    msg.velocity = {static_cast<float>(velocity_ned.x()),
                    static_cast<float>(velocity_ned.y()),
                    static_cast<float>(velocity_ned.z())
                   };
    msg.acceleration.fill(unused);
    msg.jerk.fill(unused);
    msg.yaw = unused;
    msg.yawspeed = static_cast<float>(yaw_rate);
    msg.timestamp = status_.timestamp;
    trajectory_pub_->publish(msg);
}

void PngGuidanceNode::PublishMissileSetpoint(const Eigen::Vector3d &velocity_ned,
        const Eigen::Vector3d &acceleration_ned,
        double yaw_rate)
{
    const float unused = std::numeric_limits<float>::quiet_NaN();
    px4_msgs::msg::TrajectorySetpoint msg{};
    msg.position.fill(unused);
    msg.velocity = {static_cast<float>(velocity_ned.x()),
                    static_cast<float>(velocity_ned.y()),
                    static_cast<float>(velocity_ned.z())
                   };
    msg.acceleration = {static_cast<float>(acceleration_ned.x()),
                        static_cast<float>(acceleration_ned.y()),
                        static_cast<float>(acceleration_ned.z())
                       };
    msg.jerk.fill(unused);
    msg.yaw = unused;
    msg.yawspeed = static_cast<float>(yaw_rate);
    msg.timestamp = status_.timestamp;
    trajectory_pub_->publish(msg);
}

void PngGuidanceNode::PublishPosition(double x, double y, double z)
{
    const float unused = std::numeric_limits<float>::quiet_NaN();
    PublishMode(true, false, false);
    px4_msgs::msg::TrajectorySetpoint msg{};
    msg.position = {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
    msg.velocity.fill(unused);
    msg.acceleration.fill(unused);
    msg.jerk.fill(unused);
    msg.yaw = static_cast<float>(heading_);
    msg.yawspeed = unused;
    msg.timestamp = status_.timestamp;
    trajectory_pub_->publish(msg);
}

void PngGuidanceNode::PublishVehicleCommand(uint16_t command, float param1, float param2)
{
    px4_msgs::msg::VehicleCommand msg{};
    msg.timestamp = status_.timestamp;
    msg.command = command;
    msg.param1 = param1;
    msg.param2 = param2;
    msg.target_system = status_.system_id ? status_.system_id : 1;
    msg.target_component = 1;
    msg.source_system = 250;
    msg.source_component = 1;
    msg.from_external = true;
    command_pub_->publish(msg);
}

}  // namespace fpv_png_guidance
