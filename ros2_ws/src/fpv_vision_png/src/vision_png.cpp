#include "fpv_vision_png/vision_png.h"

#include <algorithm>
#include <limits>
#include <Eigen/Geometry>

namespace fpv_vision_png
{
using namespace px4_msgs::msg;
using fpv_msgs::msg::DataMsg;
using fpv_msgs::msg::RectMsg;
namespace
{
constexpr uint64_t k_png_interval_us = 5000;  // PNG 更新门限 200Hz（兼容 90Hz 相机帧与 100Hz 位置回调异步节拍）
constexpr float unused = std::numeric_limits<float>::quiet_NaN();

// 机体→NED 旋转矩阵（ZYX 欧拉角，与参考工程 los_control 保持一致）
Eigen::Matrix3d body_to_ned(double roll, double pitch, double yaw)
{
    const Eigen::AngleAxisd r_roll(roll, Eigen::Vector3d::UnitX());
    const Eigen::AngleAxisd r_pitch(pitch, Eigen::Vector3d::UnitY());
    const Eigen::AngleAxisd r_yaw(yaw, Eigen::Vector3d::UnitZ());
    return r_yaw.toRotationMatrix() * r_pitch.toRotationMatrix() * r_roll.toRotationMatrix();
}
}

void VisionPng::los_angles(double ex, double ey, double focal, double roll, double pitch,
                           double yaw, const Eigen::Matrix3d &r_c2b,
                           double &v_angle, double &z_angle)
{
    // 像素误差 → 相机系 LOS 向量（光轴方向取焦距）
    const Eigen::Vector3d nt(ex, ey, focal);
    const Eigen::Vector3d nt_ned = body_to_ned(roll, pitch, yaw) * r_c2b * nt;
    v_angle = std::atan2(nt_ned(2), std::hypot(nt_ned(0), nt_ned(1)));  // 仰角（NED Down 为正）
    z_angle = std::atan2(nt_ned(0), nt_ned(1));                         // 方位角（东=0，朝北为正）
}

void VisionPng::velocity_from_angles(double v_angle, double z_angle, double speed,
                                     float &vx, float &vy, float &vz)
{
    vx = static_cast<float>(std::cos(v_angle) * std::sin(z_angle) * speed);  // NED North
    vy = static_cast<float>(std::cos(v_angle) * std::cos(z_angle) * speed);  // NED East
    vz = static_cast<float>(std::sin(v_angle) * speed);                      // NED Down
}

Eigen::Vector3d VisionPng::los_angular_rate(const Eigen::Vector3d &previous_los,
        const Eigen::Vector3d &current_los, double dt)
{
    if (dt <= 0.0 || previous_los.norm() < 1e-9 || current_los.norm() < 1e-9)
    {
        return Eigen::Vector3d::Zero();
    }
    const Eigen::Vector3d previous = previous_los.normalized();
    const Eigen::Vector3d current = current_los.normalized();
    const Eigen::Vector3d cross = previous.cross(current);
    const double sin_angle = cross.norm();
    if (sin_angle < 1e-9)
    {
        return Eigen::Vector3d::Zero();
    }
    const double cos_angle = std::clamp(previous.dot(current), -1.0, 1.0);
    const double angle = std::atan2(sin_angle, cos_angle);
    return cross / sin_angle * (angle / dt);
}

Eigen::Vector3d VisionPng::rotate_direction(const Eigen::Vector3d &direction,
        const Eigen::Vector3d &rate, double dt,
        double max_rate)
{
    if (direction.norm() < 1e-9)
    {
        return Eigen::Vector3d::UnitX();
    }
    const Eigen::Vector3d unit = direction.normalized();
    const double rate_norm = rate.norm();
    if (dt <= 0.0 || rate_norm < 1e-9 || max_rate <= 0.0)
    {
        return unit;
    }
    const double limited_rate = std::min(rate_norm, max_rate);
    const Eigen::Vector3d axis = rate / rate_norm;
    return (Eigen::AngleAxisd(limited_rate * dt, axis) * unit).normalized();
}

Eigen::Vector3d VisionPng::limit_elevation(const Eigen::Vector3d &direction,
        double max_elevation)
{
    if (direction.norm() < 1e-9)
    {
        return Eigen::Vector3d::UnitX();
    }
    Eigen::Vector3d limited = direction.normalized();
    const double down = std::clamp(limited.z(), -std::sin(max_elevation),
                                   std::sin(max_elevation));
    const double horizontal = std::hypot(limited.x(), limited.y());
    const double target_horizontal = std::sqrt(std::max(0.0, 1.0 - down * down));
    if (horizontal < 1e-9)
    {
        return {target_horizontal, 0.0, down};
    }
    limited.x() *= target_horizontal / horizontal;
    limited.y() *= target_horizontal / horizontal;
    limited.z() = down;
    return limited;
}

Eigen::Matrix3d VisionPng::camera_to_body(double lens_pitch_rad, bool image_roll_180)
{
    /*
     * 本仓库相机装在云台上，镜头俯仰 θ 已由项目实拍图确认：0° 对地、90° 正前。
     * 机体系 FRD（x 前、y 右、z 下）下相机系单位向量的解析式：
     *   Cx（图像右） = (0, 1, 0)
     *   Cy（图像下） = (−cosθ, 0, sinθ)
     *   Cz（视轴）   = (sinθ, 0, cosθ)
     * θ=90° 时 Cx→By、Cy→Bz、Cz→Bx，与参考工程 uav_vision_png 的常值 R_c2b
     *   [0 0 1; 1 0 0; 0 1 0] 完全一致；θ=0° 时视轴指向机体 z（正下方），
     *   图像上方对应机体前方，符合俯视安装的几何关系。
     * image_roll_180 供实机验证后修正镜像误差：图像翻转 180° 时 Cx、Cy 取反（视轴不变）。
     */
    const double s = std::sin(lens_pitch_rad);
    const double c = std::cos(lens_pitch_rad);
    const double flip = image_roll_180 ? -1.0 : 1.0;
    Eigen::Matrix3d r_c2b;
    r_c2b << 0.0, -flip *c, s,
          flip, 0.0, 0.0,
          0.0, flip *s, c;
    return r_c2b;
}

VisionPng::VisionPng(const rclcpp::NodeOptions &options) : Node("vision_png_node", options)
{
    // 参数声明与读取（默认值适配 640x480 相机）
    n_png_ = declare_parameter<double>("N_png", 4.2);
    los_filter_alpha_ = declare_parameter<double>("los_filter_alpha", 0.25);
    max_los_rate_ = declare_parameter<double>("max_los_rate", 4.0);
    max_direction_rate_ = declare_parameter<double>("max_direction_rate", 6.0);
    speed_cmd_ = declare_parameter<double>("speed_cmd", 32.0);
    d_gain_ = declare_parameter<double>("d_gain", 32.0);
    k_fov_yaw_ = declare_parameter<double>("k_fov_yaw", 3.5);
    slowdown_angle_ = declare_parameter<double>("slowdown_angle", 0.8);
    camera_pitch_deg_ = std::clamp(declare_parameter<double>("camera_pitch_deg", 41.0), 0.0, 90.0);
    lead_gain_ = declare_parameter<double>("lead_gain", 10.0);
    velocity_track_gain_ = declare_parameter<double>("velocity_track_gain", 3.8);
    max_accel_ = declare_parameter<double>("max_accel", 38.0);
    lost_prediction_horizon_ = declare_parameter<double>("lost_prediction_horizon", 0.45);
    coast_thresh_ = declare_parameter<int>("coast_thresh", 45);
    acquire_v_angle_max_ = declare_parameter<double>("acquire_v_angle_max", 0.8);
    min_agl_m_ = declare_parameter<double>("min_agl_m", 0.5);
    search_return_radius_ = declare_parameter<double>("search_return_radius", 5.0);
    lost_thresh_ = declare_parameter<int>("lost_thresh", 60);
    image_width_ = declare_parameter<int>("image_width", 640);
    image_height_ = declare_parameter<int>("image_height", 480);
    focal_length_ = declare_parameter<double>("focal_length", 172.27);
    image_roll_180_ = declare_parameter<bool>("image_roll_180", false);
    standby_altitude_ = declare_parameter<double>("standby_altitude", -2.5);
    takeoff_delay_s_ = declare_parameter<double>("takeoff_delay_s", 28.0);
    search_advance_limit_ = declare_parameter<double>("search_advance_limit", 6.0);
    search_advance_speed_ = declare_parameter<double>("search_advance_speed", 0.0);
    cx_ = image_width_ / 2.0;
    cy_ = image_height_ / 2.0;
    last_los_vec_ = Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());

    mode_pub_ = create_publisher<OffboardControlMode>("fmu/in/offboard_control_mode", 10);
    trajectory_pub_ = create_publisher<TrajectorySetpoint>("fmu/in/trajectory_setpoint", 10);
    command_pub_ = create_publisher<VehicleCommand>("fmu/in/vehicle_command", 10);
    data_pub_ = create_publisher<DataMsg>("/fpv_camera/vpng_data", 10);
    pitch_cmd_pub_ = create_publisher<std_msgs::msg::Float64>("/fpv_camera/pitch_cmd_deg", 1);

    detect_sub_ = create_subscription<RectMsg>("/fpv_camera/detect_result", 10,
                  [this](RectMsg::ConstSharedPtr msg)
    {
        on_detection(*msg);
    });
    const auto qos = rclcpp::SensorDataQoS();
    camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>("/fpv_camera/camera_info", qos,
                       [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
    {
        camera_info_callback(*msg);
    });
    attitude_sub_ = create_subscription<VehicleAttitude>("fmu/out/vehicle_attitude", qos,
                    [this](VehicleAttitude::ConstSharedPtr msg)
    {
        vehicle_attitude_callback(*msg);
    });
    position_sub_ = create_subscription<VehicleLocalPosition>("fmu/out/vehicle_local_position", qos,
                    [this](VehicleLocalPosition::ConstSharedPtr msg)
    {
        on_position(*msg);
    });
    status_sub_ = create_subscription<VehicleStatus>("fmu/out/vehicle_status_v1", qos,
                  [this](VehicleStatus::ConstSharedPtr msg)
    {
        status_callback(*msg);
    });
    hover_sub_ = create_subscription<HoverThrustEstimate>("fmu/out/hover_thrust_estimate", qos,
                 [this](HoverThrustEstimate::ConstSharedPtr msg)
    {
        hover_thrust_callback(*msg);
    });
    pitch_state_sub_ = create_subscription<std_msgs::msg::Float64>("/fpv_camera/pitch_state_deg", qos,
                       [this](std_msgs::msg::Float64::ConstSharedPtr msg)
    {
        pitch_state_callback(*msg);
    });
    hit_sub_ = create_subscription<std_msgs::msg::Bool>("/intercept/hit", 10,
               [this](std_msgs::msg::Bool::ConstSharedPtr msg)
    {
        hit_callback(*msg);
    });

    // 高速大前倾拦截时将镜头适当上仰，抵消机身俯冲低头避免目标飞出画面上沿；
    // 本模型关节角 0 = 水平前视、正值 = 沿机身轴向上仰（90 = 正对机头/推力轴）。
    lens_pitch_rad_ = (90.0 + camera_pitch_deg_) * M_PI / 180.0;
    std_msgs::msg::Float64 pitch_cmd;
    pitch_cmd.data = camera_pitch_deg_;
    pitch_cmd_pub_->publish(pitch_cmd);

    node_start_ = std::chrono::steady_clock::now();
    control_timer_ = create_wall_timer(std::chrono::milliseconds(10),
                                       std::bind(&VisionPng::control_loop, this));
    RCLCPP_INFO(get_logger(),
                "vision_png_node started | focal=%.1f img=%dx%d N=%.1f alpha=%.2f spd=%.1f standby=%.1f",
                focal_length_, image_width_, image_height_, n_png_, los_filter_alpha_,
                speed_cmd_, standby_altitude_);
}

void VisionPng::reset()
{
    state_ = VpngState::TAKE_OFF;
    lost_frames_ = 0;
    lost_seconds_ = 0.0;
    last_detection_stamp_ns_ = 0;
    prev_png_detect_stamp_ns_ = 0;
    new_detection_ready_ = false;
    detect_roll_ = detect_pitch_ = detect_yaw_ = 0.0;
    detect_x_ = detect_y_ = detect_h_ = 0;
    detect_w_ = -1;
    los_angle_v_ = los_angle_z_ = 0;
    d_v_angle_v_ = d_v_angle_z_ = 0;
    ex_ = ey_ = 0;
    d_yaw_ = 0;
    coast_vx_ = coast_vy_ = coast_vz_ = coast_yaw_ = 0;
    vel_vx_ = vel_vy_ = vel_vz_ = 0;
    png_initialized_ = false;
    desired_direction_ = Eigen::Vector3d::UnitX();
    last_valid_los_ = Eigen::Vector3d::UnitX();
    filtered_los_rate_ = Eigen::Vector3d::Zero();
    last_los_vec_ = Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
    last_png_sample_ = 0;
    last_los_sample_us_ = 0;
    pitch_warmup_ticks_ = 0;
}

void VisionPng::start_searching()
{
    state_ = VpngState::SEARCHING;
    lost_frames_ = 0;
}

void VisionPng::simulate_hit()
{
    if (state_ != VpngState::DONE)
    {
        RCLCPP_WARN(get_logger(), "Intercept hit reported. Holding position.");
        state_ = VpngState::DONE;
    }
}

void VisionPng::on_detection(const RectMsg &msg)
{
    detect_x_ = msg.x;
    detect_y_ = msg.y;
    detect_w_ = msg.width;
    detect_h_ = msg.height;
    const int64_t signed_stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
    const uint64_t stamp_ns = signed_stamp > 0 ? static_cast<uint64_t>(signed_stamp) : 0;
    auto note_lost = [this, stamp_ns]()
    {
        // 检测节点以 60Hz 重发状态；时间戳不可用时退回计数换算，便于离线测试。
        ++lost_frames_;
        if (stamp_ns > 0 && last_detection_stamp_ns_ > 0 && stamp_ns > last_detection_stamp_ns_)
        {
            lost_seconds_ = static_cast<double>(stamp_ns - last_detection_stamp_ns_) * 1e-9;
        }
        else
        {
            lost_seconds_ = lost_frames_ / 60.0;
        }
    };
    if (msg.width < 0)
    {
        note_lost();
        return;
    }

    double frame_roll = roll_, frame_pitch = pitch_, frame_yaw = yaw_;
    lookup_attitude(stamp_ns, frame_roll, frame_pitch, frame_yaw);

    // 获取几何门控：真实目标与本机高度相近，LOS 接近水平；亮色地板上的特征
    // 误检 LOS 陡峭向下（实验中 ~1.4-1.5 rad），直接按丢失帧处理，避免向地面俯冲。
    if (state_ == VpngState::SEARCHING || state_ == VpngState::TRACK_LOST)
    {
        const Eigen::Matrix3d r_c2b = camera_to_body(lens_pitch_rad_, image_roll_180_);
        double v_angle_tmp = 0, z_angle_tmp = 0;
        los_angles((msg.x + msg.width / 2.0) - cx_, (msg.y + msg.height / 2.0) - cy_,
                   focal_length_, frame_roll, frame_pitch, frame_yaw, r_c2b, v_angle_tmp, z_angle_tmp);
        if (v_angle_tmp > acquire_v_angle_max_)
        {
            note_lost();
            return;
        }
    }

    lost_frames_ = 0;
    lost_seconds_ = 0.0;
    if (stamp_ns == 0 || stamp_ns != last_detection_stamp_ns_)
    {
        new_detection_ready_ = true;
        detect_roll_ = frame_roll;
        detect_pitch_ = frame_pitch;
        detect_yaw_ = frame_yaw;
        if (stamp_ns > 0)
        {
            last_detection_stamp_ns_ = stamp_ns;
        }
    }
    if (state_ == VpngState::SEARCHING)
    {
        RCLCPP_INFO(get_logger(), "Vision target detected, entering INTERCEPT.");
        state_ = VpngState::INTERCEPT;
    }
    if (state_ == VpngState::TRACK_LOST)
    {
        RCLCPP_INFO(get_logger(), "Target reacquired, resuming INTERCEPT.");
        png_initialized_ = false;  // 重新初始化 PNG
        last_los_vec_.setConstant(std::numeric_limits<double>::quiet_NaN());
        state_ = VpngState::INTERCEPT;
    }
}

void VisionPng::camera_info_callback(const sensor_msgs::msg::CameraInfo &msg)
{
    if (camera_info_ok_)
    {
        return;
    }
    // 只取一次内参：焦距、光轴与分辨率
    focal_length_ = msg.k[0];
    cx_ = msg.k[2];
    cy_ = msg.k[5];
    image_width_ = static_cast<int>(msg.width);
    image_height_ = static_cast<int>(msg.height);
    camera_info_ok_ = true;
    camera_info_sub_.reset();  // 内参只需一次，取完即退订
    RCLCPP_INFO(get_logger(), "Camera info %dx%d focal=%.2f cx=%.1f cy=%.1f",
                image_width_, image_height_, focal_length_, cx_, cy_);
}

void VisionPng::vehicle_attitude_callback(const VehicleAttitude &msg)
{
    const double q0 = msg.q[0], q1 = msg.q[1], q2 = msg.q[2], q3 = msg.q[3];
    roll_ = std::atan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2));
    pitch_ = std::asin(std::clamp(2 * (q0 * q2 - q3 * q1), -1.0, 1.0));
    yaw_ = std::atan2(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 * q2 + q3 * q3));

    const int64_t now_ns = this->now().nanoseconds();
    if (now_ns > 0)
    {
        attitude_history_.push_back({static_cast<uint64_t>(now_ns), roll_, pitch_, yaw_});
        while (attitude_history_.size() > 120)
        {
            attitude_history_.pop_front();
        }
    }
}

void VisionPng::lookup_attitude(uint64_t stamp_ns, double &roll, double &pitch, double &yaw) const
{
    roll = roll_;
    pitch = pitch_;
    yaw = yaw_;
    if (stamp_ns == 0 || attitude_history_.empty())
    {
        return;
    }
    uint64_t best_diff = UINT64_MAX;
    for (const auto &sample : attitude_history_)
    {
        const uint64_t diff = sample.stamp_ns > stamp_ns
                              ? (sample.stamp_ns - stamp_ns)
                              : (stamp_ns - sample.stamp_ns);
        if (diff < best_diff)
        {
            best_diff = diff;
            roll = sample.roll;
            pitch = sample.pitch;
            yaw = sample.yaw;
        }
    }
}

void VisionPng::pitch_state_callback(const std_msgs::msg::Float64 &msg)
{
    // 关节角 0 = 机体系正前 (+X)，正值绕 -Y 上仰朝向机头 (+Z)；
    // camera_to_body(θ) 中 θ=90° 正前、90°+q 上仰 q，故 θ = 90° + 关节角。
    lens_pitch_rad_ = (90.0 + msg.data) * M_PI / 180.0;
}

void VisionPng::hover_thrust_callback(const HoverThrustEstimate &msg)
{
    if (msg.valid)
    {
        hover_thrust_ = msg.hover_thrust;
        hover_thrust_ok_ = true;
    }
}

void VisionPng::status_callback(const VehicleStatus &msg)
{
    status_ = msg;
}

void VisionPng::hit_callback(const std_msgs::msg::Bool &msg)
{
    if (msg.data)
    {
        simulate_hit();
    }
}

void VisionPng::on_position(const VehicleLocalPosition &pos)
{
    vel_vx_ = pos.vx;
    vel_vy_ = pos.vy;
    vel_vz_ = pos.vz;
    if (pos.z_valid)
    {
        local_z_ = pos.z;
    }
    if (pos.xy_valid)
    {
        local_x_ = pos.x;
        local_y_ = pos.y;
        position_ok_ = true;
    }

    // 拦截中仅在收到新相机检测帧时跑 PNG 数学，避免旧像素配新姿态产生虚假 LOS 角速度
    if (state_ == VpngState::INTERCEPT && new_detection_ready_ && pos.timestamp_sample != 0 &&
            (last_png_sample_ == 0 ||
             (pos.timestamp_sample > last_png_sample_ &&
              pos.timestamp_sample - last_png_sample_ >= k_png_interval_us)))
    {
        last_png_sample_ = pos.timestamp_sample;
        png_calculate(pos.timestamp_sample);
    }
}

void VisionPng::tick()
{
    TrajectorySetpoint target{};
    target.position.fill(unused);
    target.velocity.fill(unused);
    target.acceleration.fill(unused);
    target.jerk.fill(unused);
    target.yaw = unused;

    switch (state_)
    {
        case VpngState::TAKE_OFF:
            handle_takeoff();
            return;  // 起飞阶段的位置目标在 handle_takeoff 内部发布
        case VpngState::SEARCHING:
            handle_searching(target);
            break;
        case VpngState::INTERCEPT:
            handle_intercept(target);
            break;
        case VpngState::TRACK_LOST:
            handle_track_lost(target);
            break;
        case VpngState::DONE:
            handle_done(target);
            break;
    }

    // Offboard 心跳照发；速度+加速度前馈在已解锁且处于 Offboard 时发布
    target_ = target;
    const bool use_accel = (state_ == VpngState::INTERCEPT &&
                            (lost_frames_ == 0 || lost_seconds_ < 0.12) &&
                            std::isfinite(target.acceleration[0]));
    publish_mode(false, true, use_accel);
    if (status_.arming_state == status_.ARMING_STATE_ARMED &&
            status_.nav_state == status_.NAVIGATION_STATE_OFFBOARD)
    {
        if (!use_accel)
        {
            target.acceleration.fill(unused);
        }
        target.timestamp = status_.timestamp;
        trajectory_pub_->publish(target);
    }
}

void VisionPng::control_loop()
{
    tick();
}

void VisionPng::publish_mode(bool position, bool velocity, bool acceleration)
{
    OffboardControlMode msg{};
    msg.timestamp = status_.timestamp;
    msg.position = position;
    msg.velocity = velocity;
    msg.acceleration = acceleration;
    mode_pub_->publish(msg);
}

void VisionPng::publish_setpoint(float vx, float vy, float vz, float yaw_rate)
{
    publish_mode(false, true, false);
    TrajectorySetpoint msg{};
    msg.position.fill(unused);
    msg.velocity = {vx, vy, vz};
    msg.acceleration.fill(unused);
    msg.jerk.fill(unused);
    msg.yaw = unused;
    msg.yawspeed = yaw_rate;
    msg.timestamp = status_.timestamp;
    trajectory_pub_->publish(msg);
}

void VisionPng::publish_position_setpoint(float x, float y, float z)
{
    publish_mode(true);
    TrajectorySetpoint msg{};
    msg.position = {x, y, z};
    msg.velocity.fill(unused);
    msg.acceleration.fill(unused);
    msg.jerk.fill(unused);
    msg.yaw = yaw_;
    msg.yawspeed = unused;
    msg.timestamp = status_.timestamp;
    trajectory_pub_->publish(msg);
}

void VisionPng::publish_vehicle_command(uint16_t command, float param1, float param2)
{
    VehicleCommand msg{};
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

void VisionPng::handle_takeoff()
{
    // 待命期间持续下发镜头目标上仰角，使云台关节在起飞前彻底收敛稳定，拦截中不再摆动
    if (++pitch_warmup_ticks_ % 50 == 1)
    {
        std_msgs::msg::Float64 pitch_cmd;
        pitch_cmd.data = camera_pitch_deg_;
        pitch_cmd_pub_->publish(pitch_cmd);
    }

    // 起飞延迟：等目标机先稳定飞行（场景要求目标先飞、拦截机后追）
    const double uptime = std::chrono::duration<double>(
                              std::chrono::steady_clock::now() - node_start_).count();
    if (uptime < takeoff_delay_s_)
    {
        return;
    }
    // 参考 uav_vision_png TAKE_OFF：每拍无条件发布位置目标——Offboard 模式要求
    // setpoint 流不断流，断流后 PX4 会置 offboard_control_signal_lost 并拒绝解锁
    ++takeoff_ticks_;
    publish_position_setpoint(0.0f, 0.0f, static_cast<float>(standby_altitude_));
    if (takeoff_ticks_ < 30)
    {
        return;
    }
    if (takeoff_ticks_ % 50 == 0)
    {
        // 分步持久请求：飞前检查有间歇性失败（仿真负载下 pre_flight_checks_pass
        // 闪断），由 PX4 自行把关——解锁指令在 Offboard 确认后每 0.5 s 重发，
        // 直到落在健康窗口内被接受（与 fpv_target_sim 的成功策略一致）。
        if (status_.nav_state != status_.NAVIGATION_STATE_OFFBOARD)
        {
            publish_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6);
        }
        else if (status_.arming_state != status_.ARMING_STATE_ARMED)
        {
            publish_vehicle_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1);
            RCLCPP_INFO(get_logger(), "Requesting arm (t=%d).", takeoff_ticks_);
        }
    }

    const float alt_error = std::abs(local_z_ - static_cast<float>(standby_altitude_));
    // 起飞完成判据：高度收敛即可。原实现的 hover_thrust_ok_ 在本 SITL 中可能
    // 永远为 false（fmu/out/hover_thrust_estimate 话题不发布，已实测多轮），
    // 拦截机会永久卡在 TAKE_OFF；话题可用时仍然采纳。
    const bool guidance_ready = hover_thrust_ok_ ||
                                (status_.arming_state == status_.ARMING_STATE_ARMED &&
                                 status_.nav_state == status_.NAVIGATION_STATE_OFFBOARD);
    if (guidance_ready && alt_error < 0.5f)
    {
        RCLCPP_INFO(get_logger(), "Takeoff complete z=%.2f hover=%.3f, entering SEARCHING.",
                    local_z_, hover_thrust_);
        enter_searching();
    }
}

void VisionPng::enter_searching()
{
    state_ = VpngState::SEARCHING;
    search_h0_ = yaw_;
    search_entry_x_ = local_x_;
    search_entry_y_ = local_y_;
    std_msgs::msg::Float64 pitch_cmd;
    pitch_cmd.data = camera_pitch_deg_;
    pitch_cmd_pub_->publish(pitch_cmd);
}

void VisionPng::handle_searching(TrajectorySetpoint &target)
{
    // 搜索推进：沿进入 SEARCHING 时机头方向（目标所在方位）向前飞
    // search_advance_limit_ 米，缩小与目标的初始 20 m 间距；机头保持前向，
    // 目标绕圈穿越视场即被检测锁定。推进完毕仍未锁定则原地慢旋扫掠。
    target.velocity = {0, 0, 0};
    target.yawspeed = 0;
    double vz_hold = 0.0;
    if (position_ok_)
    {
        const double traveled = std::hypot(local_x_ - search_entry_x_,
                                           local_y_ - search_entry_y_);
        if (traveled < search_advance_limit_)
        {
            target.velocity[0] = static_cast<float>(std::cos(search_h0_) * search_advance_speed_);
            target.velocity[1] = static_cast<float>(std::sin(search_h0_) * search_advance_speed_);
        }
        // 高度向待机值收敛
        vz_hold = std::clamp(static_cast<float>((standby_altitude_ - local_z_) * 0.8),
                             -1.0f, 1.0f);
        target.velocity[2] = vz_hold;
    }
}

void VisionPng::handle_intercept(TrajectorySetpoint &target)
{
    if (lost_frames_ >= lost_thresh_)
    {
        RCLCPP_WARN(get_logger(), "Target lost for %d frames, switching to TRACK_LOST.", lost_frames_);
        state_ = VpngState::TRACK_LOST;
        handle_track_lost(target);
        return;
    }
    if (lost_frames_ > 0)
    {
        // 仅在有限时间窗内按最后 LOS 角速度外推；超过窗口只保持最后预测方向。
        const double prediction_time = std::clamp(lost_seconds_, 0.0, lost_prediction_horizon_);
        Eigen::Vector3d predicted = rotate_direction(last_valid_los_, filtered_los_rate_,
                                    prediction_time, max_los_rate_);
        predicted = limit_elevation(predicted, M_PI / 4.0);
        const double coast_speed = std::sqrt(static_cast<double>(coast_vx_) * coast_vx_ +
                                             static_cast<double>(coast_vy_) * coast_vy_ +
                                             static_cast<double>(coast_vz_) * coast_vz_);
        const double coast_window_s = std::max(1e-3, coast_thresh_ / 60.0);
        const double decay_elapsed = std::max(0.0, lost_seconds_ - 0.15);
        const double decay = 1.0 - 0.4 * std::clamp(decay_elapsed / coast_window_s, 0.0, 1.0);
        Eigen::Vector3d command = predicted * (coast_speed * decay);
        if (local_z_ > -min_agl_m_)
        {
            command.z() = std::min(command.z(), -0.3);
        }
        target.velocity = {static_cast<float>(command.x()), static_cast<float>(command.y()),
                           static_cast<float>(command.z())
                          };
        target.yawspeed = coast_yaw_;
        if (lost_seconds_ < 0.12)
        {
            const Eigen::Vector3d vel(vel_vx_, vel_vy_, vel_vz_);
            const double axial_acc = std::clamp(velocity_track_gain_ * (command - vel).dot(predicted),
                                                0.0, max_accel_);
            Eigen::Vector3d accel = axial_acc * predicted;
            accel.z() = std::min(accel.z(), 6.0);
            target.acceleration = {static_cast<float>(accel.x()),
                                   static_cast<float>(accel.y()),
                                   static_cast<float>(accel.z())
                                  };
        }
        return;
    }

    // 偏航可消除水平像素误差 ex_，俯仰则与前飞加速度强耦合；降低 ey_ 权重避免大俯冲时误减速。
    const double axis_error = std::atan2(std::hypot(ex_, 0.30 * ey_), focal_length_);
    const double effective_error = std::max(0.0, axis_error - 0.18);
    const double alignment = 1.0 - std::clamp(effective_error / std::max(0.1, slowdown_angle_),
                             0.0, 1.0);
    constexpr double min_speed = 3.0;
    const double speed_limit = min_speed + (std::max(min_speed, speed_cmd_) - min_speed) * alignment;
    const double vel_total = std::sqrt(static_cast<double>(vel_vx_) * vel_vx_ +
                                       static_cast<double>(vel_vy_) * vel_vy_ +
                                       static_cast<double>(vel_vz_) * vel_vz_);
    const double d_v = std::clamp(vel_total + d_gain_, min_speed, speed_limit);
    Eigen::Vector3d command = desired_direction_ * d_v;
    // 垂直速度完全来自三维 PNG；接近地面时仍强制上升，避免触地。
    if (local_z_ > -min_agl_m_)
    {
        command.z() = std::min(command.z(), -0.3);
    }
    coast_vx_ = static_cast<float>(command.x());
    coast_vy_ = static_cast<float>(command.y());
    coast_vz_ = static_cast<float>(command.z());
    coast_yaw_ = static_cast<float>(d_yaw_);
    target.velocity = {coast_vx_, coast_vy_, coast_vz_};
    target.yawspeed = static_cast<float>(d_yaw_);

    // 导弹三维真比例导引法向加速度前馈 + 轴向全速撞击加速度前馈
    const Eigen::Vector3d vel(vel_vx_, vel_vy_, vel_vz_);
    const double closing_speed = std::max(14.0, vel.dot(last_valid_los_));
    Eigen::Vector3d a_pn = n_png_ * closing_speed *
                           filtered_los_rate_.cross(last_valid_los_);
    const double max_normal = 0.8 * max_accel_;
    if (a_pn.norm() > max_normal && a_pn.norm() > 1e-9)
    {
        a_pn *= max_normal / a_pn.norm();
    }
    const Eigen::Vector3d v_error = command - vel;
    const double axial_acc = std::clamp(velocity_track_gain_ * v_error.dot(last_valid_los_),
                                        0.0, max_accel_);
    Eigen::Vector3d accel = a_pn + axial_acc * last_valid_los_;
    if (accel.norm() > max_accel_ && accel.norm() > 1e-9)
    {
        accel *= max_accel_ / accel.norm();
    }
    accel.z() = std::min(accel.z(), 6.0);
    if (local_z_ > -min_agl_m_)
    {
        accel.z() = std::min(accel.z(), -5.0);
    }
    target.acceleration = {static_cast<float>(accel.x()),
                           static_cast<float>(accel.y()),
                           static_cast<float>(accel.z())
                          };
}

void VisionPng::handle_track_lost(TrajectorySetpoint &target)
{
    // 丢失后不悬停：沿最后已知速度继续追击（60% 衰减防冲过头），高度向待机值
    // 收敛。悬停只会让目标飞出视野；持续飞行才能在检测恢复时立即重新锁定。
    // 若离出生点超过返航半径，压制追击并优先返航，避免越飞越远。
    const float decay = 0.6f;
    float vx = coast_vx_ * decay, vy = coast_vy_ * decay, vz = coast_vz_ * decay;
    if (position_ok_)
    {
        const double horiz = std::hypot(local_x_, local_y_);
        if (horiz > search_return_radius_)
        {
            const double speed = std::min(2.0, 0.5 * (horiz - search_return_radius_) + 0.5);
            vx = static_cast<float>(-local_x_ / horiz * speed);
            vy = static_cast<float>(-local_y_ / horiz * speed);
        }
        vz = std::clamp(static_cast<float>((standby_altitude_ - local_z_) * 0.8), -1.0f, 1.0f);
        if (local_z_ > -min_agl_m_)
        {
            vz = std::min(vz, -0.3f);  // 返航时同样遵守追击高度下限
        }
    }
    target.velocity = {vx, vy, vz};
    target.yawspeed = std::abs(d_yaw_) > 0.01 ? static_cast<float>(d_yaw_) : -0.2f;
}

void VisionPng::handle_done(TrajectorySetpoint &target)
{
    target.velocity = {0, 0, 0};
    target.yawspeed = 0;
}

void VisionPng::png_calculate(uint64_t sample_time_us)
{
    new_detection_ready_ = false;
    if (detect_w_ < 0)
    {
        return;  // 目标丢失时不污染最后的有效 LOS 与角速度
    }

    ex_ = (detect_x_ + detect_w_ / 2.0) - cx_;
    ey_ = (detect_y_ + detect_h_ / 2.0) - cy_;

    // 像素射线经相机、曝光时刻对应的机体姿态旋转到 NED，再归一化为三维 LOS 方向。
    const Eigen::Matrix3d r_c2b = camera_to_body(lens_pitch_rad_, image_roll_180_);
    const Eigen::Vector3d nt(ex_, ey_, focal_length_);
    const Eigen::Vector3d nt_ned = body_to_ned(detect_roll_, detect_pitch_, detect_yaw_) * r_c2b * nt;

    // 检测节点 60Hz 重复发布最近状态：LOS 与上一帧完全相同则跳过，只处理新画面。
    if (nt_ned == last_los_vec_ || nt_ned.norm() < 1e-9)
    {
        return;
    }
    last_los_vec_ = nt_ned;
    const Eigen::Vector3d current_los = nt_ned.normalized();

    double current_v = 0.0, current_z = 0.0;
    los_angles(ex_, ey_, focal_length_, detect_roll_, detect_pitch_, detect_yaw_, r_c2b, current_v, current_z);
    double diff_los_v = std::remainder(current_v - los_angle_v_, 2.0 * M_PI);
    double diff_los_z = std::remainder(current_z - los_angle_z_, 2.0 * M_PI);

    if (!png_initialized_)
    {
        // 捕获时先采用直接追踪；后续按视线旋转率叠加无漂移比例前置速度。
        desired_direction_ = limit_elevation(current_los, M_PI / 4.0);
        last_valid_los_ = current_los;
        filtered_los_rate_.setZero();
        last_los_sample_us_ = sample_time_us;
        prev_png_detect_stamp_ns_ = last_detection_stamp_ns_;
        png_initialized_ = true;
        diff_los_v = diff_los_z = 0.0;
        RCLCPP_INFO(get_logger(), "PNG initialized: LOS v=%.3f z=%.3f", current_v, current_z);
    }
    else if (last_los_sample_us_ > 0 && sample_time_us > last_los_sample_us_)
    {
        double dt = static_cast<double>(sample_time_us - last_los_sample_us_) * 1e-6;
        if (last_detection_stamp_ns_ > prev_png_detect_stamp_ns_ && prev_png_detect_stamp_ns_ > 0)
        {
            const double frame_dt = static_cast<double>(
                                        last_detection_stamp_ns_ - prev_png_detect_stamp_ns_) * 1e-9;
            if (frame_dt >= 0.005 && frame_dt <= 0.5)
            {
                dt = frame_dt;
            }
        }
        if (dt > 0.5)
        {
            // 拦截状态下重新出现时，不把长时间中断累积成一次大旋转。
            desired_direction_ = limit_elevation(current_los, M_PI / 4.0);
            filtered_los_rate_.setZero();
        }
        else
        {
            Eigen::Vector3d measured_rate = los_angular_rate(last_valid_los_, current_los, dt);
            const double rate_limit = std::max(0.1, max_los_rate_);
            const double measured_norm = measured_rate.norm();
            if (measured_norm > rate_limit)
            {
                measured_rate *= rate_limit / measured_norm;
            }
            const double alpha = std::clamp(los_filter_alpha_, 0.0, 1.0);
            filtered_los_rate_ = alpha * measured_rate + (1.0 - alpha) * filtered_los_rate_;

            // 以当前 LOS 为基准叠加视线旋转比例前置速度，既避免方向积分漂移，又抑制爬升超调
            Eigen::Vector3d v_lead = lead_gain_ * filtered_los_rate_.cross(current_los);
            const double lead_norm = v_lead.norm();
            if (lead_norm > 12.0)
            {
                v_lead *= 12.0 / lead_norm;
            }
            const Eigen::Vector3d collision_vel = speed_cmd_ * current_los + v_lead;
            desired_direction_ = limit_elevation(collision_vel.normalized(), M_PI / 4.0);
        }
        last_valid_los_ = current_los;
        last_los_sample_us_ = sample_time_us;
        prev_png_detect_stamp_ns_ = last_detection_stamp_ns_;
    }

    los_angle_v_ = current_v;
    los_angle_z_ = current_z;
    d_v_angle_v_ = std::atan2(desired_direction_.z(),
                              std::hypot(desired_direction_.x(), desired_direction_.y()));
    d_v_angle_z_ = std::atan2(desired_direction_.x(), desired_direction_.y());

    // 角度误差负责把目标拉回光轴，惯性系 LOS 角速度前馈负责跟随运动目标。
    const double yaw_error = std::atan2(ex_, focal_length_);
    d_yaw_ = std::clamp(k_fov_yaw_ * yaw_error + filtered_los_rate_.z(), -2.5, 2.5);

    // 调试数据发布（仅记录与画图，acc_normal/vel_normal 暂不参与）。
    const Eigen::Vector3d vel(vel_vx_, vel_vy_, vel_vz_);
    DataMsg data{};
    data.d_v_angle_v = static_cast<float>(d_v_angle_v_);
    data.d_v_angle_z = static_cast<float>(d_v_angle_z_);
    data.v_angle_v = static_cast<float>(std::atan2(vel(2), std::hypot(vel(0), vel(1))));
    data.v_angle_z = static_cast<float>(std::atan2(vel(0), vel(1)));
    data.los_angle_v = static_cast<float>(los_angle_v_);
    data.los_angle_z = static_cast<float>(los_angle_z_);
    data.diff_los_angle_v = static_cast<float>(diff_los_v);
    data.diff_los_angle_z = static_cast<float>(diff_los_z);
    data.ex = static_cast<float>(ex_);
    data.ey = static_cast<float>(ey_);
    data.yaw = static_cast<float>(yaw_);
    data.pitch = static_cast<float>(pitch_);
    data.roll = static_cast<float>(roll_);
    data.pixel_u = static_cast<float>(detect_x_ + detect_w_ / 2.0);
    data.pixel_v = static_cast<float>(detect_y_ + detect_h_ / 2.0);
    data.acc_normal = 0;
    data.vel_total = static_cast<float>(vel.norm());
    data.vel_normal = 0;
    data_pub_->publish(data);
}
}
