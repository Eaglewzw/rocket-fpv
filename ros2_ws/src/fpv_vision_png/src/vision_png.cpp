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
constexpr uint64_t k_png_interval_us = 50000;  // PNG 数学更新节拍 20Hz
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
    z_angle = std::atan2(nt_ned(0), nt_ned(1));                         // 方位角（北=0，顺时针）
}

void VisionPng::velocity_from_angles(double v_angle, double z_angle, double speed,
                                     float &vx, float &vy, float &vz)
{
    vx = static_cast<float>(std::cos(v_angle) * std::sin(z_angle) * speed);  // NED North
    vy = static_cast<float>(std::cos(v_angle) * std::cos(z_angle) * speed);  // NED East
    vz = static_cast<float>(std::sin(v_angle) * speed);                      // NED Down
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

VisionPng::VisionPng() : Node("vision_png_node")
{
    // 参数声明与读取（默认值适配 640x480 相机，丢失记忆窗口按合成图像检测密度放宽）
    n_png_ = declare_parameter<double>("N_png", 4.0);
    kv_ = declare_parameter<double>("kv", 4.0);
    kz_ = declare_parameter<double>("kz", 4.0);
    speed_cmd_ = declare_parameter<double>("speed_cmd", 5.0);
    d_gain_ = declare_parameter<double>("d_gain", 1.0);
    k1_yaw_ = declare_parameter<double>("k1_yaw", 0.0025);
    k2_yaw_ = declare_parameter<double>("k2_yaw", 0.001);
    k_ey_ = declare_parameter<double>("k_ey", 0.0125);
    coast_thresh_ = declare_parameter<int>("coast_thresh", 120);
    acquire_v_angle_max_ = declare_parameter<double>("acquire_v_angle_max", 0.8);
    min_agl_m_ = declare_parameter<double>("min_agl_m", 0.5);
    search_return_radius_ = declare_parameter<double>("search_return_radius", 5.0);
    lost_thresh_ = declare_parameter<int>("lost_thresh", 300);
    image_width_ = declare_parameter<int>("image_width", 640);
    image_height_ = declare_parameter<int>("image_height", 480);
    focal_length_ = declare_parameter<double>("focal_length", 172.27);
    image_roll_180_ = declare_parameter<bool>("image_roll_180", false);
    standby_altitude_ = declare_parameter<double>("standby_altitude", -2.5);
    takeoff_delay_s_ = declare_parameter<double>("takeoff_delay_s", 8.0);
    search_advance_limit_ = declare_parameter<double>("search_advance_limit", 6.0);
    search_advance_speed_ = declare_parameter<double>("search_advance_speed", 1.5);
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

    // 拦截场景需要前视：实测标定本模型 pitch 0 = 水平前视、90 = 垂直向下
    // （与文档标注相反，以 live 帧验证为准），进入待机即把镜头打到 0°。
    std_msgs::msg::Float64 pitch_cmd;
    pitch_cmd.data = 0.0;
    pitch_cmd_pub_->publish(pitch_cmd);

    node_start_ = std::chrono::steady_clock::now();
    control_timer_ = create_wall_timer(std::chrono::milliseconds(20),
                                       std::bind(&VisionPng::control_loop, this));
    RCLCPP_INFO(get_logger(),
                "vision_png_node started | focal=%.1f img=%dx%d kv=%.1f kz=%.1f spd=%.1f standby=%.1f",
                focal_length_, image_width_, image_height_, kv_, kz_, speed_cmd_, standby_altitude_);
}

void VisionPng::reset()
{
    state_ = VpngState::TAKE_OFF;
    lost_frames_ = 0;
    detect_x_ = detect_y_ = detect_h_ = 0;
    detect_w_ = -1;
    los_angle_v_ = los_angle_z_ = last_los_angle_v_ = last_los_angle_z_ = 0;
    d_v_angle_v_ = d_v_angle_z_ = last_v_angle_v_ = last_v_angle_z_ = 0;
    ex_ = ey_ = 0;
    d_yaw_ = last_ex_ = 0;
    coast_vx_ = coast_vy_ = coast_vz_ = coast_yaw_ = 0;
    vel_vx_ = vel_vy_ = vel_vz_ = 0;
    png_initialized_ = false;
    last_los_vec_ = Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
    last_png_sample_ = 0;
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
    if (msg.width < 0)
    {
        // 检测节点 60Hz 重复发布最近状态，丢失帧按发布节拍累计，与参考工程计数语义一致
        lost_frames_++;
        return;
    }

    // 获取几何门控：真实目标与本机高度相近，LOS 接近水平；亮色地板上的特征
    // 误检 LOS 陡峭向下（实验中 ~1.4-1.5 rad），直接按丢失帧处理，避免向地面俯冲。
    if (state_ == VpngState::SEARCHING || state_ == VpngState::TRACK_LOST)
    {
        const Eigen::Matrix3d r_c2b = camera_to_body(lens_pitch_rad_, image_roll_180_);
        double v_angle_tmp = 0, z_angle_tmp = 0;
        los_angles((msg.x + msg.width / 2.0) - cx_, (msg.y + msg.height / 2.0) - cy_,
                   focal_length_, roll_, pitch_, yaw_, r_c2b, v_angle_tmp, z_angle_tmp);
        if (v_angle_tmp > acquire_v_angle_max_)
        {
            lost_frames_++;
            return;
        }
    }

    lost_frames_ = 0;
    if (state_ == VpngState::SEARCHING)
    {
        RCLCPP_INFO(get_logger(), "Vision target detected, entering INTERCEPT.");
        state_ = VpngState::INTERCEPT;
    }
    if (state_ == VpngState::TRACK_LOST)
    {
        RCLCPP_INFO(get_logger(), "Target reacquired, resuming INTERCEPT.");
        png_initialized_ = false;  // 重新初始化 PNG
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
}

void VisionPng::pitch_state_callback(const std_msgs::msg::Float64 &msg)
{
    // pitch_state_deg 是关节角（0 = 水平前视，90 = 垂直向下，live 帧标定），
    // 而 camera_to_body 的镜头俯仰 θ 采用文档约定（0 = 向下、90 = 前视），
    // 两者互余：θ = 90° - 关节角。
    lens_pitch_rad_ = (90.0 - msg.data) * M_PI / 180.0;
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

    // 拦截中按 20Hz 节流跑 PNG 数学（用位置节拍 timestamp_sample 判节拍）
    if (state_ == VpngState::INTERCEPT && pos.timestamp_sample != 0 &&
            (last_png_sample_ == 0 ||
             (pos.timestamp_sample > last_png_sample_ &&
              pos.timestamp_sample - last_png_sample_ >= k_png_interval_us)))
    {
        last_png_sample_ = pos.timestamp_sample;
        png_calculate();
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

    // Offboard 心跳照发；速度目标只在已解锁且处于 Offboard 时发布，
    // 与键盘节点/参考工程的握手语义一致。
    target_ = target;
    publish_mode(false);
    if (status_.arming_state == status_.ARMING_STATE_ARMED &&
            status_.nav_state == status_.NAVIGATION_STATE_OFFBOARD)
    {
        target.timestamp = status_.timestamp;
        trajectory_pub_->publish(target);
    }
}

void VisionPng::control_loop()
{
    tick();
}

void VisionPng::publish_mode(bool position)
{
    OffboardControlMode msg{};
    msg.timestamp = status_.timestamp;
    msg.position = position;
    msg.velocity = !position;
    mode_pub_->publish(msg);
}

void VisionPng::publish_setpoint(float vx, float vy, float vz, float yaw_rate)
{
    publish_mode(false);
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
    if (takeoff_ticks_ < 15)
    {
        return;
    }
    if (takeoff_ticks_ % 25 == 0)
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
    if (hover_thrust_ok_ && alt_error < 0.5f)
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
    pitch_cmd.data = 0.0;  // 搜索与拦截都需要前视（0 = 水平，见构造函数标定注释）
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
    // 短暂丢失（< coast_thresh 帧）：惯性续飞，保持上一帧速度与偏航
    if (lost_frames_ > 0 && lost_frames_ < coast_thresh_)
    {
        target.velocity = {coast_vx_, coast_vy_, coast_vz_};
        target.yawspeed = coast_yaw_;
        return;
    }
    // 丢失达到 lost_thresh 帧：转 TRACK_LOST
    if (lost_frames_ >= lost_thresh_)
    {
        RCLCPP_WARN(get_logger(), "Target lost for %d frames, switching to TRACK_LOST.", lost_frames_);
        state_ = VpngState::TRACK_LOST;
        handle_track_lost(target);
        return;
    }
    // 正常拦截：速度目标 d_v = min(|V| + d_gain, speed_cmd)，不低于 2 m/s
    const double vel_total = std::sqrt(static_cast<double>(vel_vx_) * vel_vx_ +
                                       static_cast<double>(vel_vy_) * vel_vy_ +
                                       static_cast<double>(vel_vz_) * vel_vz_);
    double d_v = vel_total + d_gain_;
    d_v = std::min(d_v, speed_cmd_);
    d_v = std::max(d_v, 2.0);
    float vx_cmd = 0, vy_cmd = 0, vz_cmd = 0;
    velocity_from_angles(d_v_angle_v_, d_v_angle_z_, d_v, vx_cmd, vy_cmd, vz_cmd);
    // ey 垂直补偿：目标偏上（ey<0）→ vz 减小上升，抵消前飞低头导致的相机下倾；限幅 ±3 m/s
    vz_cmd += std::clamp(static_cast<float>(k_ey_ * ey_), -3.0f, 3.0f);
    // 追击高度下限：接近地面时强制不再下降（NED，z 越大越低）
    if (local_z_ > -min_agl_m_)
    {
        vz_cmd = std::min(vz_cmd, -0.3f);
    }
    // 缓存速度供惯性续飞
    coast_vx_ = vx_cmd;
    coast_vy_ = vy_cmd;
    coast_vz_ = vz_cmd;
    coast_yaw_ = static_cast<float>(d_yaw_);
    target.velocity = {vx_cmd, vy_cmd, vz_cmd};
    target.yawspeed = static_cast<float>(d_yaw_);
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

void VisionPng::png_calculate()
{
    if (detect_w_ < 0)
    {
        return;  // 目标丢失，不更新
    }

    // 像素误差（相对光轴中心）：bbox 中心
    ex_ = (detect_x_ + detect_w_ / 2.0) - cx_;
    ey_ = (detect_y_ + detect_h_ / 2.0) - cy_;

    // 相机系 → 机体系 → NED
    const Eigen::Matrix3d r_c2b = camera_to_body(lens_pitch_rad_, image_roll_180_);
    const Eigen::Vector3d nt(ex_, ey_, focal_length_);
    const Eigen::Vector3d nt_ned = body_to_ned(roll_, pitch_, yaw_) * r_c2b * nt;

    // 检测节点 60Hz 重复发布最近状态：LOS 与上一帧完全相同则跳过，只处理新画面
    if (nt_ned == last_los_vec_)
    {
        return;
    }
    last_los_vec_ = nt_ned;

    los_angles(ex_, ey_, focal_length_, roll_, pitch_, yaw_, r_c2b, los_angle_v_, los_angle_z_);

    // PNG 初始化：用当前 LOS 方向作为初始期望速度方向，避免残余速度污染
    if (!png_initialized_)
    {
        d_v_angle_v_ = los_angle_v_;
        d_v_angle_z_ = los_angle_z_;
        last_los_angle_v_ = los_angle_v_;
        last_los_angle_z_ = los_angle_z_;
        last_v_angle_v_ = los_angle_v_;
        last_v_angle_z_ = los_angle_z_;
        png_initialized_ = true;
        RCLCPP_INFO(get_logger(), "PNG initialized: LOS v=%.3f z=%.3f", los_angle_v_, los_angle_z_);
        return;
    }

    double diff_los_v = los_angle_v_ - last_los_angle_v_;
    double diff_los_z = los_angle_z_ - last_los_angle_z_;
    // ±π 归一化
    diff_los_v = std::remainder(diff_los_v, 2.0 * M_PI);
    diff_los_z = std::remainder(diff_los_z, 2.0 * M_PI);

    // LOS 变化量超过阈值 0.02 rad 才做 PNG 更新（与参考工程一致）
    if (std::abs(diff_los_v) > 0.02 || std::abs(diff_los_z) > 0.02)
    {
        d_v_angle_v_ = kv_ * diff_los_v + last_v_angle_v_;
        d_v_angle_z_ = kz_ * diff_los_z + last_v_angle_z_;
        // 仰角限 ±45°，防止猛冲高空
        d_v_angle_v_ = std::clamp(d_v_angle_v_, -M_PI / 4.0, M_PI / 4.0);
        last_v_angle_v_ = d_v_angle_v_;
        last_v_angle_z_ = d_v_angle_z_;
        last_los_angle_v_ = los_angle_v_;
        last_los_angle_z_ = los_angle_z_;
    }

    // FOV 偏航 PD：机头对准目标，ex>0 目标在图像右侧 → 正偏航（NED 顺时针），限幅 ±1 rad/s
    d_yaw_ = k1_yaw_ * ex_ + k2_yaw_ * (ex_ - last_ex_);
    d_yaw_ = std::clamp(d_yaw_, -1.0, 1.0);
    last_ex_ = ex_;

    // 调试数据发布（仅记录与画图，acc_normal/vel_normal 暂不参与）
    const Eigen::Vector3d vel(vel_vx_, vel_vy_, vel_vz_);
    DataMsg data{};
    data.d_v_angle_v = static_cast<float>(d_v_angle_v_);
    data.d_v_angle_z = static_cast<float>(d_v_angle_z_);
    data.v_angle_v = static_cast<float>(std::atan2(vel(2), std::hypot(vel(0), vel(1))));
    data.v_angle_z = static_cast<float>(std::atan2(vel(0), vel(1)));
    data.los_angle_v = static_cast<float>(los_angle_v_);
    data.los_angle_z = static_cast<float>(los_angle_z_);
    data.diff_los_angle_v = static_cast<float>(los_angle_v_ - last_los_angle_v_);
    data.diff_los_angle_z = static_cast<float>(los_angle_z_ - last_los_angle_z_);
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
