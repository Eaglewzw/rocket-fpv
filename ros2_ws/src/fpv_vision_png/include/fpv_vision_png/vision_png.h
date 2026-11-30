#pragma once

#include <cmath>
#include <cstdint>
#include <Eigen/Core>
#include <fpv_msgs/msg/data_msg.hpp>
#include <fpv_msgs/msg/rect_msg.hpp>
#include <px4_msgs/msg/hover_thrust_estimate.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>

namespace fpv_vision_png
{
// 视觉 PNG 拦截状态机（对齐参考工程 uav_vision_png：自主起飞进入搜索）
enum class VpngState : uint8_t
{
    TAKE_OFF,    // 请求 Offboard 与解锁，爬升到待机高度
    SEARCHING,   // 悬停等待视觉检测到目标
    INTERCEPT,   // 视觉 PNG 导引拦截中
    TRACK_LOST,  // 目标长时间丢失，零速慢旋搜索
    DONE         // 命中目标，悬停
};

class VisionPng : public rclcpp::Node
{
public:
    // 纯函数：像素误差 + 姿态 + 相机安装 → NED LOS 仰角/方位角（atan2 结果天然在 ±π 内）
    static void los_angles(double ex, double ey, double focal, double roll, double pitch,
                           double yaw, const Eigen::Matrix3d &r_c2b,
                           double &v_angle, double &z_angle);
    // 纯函数：期望速度角（仰角/方位角）+ 速度大小 → NED 三轴速度
    static void velocity_from_angles(double v_angle, double z_angle, double speed,
                                     float &vx, float &vy, float &vz);
    // 纯函数：相机→机体旋转矩阵（θ 为镜头俯仰实测角，0° 对地、90° 正前）
    static Eigen::Matrix3d camera_to_body(double lens_pitch_rad, bool image_roll_180);

    VisionPng();

    // 检测回调主体（公开便于 gtest 直接调用）
    void on_detection(const fpv_msgs::msg::RectMsg &msg);
    // 位置回调主体：缓存速度/高度并按状态机推进（公开便于 gtest 直接调用）
    void on_position(const px4_msgs::msg::VehicleLocalPosition &msg);
    // 命中事件处理主体（/intercept/hit 回调复用，公开便于 gtest）
    void simulate_hit();
    // 跳过 TAKE_OFF 直接进入 SEARCHING（gtest 用；运行时由起飞完成触发）
    void start_searching();
    // 全部状态归零回到 TAKE_OFF，导引数学复位
    void reset();
    // 运行一轮状态机（gtest 用；运行时由 20ms 定时器驱动）
    void tick();

    VpngState state() const
    {
        return state_;
    }
    bool png_initialized() const
    {
        return png_initialized_;
    }
    const px4_msgs::msg::TrajectorySetpoint &last_target() const
    {
        return target_;
    }

private:
    void control_loop();
    void handle_takeoff();
    void handle_searching(px4_msgs::msg::TrajectorySetpoint &target);
    void handle_intercept(px4_msgs::msg::TrajectorySetpoint &target);
    void handle_track_lost(px4_msgs::msg::TrajectorySetpoint &target);
    void handle_done(px4_msgs::msg::TrajectorySetpoint &target);
    void publish_mode(bool position);
    void publish_setpoint(float vx, float vy, float vz, float yaw_rate);
    void publish_position_setpoint(float x, float y, float z);
    void publish_vehicle_command(uint16_t command, float param1 = 0.0f, float param2 = 0.0f);
    void png_calculate();
    void enter_searching();

    void camera_info_callback(const sensor_msgs::msg::CameraInfo &msg);
    void vehicle_attitude_callback(const px4_msgs::msg::VehicleAttitude &msg);
    void pitch_state_callback(const std_msgs::msg::Float64 &msg);
    void hover_thrust_callback(const px4_msgs::msg::HoverThrustEstimate &msg);
    void status_callback(const px4_msgs::msg::VehicleStatus &msg);
    void hit_callback(const std_msgs::msg::Bool &msg);

    // ---- 参数 ----
    double n_png_{4.0};      // 比例导引系数（与参考工程同名参数对齐，实际增益用 kv/kz）
    double kv_{4.0};         // 仰角 PNG 增益
    double kz_{4.0};         // 方位 PNG 增益
    double speed_cmd_{5.0};  // 期望拦截速度上限 m/s
    double d_gain_{1.0};     // 速度递增增益 m/s
    double k1_yaw_{0.0025};  // FOV 偏航比例增益 rad/s per px
    double k2_yaw_{0.001};   // FOV 偏航微分增益 rad/s per px/帧
    double k_ey_{0.0125};    // ey→vz 垂直补偿增益 m/s per px
    int coast_thresh_{120};  // 丢失帧数小于该值惯性续飞（合成图像检测稀疏，记忆窗口放宽）
    double acquire_v_angle_max_{0.6};  // 获取门控：LOS 仰角陡峭向下（>0.6 rad）的检测视为
    // 地面特征误检，直接忽略——真实目标与本机高度相近，
    // LOS 接近水平
    double min_agl_m_{0.5};            // 追击高度下限（米）：低于此高度强制不再下降
    double search_return_radius_{5.0}; // 丢失后离出生点超过该距离则自主返航搜索
    int lost_thresh_{300};   // 丢失帧数达到该值转 TRACK_LOST
    int image_width_{640};
    int image_height_{480};
    double focal_length_{172.27};
    bool image_roll_180_{false};  // 实机图像镜像 180° 时置 true（Cx、Cy 取反）
    double standby_altitude_{-2.5};  // NED 待机高度（负值表示海拔以上）
    double takeoff_delay_s_{8.0};    // 起飞延迟：等目标机先稳定飞行
    double search_advance_limit_{6.0};   // SEARCHING 向前推进的距离上限（米）
    double search_advance_speed_{1.5};   // SEARCHING 推进速度（m/s）

    // ---- 相机内参（camera_info 到达前用参数默认值）----
    double cx_{320.0};  // 光轴像素坐标
    double cy_{240.0};
    double lens_pitch_rad_{M_PI / 2};  // 镜头俯仰实测角，未收到 /fpv_camera/pitch_state_deg 前默认正前
    bool camera_info_ok_{};

    // ---- 自身状态 ----
    double local_x_{}, local_y_{};          // NED 水平位置（返航判定用）
    bool position_ok_{};                    // 已收到有效水平位置
    double roll_{}, pitch_{}, yaw_{};       // 机体姿态（fmu/out/vehicle_attitude 四元数换算）
    float vel_vx_{}, vel_vy_{}, vel_vz_{};  // NED 速度（位置节拍缓存，供 d_v 与调试）
    float local_z_{};                       // NED 高度（起飞判定用）

    // ---- 检测缓存 ----
    int detect_x_{}, detect_y_{}, detect_h_{};
    int detect_w_{-1};  // <0 = 目标丢失
    int lost_frames_{};

    // ---- PNG 导引状态 ----
    double los_angle_v_{}, los_angle_z_{};
    double last_los_angle_v_{}, last_los_angle_z_{};
    double d_v_angle_v_{}, d_v_angle_z_{};
    double last_v_angle_v_{}, last_v_angle_z_{};
    double ex_{}, ey_{};
    double d_yaw_{}, last_ex_{};
    float coast_vx_{}, coast_vy_{}, coast_vz_{}, coast_yaw_{};
    bool png_initialized_{};
    Eigen::Vector3d last_los_vec_{0.0, 0.0, 0.0};  // 上一帧 NED LOS 向量，用于重复帧检测
    uint64_t last_png_sample_{};

    // ---- 搜索推进状态 ----
    double search_h0_{};                  // 进入 SEARCHING 时的机头航向（NED rad）
    double search_entry_x_{}, search_entry_y_{};  // 进入 SEARCHING 时的水平位置
    std::chrono::steady_clock::time_point node_start_;

    // ---- 起飞与链路状态 ----
    float hover_thrust_{0.22f};
    bool hover_thrust_ok_{};
    int takeoff_ticks_{};
    uint64_t request_gate_{};

    VpngState state_{VpngState::TAKE_OFF};
    px4_msgs::msg::TrajectorySetpoint target_{};
    px4_msgs::msg::VehicleStatus status_{};

    // ---- ROS IO ----
    rclcpp::TimerBase::SharedPtr control_timer_;
    rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr mode_pub_;
    rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr trajectory_pub_;
    rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr command_pub_;
    rclcpp::Publisher<fpv_msgs::msg::DataMsg>::SharedPtr data_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pitch_cmd_pub_;
    rclcpp::Subscription<fpv_msgs::msg::RectMsg>::SharedPtr detect_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr attitude_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr position_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_sub_;
    rclcpp::Subscription<px4_msgs::msg::HoverThrustEstimate>::SharedPtr hover_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr pitch_state_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr hit_sub_;
};
}
