#pragma once

#include <cmath>
#include <cstdint>
#include <deque>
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
    SEARCHING,   // 向前推进并等待视觉检测到目标
    INTERCEPT,   // 视觉 PNG 导引拦截中
    TRACK_LOST,  // 目标长时间丢失，减速追击并执行返航约束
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
    // 纯函数：相邻单位 LOS 向量与时间间隔 → NED 视线角速度
    static Eigen::Vector3d los_angular_rate(const Eigen::Vector3d &previous_los,
                                            const Eigen::Vector3d &current_los, double dt);
    // 纯函数：按给定角速度旋转单位方向，并限制角速度模长
    static Eigen::Vector3d rotate_direction(const Eigen::Vector3d &direction,
                                            const Eigen::Vector3d &rate, double dt,
                                            double max_rate);
    // 纯函数：限制单位方向相对 NED 水平面的俯仰角（Down 为正）
    static Eigen::Vector3d limit_elevation(const Eigen::Vector3d &direction,
                                           double max_elevation);

    explicit VisionPng(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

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
    void publish_mode(bool position, bool velocity = false, bool acceleration = false);
    void publish_setpoint(float vx, float vy, float vz, float yaw_rate);
    void publish_position_setpoint(float x, float y, float z);
    void publish_vehicle_command(uint16_t command, float param1 = 0.0f, float param2 = 0.0f);
    void png_calculate(uint64_t sample_time_us);
    void lookup_attitude(uint64_t stamp_ns, double &roll, double &pitch, double &yaw) const;
    void enter_searching();

    void camera_info_callback(const sensor_msgs::msg::CameraInfo &msg);
    void vehicle_attitude_callback(const px4_msgs::msg::VehicleAttitude &msg);
    void pitch_state_callback(const std_msgs::msg::Float64 &msg);
    void hover_thrust_callback(const px4_msgs::msg::HoverThrustEstimate &msg);
    void status_callback(const px4_msgs::msg::VehicleStatus &msg);
    void hit_callback(const std_msgs::msg::Bool &msg);

    // ---- 参数 ----
    double n_png_{4.2};             // 三维比例导引系数
    double los_filter_alpha_{0.25}; // LOS 角速度低通系数（适配 90Hz 视觉采样）
    double max_los_rate_{4.0};      // 参与滤波的 LOS 角速度上限 rad/s
    double max_direction_rate_{6.0};// 期望速度方向变化率上限 rad/s
    double speed_cmd_{32.0};        // 对准时期望拦截速度上限 m/s
    double d_gain_{32.0};           // 速度递增增益 m/s
    double k_fov_yaw_{3.5};         // FOV 角度误差偏航反馈增益 s^-1
    double slowdown_angle_{0.8};    // 开始明显减速对准的光轴误差 rad
    double camera_pitch_deg_{41.0}; // 高速前飞时的相机上仰角（度，0=机体系正前）
    double lead_gain_{10.0};        // 视线角速度前置速度增益 m
    double velocity_track_gain_{3.8}; // 导弹轴向加速前馈增益 s^-1
    double max_accel_{38.0};        // 导弹模式最大前馈加速度 m/s^2
    double lost_prediction_horizon_{0.45}; // 丢失后 LOS 外推的最大时长 s
    int coast_thresh_{45};          // 短丢失预测窗口，按检测发布计数
    double acquire_v_angle_max_{0.8};  // 获取门控：LOS 仰角陡峭向下的地面误检直接忽略
    double min_agl_m_{0.5};            // 追击高度下限（米）：低于此高度强制不再下降
    double search_return_radius_{5.0}; // 丢失后离出生点超过该距离则自主返航搜索
    int lost_thresh_{60};   // 丢失帧数达到该值转 TRACK_LOST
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
    float vel_vx_{}, vel_vy_{}, vel_vz_{};  // NED 速度（位置节拍缓存，供速度指令与调试）
    float local_z_{};                       // NED 高度（起飞判定用）

    struct AttitudeSample
    {
        uint64_t stamp_ns{};
        double roll{};
        double pitch{};
        double yaw{};
    };
    std::deque<AttitudeSample> attitude_history_;

    // ---- 检测缓存 ----
    int detect_x_{}, detect_y_{}, detect_h_{};
    int detect_w_{-1};  // <0 = 目标丢失
    int lost_frames_{};
    double lost_seconds_{};
    uint64_t last_detection_stamp_ns_{};
    uint64_t prev_png_detect_stamp_ns_{};
    bool new_detection_ready_{};
    double detect_roll_{}, detect_pitch_{}, detect_yaw_{};

    // ---- PNG 导引状态 ----
    double los_angle_v_{}, los_angle_z_{};  // 仅用于几何门控与调试输出
    double d_v_angle_v_{}, d_v_angle_z_{};  // 由期望单位方向换算，供调试输出
    double ex_{}, ey_{};
    double d_yaw_{};
    float coast_vx_{}, coast_vy_{}, coast_vz_{}, coast_yaw_{};
    bool png_initialized_{};
    Eigen::Vector3d desired_direction_{Eigen::Vector3d::UnitX()};
    Eigen::Vector3d last_valid_los_{Eigen::Vector3d::UnitX()};
    Eigen::Vector3d filtered_los_rate_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d last_los_vec_{0.0, 0.0, 0.0};  // 上一帧 NED LOS 向量，用于重复帧检测
    uint64_t last_png_sample_{};
    uint64_t last_los_sample_us_{};
    int pitch_warmup_ticks_{};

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
