#include <gtest/gtest.h>

#include <cmath>
#include "fpv_msgs/msg/rect_msg.hpp"
#include "fpv_vision_png/vision_png.h"

namespace fpv_vision_png
{
using px4_msgs::msg::VehicleLocalPosition;

namespace
{
VehicleLocalPosition make_position(double z, uint64_t stamp_sample)
{
    VehicleLocalPosition pos;
    pos.timestamp_sample = stamp_sample;
    pos.timestamp = stamp_sample * 1000;
    pos.xy_valid = true;
    pos.z_valid = true;
    pos.v_z_valid = true;
    pos.v_xy_valid = true;
    pos.z = z;
    return pos;
}

fpv_msgs::msg::RectMsg box_at_center(double ex, double ey)
{
    // 生成中心像素误差为 (ex, ey) 的检测框（640x480 画幅内）
    fpv_msgs::msg::RectMsg msg;
    msg.x = static_cast<int>(320 + ex - 40);
    msg.y = static_cast<int>(240 + ey - 30);
    msg.width = 80;
    msg.height = 60;
    return msg;
}

fpv_msgs::msg::RectMsg lost()
{
    fpv_msgs::msg::RectMsg msg;
    msg.width = -1;
    return msg;
}

// 测试默认条件（水平姿态、yaw=0、默认相机上仰 41°）下某像素误差对应的 NED LOS 单位向量
Eigen::Vector3d los_unit_for(double ex, double ey, double focal = 172.27, double camera_pitch_deg = 41.0)
{
    const Eigen::Matrix3d r_c2b = VisionPng::camera_to_body((90.0 + camera_pitch_deg) * M_PI / 180.0, false);
    Eigen::Vector3d ray = r_c2b * Eigen::Vector3d(ex, ey, focal);
    return ray.normalized();
}
}  // namespace

// 纯函数 los_angles 的两个约定常数：像素误差 ex=320px（640 宽图像的半宽）、焦距 focal=172.27px
TEST(VisionPngLosAngles, ForwardCameraMapsPixelErrorToAzimuth)
{
    // 镜头俯仰 90°（正前）的相机→机体旋转矩阵，应与参考工程常值 R_c2b 一致
    const Eigen::Matrix3d r_c2b = VisionPng::camera_to_body(M_PI / 2, false);
    Eigen::Matrix3d expected;
    expected << 0, 0, 1,
             1, 0, 0,
             0, 1, 0;
    EXPECT_TRUE(r_c2b.isApprox(expected, 1e-12));

    // 镜头上仰 40°（θ=130°）：光轴应指向机体前上方（FRD +X、-Z）
    const Eigen::Matrix3d r_uptilt = VisionPng::camera_to_body((90.0 + 40.0) * M_PI / 180.0, false);
    const Eigen::Vector3d optical_axis = r_uptilt * Eigen::Vector3d(0, 0, 1);
    EXPECT_NEAR(optical_axis.x(), std::cos(40.0 * M_PI / 180.0), 1e-12);
    EXPECT_NEAR(optical_axis.y(), 0.0, 1e-12);
    EXPECT_NEAR(optical_axis.z(), -std::sin(40.0 * M_PI / 180.0), 1e-12);

    // 机头指北（rpy 全 0）：目标在图像右半宽处 → 仰角 0，方位角 atan2(172.27, 320)
    double v_angle = 0, z_angle = 0;
    VisionPng::los_angles(320, 0, 172.27, 0, 0, 0, r_c2b, v_angle, z_angle);
    EXPECT_NEAR(v_angle, 0, 1e-6);
    EXPECT_NEAR(z_angle, std::atan2(172.27, 320), 1e-6);
}

TEST(VisionPngVelocity, SynthesizesNedSpeedFromAngles)
{
    float vx = 0, vy = 0, vz = 0;
    VisionPng::velocity_from_angles(0, 0, 5, vx, vy, vz);
    EXPECT_NEAR(vx, 0, 1e-5);
    EXPECT_NEAR(vy, 5, 1e-5);
    EXPECT_NEAR(vz, 0, 1e-5);
    VisionPng::velocity_from_angles(M_PI / 6, M_PI / 2, 4, vx, vy, vz);
    EXPECT_NEAR(vx, 4 * std::cos(M_PI / 6), 1e-5);
    EXPECT_NEAR(vy, 0, 1e-5);
    EXPECT_NEAR(vz, 2, 1e-5);
}

// ---- 新控制律的三个纯函数 ----

TEST(VisionPngLosRate, ZeroRotationAndDegenerateInputsGiveZero)
{
    const Eigen::Vector3d north(0, 1, 0);
    EXPECT_TRUE(VisionPng::los_angular_rate(north, north, 0.05).isZero());
    EXPECT_TRUE(VisionPng::los_angular_rate(north, north, 0.0).isZero());
    EXPECT_TRUE(VisionPng::los_angular_rate(Eigen::Vector3d::Zero(), north, 0.05).isZero());
    EXPECT_TRUE(VisionPng::los_angular_rate(north, Eigen::Vector3d::Zero(), 0.05).isZero());
    // dt<=0 无法定义角速度
    EXPECT_TRUE(VisionPng::los_angular_rate(north, Eigen::Vector3d(1, 0, 0), 0.0).isZero());
}

TEST(VisionPngLosRate, PureAzimuthRotationGivesYawAxisRate)
{
    // 东向 LOS 顺时针（俯视）转 0.2 rad：绕 NED Down(+Z) 轴，角速度沿 +Z，模长 0.2/dt
    const double dt = 0.05;
    const double phi = 0.2;
    const Eigen::Vector3d previous(0, 1, 0);                     // NED 东
    const Eigen::Vector3d current(-std::sin(phi), std::cos(phi), 0);  // 转向右（南）
    const Eigen::Vector3d rate = VisionPng::los_angular_rate(previous, current, dt);
    EXPECT_NEAR(rate.x(), 0, 1e-9);
    EXPECT_NEAR(rate.y(), 0, 1e-9);
    EXPECT_NEAR(rate.z(), phi / dt, 1e-6);
}

TEST(VisionPngLosRate, PureElevationRotationStaysVerticalPlane)
{
    // 北向 LOS 抬高 0.15 rad：角速度不得含偏航分量（Z=0），且垂直于两个 LOS
    const double dt = 0.05;
    const double eps = 0.15;
    const Eigen::Vector3d previous(0, 1, 0);
    const Eigen::Vector3d current(0, std::cos(eps), -std::sin(eps));
    const Eigen::Vector3d rate = VisionPng::los_angular_rate(previous, current, dt);
    EXPECT_NEAR(rate.z(), 0, 1e-9);
    EXPECT_NEAR(rate.norm(), eps / dt, 1e-6);
    EXPECT_NEAR(rate.dot(previous), 0, 1e-9);
    EXPECT_NEAR(rate.dot(current), 0, 1e-9);
}

TEST(VisionPngLosRate, HalvedDtDoublesRate)
{
    const Eigen::Vector3d previous(0, 1, 0);
    const Eigen::Vector3d current(std::sin(0.1), std::cos(0.1), 0);
    const Eigen::Vector3d fast = VisionPng::los_angular_rate(previous, current, 0.05);
    const Eigen::Vector3d slow = VisionPng::los_angular_rate(previous, current, 0.10);
    EXPECT_NEAR(fast.norm(), 2.0 * slow.norm(), 1e-6);
    EXPECT_TRUE(fast.normalized().isApprox(slow.normalized(), 1e-9));
}

TEST(VisionPngRotate, ZeroRateAndNormalization)
{
    const Eigen::Vector3d dir(3.0, 4.0, 0.0);  // 非单位
    const Eigen::Vector3d out = VisionPng::rotate_direction(dir, Eigen::Vector3d::Zero(), 0.1, 2.0);
    EXPECT_NEAR(out.norm(), 1.0, 1e-12);
    EXPECT_TRUE(out.isApprox(dir.normalized(), 1e-12));
    EXPECT_TRUE(VisionPng::rotate_direction(Eigen::Vector3d::Zero(),
                                            Eigen::Vector3d(0, 0, 1), 0.1, 2.0)
                .isApprox(Eigen::Vector3d::UnitX()));
}

TEST(VisionPngRotate, RateClampedToMaxRate)
{
    // 超大角速度被限幅：旋转角恰好等于 max_rate * dt
    const Eigen::Vector3d dir(0, 1, 0);
    const Eigen::Vector3d huge_rate(0, 0, 100.0);
    const double dt = 0.05;
    const double max_rate = 2.0;
    const Eigen::Vector3d out = VisionPng::rotate_direction(dir, huge_rate, dt, max_rate);
    const double angle = std::acos(std::clamp(dir.dot(out), -1.0, 1.0));
    EXPECT_NEAR(angle, max_rate * dt, 1e-9);
    EXPECT_NEAR(out.norm(), 1.0, 1e-12);
    // 小角速度不受限幅影响
    const Eigen::Vector3d small_rate(0, 0, 0.5);
    const Eigen::Vector3d free = VisionPng::rotate_direction(dir, small_rate, dt, max_rate);
    const double free_angle = std::acos(std::clamp(dir.dot(free), -1.0, 1.0));
    EXPECT_NEAR(free_angle, 0.5 * dt, 1e-9);
}

TEST(VisionPngElevation, ClampsSteepDownAndUpToLimit)
{
    const double limit = M_PI / 4.0;
    const double sin_limit = std::sin(limit);
    // 陡峭向下
    const Eigen::Vector3d steep_down = VisionPng::limit_elevation(
                                           Eigen::Vector3d(0.1, 0.1, 0.99).normalized(), limit);
    EXPECT_NEAR(steep_down.norm(), 1.0, 1e-12);
    EXPECT_NEAR(steep_down.z(), sin_limit, 1e-12);
    // 陡峭向上（Down 为负）
    const Eigen::Vector3d steep_up = VisionPng::limit_elevation(
                                         Eigen::Vector3d(0.0, 0.1, -0.99).normalized(), limit);
    EXPECT_NEAR(steep_up.z(), -sin_limit, 1e-12);
    // 平缓方向不改动（输出恒归一化）
    const Eigen::Vector3d shallow(0.0, 1.0, 0.1);
    EXPECT_TRUE(VisionPng::limit_elevation(shallow, limit).isApprox(shallow.normalized(), 1e-12));
}

// ---- 状态机与物理性质 ----

TEST(VisionPngStateMachine, InitialAcquisitionFliesDirectlyAlongLos)
{
    VisionPng png;
    png.start_searching();
    png.on_position(make_position(-2.5, 50000));
    png.tick();
    // SEARCHING：原地待命（前推速度默认 0），高度保持待机值
    EXPECT_FLOAT_EQ(png.last_target().velocity[0], 0.0f);
    EXPECT_FLOAT_EQ(png.last_target().velocity[1], 0);
    EXPECT_FLOAT_EQ(png.last_target().velocity[2], 0);

    // 有效检测 → INTERCEPT
    png.on_detection(box_at_center(20, -10));
    EXPECT_EQ(png.state(), VpngState::INTERCEPT);

    // 首个 20Hz 节拍完成 PNG 初始化
    png.on_position(make_position(-2.5, 100000));
    png.tick();
    EXPECT_TRUE(png.png_initialized());

    // 物理性质一：捕获初期期望速度方向 = 初始 LOS 方向（直接追踪）
    const Eigen::Vector3d los = los_unit_for(20, -10);
    const Eigen::Vector3d cmd(png.last_target().velocity[0], png.last_target().velocity[1],
                              png.last_target().velocity[2]);
    ASSERT_GT(cmd.norm(), 0.5);
    EXPECT_GT(cmd.normalized().dot(los), 0.999);
    // 物理性质二：速度在 [最低速, speed_cmd] 区间，且产生正向加速前馈
    EXPECT_GE(cmd.norm(), 1.9);
    EXPECT_LE(cmd.norm(), 32.0 + 1e-3);
    const Eigen::Vector3d acc(png.last_target().acceleration[0], png.last_target().acceleration[1],
                              png.last_target().acceleration[2]);
    EXPECT_TRUE(acc.allFinite());
    EXPECT_GT(acc.norm(), 1.0);
    // 物理性质三：偏航限幅 ±2.5 rad/s，小偏轴误差给出正右偏航
    EXPECT_LE(std::abs(png.last_target().yawspeed), 2.5);
    EXPECT_GT(png.last_target().yawspeed, 0.0);  // 目标在图像右侧 → 右偏航为正
}

TEST(VisionPngStateMachine, StaticLosDoesNotDrift)
{
    VisionPng png;
    png.start_searching();
    png.on_detection(box_at_center(20, -10));
    png.on_position(make_position(-2.5, 100000));
    png.tick();
    const Eigen::Vector3d first(png.last_target().velocity[0], png.last_target().velocity[1],
                                png.last_target().velocity[2]);

    // 检测框不动（LOS 静止）：若干秒内期望方向保持不变
    for (int i = 0; i < 20; ++i)
    {
        png.on_detection(box_at_center(20, -10));
        png.on_position(make_position(-2.5, 150000 + 50000 * i));
        png.tick();
    }
    const Eigen::Vector3d last(png.last_target().velocity[0], png.last_target().velocity[1],
                               png.last_target().velocity[2]);
    EXPECT_GT(first.normalized().dot(last.normalized()), 0.999);
}

TEST(VisionPngStateMachine, RepeatedFrameStampIgnoresStalePixelUpdates)
{
    VisionPng png;
    png.start_searching();

    fpv_msgs::msg::RectMsg frame1 = box_at_center(20, -10);
    frame1.header.stamp.sec = 10;
    frame1.header.stamp.nanosec = 100000000;
    png.on_detection(frame1);
    png.on_position(make_position(-2.5, 100000));
    png.tick();
    const Eigen::Vector3d first(png.last_target().velocity[0], png.last_target().velocity[1],
                                png.last_target().velocity[2]);

    for (int i = 0; i < 10; ++i)
    {
        png.on_detection(frame1);
        png.on_position(make_position(-2.5, 150000 + 50000 * i));
        png.tick();
    }
    const Eigen::Vector3d after(png.last_target().velocity[0], png.last_target().velocity[1],
                                png.last_target().velocity[2]);
    EXPECT_TRUE(first.normalized().isApprox(after.normalized(), 1e-6));
}

TEST(VisionPngStateMachine, ShortLossPredictsAndDecaysSpeed)
{
    VisionPng png;
    png.start_searching();
    // 先制造 LOS 旋转：目标在图像上向右移动
    png.on_detection(box_at_center(20, -10));
    png.on_position(make_position(-2.5, 100000));
    for (int i = 1; i <= 6; ++i)
    {
        png.on_detection(box_at_center(20 + 30 * i, -10));
        png.on_position(make_position(-2.5, 100000 + 50000 * i));
    }
    png.tick();
    const Eigen::Vector3d tracking_cmd(png.last_target().velocity[0],
                                       png.last_target().velocity[1],
                                       png.last_target().velocity[2]);
    const double tracking_speed = tracking_cmd.norm();
    ASSERT_GT(tracking_speed, 0.5);

    // 短丢失（约 0.5s / 30 帧）：仍在 INTERCEPT，速度衰减但不清零
    for (int i = 0; i < 30; ++i)
    {
        png.on_detection(lost());
    }
    png.on_position(make_position(-2.5, 500000));
    png.tick();
    EXPECT_EQ(png.state(), VpngState::INTERCEPT);
    const Eigen::Vector3d coast_cmd(png.last_target().velocity[0],
                                    png.last_target().velocity[1],
                                    png.last_target().velocity[2]);
    EXPECT_GT(coast_cmd.norm(), 0.1);
    EXPECT_LT(coast_cmd.norm(), tracking_speed + 1e-6);
}

TEST(VisionPngStateMachine, LongLostEntersTrackLostThenReacquireResets)
{
    VisionPng png;
    png.start_searching();
    png.on_detection(box_at_center(20, -10));
    png.on_position(make_position(-2.5, 100000));
    png.tick();

    // 连续 60 帧丢失（lost_thresh 默认 60）→ TRACK_LOST：减速追击而非悬停
    for (int i = 0; i < 60; ++i)
    {
        png.on_detection(lost());
    }
    png.on_position(make_position(-2.5, 200000));
    png.tick();
    EXPECT_EQ(png.state(), VpngState::TRACK_LOST);
    const Eigen::Vector3d chase(png.last_target().velocity[0], png.last_target().velocity[1],
                                png.last_target().velocity[2]);
    EXPECT_GT(chase.norm(), 0.05);   // 沿最后速度方向减速续飞
    EXPECT_LT(chase.norm(), 25.0);
    // 高度保护：本机已在待机高度，垂直分量收敛为 0（水平追击保留）
    EXPECT_NEAR(png.last_target().velocity[2], 0.0, 1e-4);

    // 目标重现 → INTERCEPT 且导引重新初始化，指向新 LOS 而非旧方向
    png.on_detection(box_at_center(-60, 0));
    EXPECT_EQ(png.state(), VpngState::INTERCEPT);
    EXPECT_FALSE(png.png_initialized());
    png.on_position(make_position(-2.5, 300000));
    png.tick();
    EXPECT_TRUE(png.png_initialized());
    const Eigen::Vector3d new_los = los_unit_for(-60, 0);
    const Eigen::Vector3d cmd(png.last_target().velocity[0], png.last_target().velocity[1],
                              png.last_target().velocity[2]);
    EXPECT_GT(cmd.normalized().dot(new_los), 0.999);
}

TEST(VisionPngStateMachine, SteepLosKeepsElevationWithin45Degrees)
{
    VisionPng png;
    png.start_searching();
    // 先用平缓框完成捕获（门控只作用于 SEARCHING/TRACK_LOST）
    png.on_detection(box_at_center(20, -10));
    png.on_position(make_position(-2.5, 100000));
    png.tick();

    // INTERCEPT 中检测框移到画面顶部（LOS 陡峭向上）：垂直分量被限制在 ±sin45°
    png.on_detection(box_at_center(20, -230));
    png.on_position(make_position(-2.5, 150000));
    png.tick();
    const Eigen::Vector3d cmd(png.last_target().velocity[0], png.last_target().velocity[1],
                              png.last_target().velocity[2]);
    ASSERT_GT(cmd.norm(), 0.5);
    EXPECT_LE(std::abs(cmd.z()) / cmd.norm(), std::sin(M_PI / 4.0) + 1e-6);
}

TEST(VisionPngStateMachine, SpeedSchedulesDownWhenTargetFarOffAxis)
{
    // 目标贴近光轴：速度上限接近 speed_cmd（预置 4 m/s 速度越过最低速下限）
    auto cruising = [](double z, uint64_t stamp)
    {
        VehicleLocalPosition pos = make_position(z, stamp);
        pos.vx = 4.0;  // NED 北向 4 m/s
        pos.v_xy_valid = true;
        return pos;
    };
    VisionPng aligned;
    aligned.start_searching();
    aligned.on_detection(box_at_center(10, 0));
    aligned.on_position(cruising(-2.5, 100000));
    aligned.tick();
    const Eigen::Vector3d cmd_aligned(aligned.last_target().velocity[0],
                                      aligned.last_target().velocity[1],
                                      aligned.last_target().velocity[2]);

    // 目标大幅偏离光轴：对准优先，速度被压到接近最低速
    VisionPng off_axis;
    off_axis.start_searching();
    off_axis.on_detection(box_at_center(300, 0));
    off_axis.on_position(cruising(-2.5, 100000));
    off_axis.tick();
    const Eigen::Vector3d cmd_off(off_axis.last_target().velocity[0],
                                  off_axis.last_target().velocity[1],
                                  off_axis.last_target().velocity[2]);
    EXPECT_GT(cmd_aligned.norm(), cmd_off.norm() + 0.5);
    EXPECT_LE(cmd_off.norm(), 3.1);  // 不低于最低速 3 m/s
}

TEST(VisionPngStateMachine, SearchGateRejectsSteepDownDetection)
{
    VisionPng png(rclcpp::NodeOptions().append_parameter_override("camera_pitch_deg", 0.0));
    png.start_searching();
    png.on_position(make_position(-2.5, 50000));
    // 水平前视时画面底部的陡峭向下检测（LOS 仰角 ~0.9 rad > 门控 0.8）视为地面误检
    png.on_detection(box_at_center(0, 230));
    EXPECT_EQ(png.state(), VpngState::SEARCHING);
    // 门控不计为有效捕获：随后水平框仍能正常进入 INTERCEPT
    png.on_detection(box_at_center(20, -10));
    EXPECT_EQ(png.state(), VpngState::INTERCEPT);
}

TEST(VisionPngStateMachine, HitHoldsAndStaysDone)
{
    VisionPng png;
    png.start_searching();
    png.on_detection(box_at_center(20, -10));
    png.on_position(make_position(-2.5, 100000));
    png.tick();

    png.simulate_hit();
    EXPECT_EQ(png.state(), VpngState::DONE);
    png.tick();
    EXPECT_FLOAT_EQ(png.last_target().velocity[0], 0);
    EXPECT_FLOAT_EQ(png.last_target().velocity[1], 0);
    EXPECT_FLOAT_EQ(png.last_target().yawspeed, 0);

    // DONE 后检测帧不再改变状态
    png.on_detection(box_at_center(20, -10));
    EXPECT_EQ(png.state(), VpngState::DONE);
}

TEST(VisionPngStateMachine, ResetReturnsToTakeOffState)
{
    VisionPng png;
    png.start_searching();
    png.on_detection(box_at_center(20, -10));
    EXPECT_EQ(png.state(), VpngState::INTERCEPT);
    png.reset();
    EXPECT_EQ(png.state(), VpngState::TAKE_OFF);
    EXPECT_FALSE(png.png_initialized());
    // 复位后重新走一遍状态机
    png.start_searching();
    png.on_detection(box_at_center(20, -10));
    EXPECT_EQ(png.state(), VpngState::INTERCEPT);
}
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    ::testing::InitGoogleTest(&argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
