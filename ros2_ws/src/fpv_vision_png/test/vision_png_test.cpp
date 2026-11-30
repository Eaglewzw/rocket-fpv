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
}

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

TEST(VisionPngStateMachine, DetectionDrivesTransitionsAndTargets)
{
    VisionPng png;
    png.start_searching();
    EXPECT_EQ(png.state(), VpngState::SEARCHING);
    EXPECT_FALSE(png.png_initialized());

    // SEARCHING：沿进入时机头方向（h0=0，NED 北向）以 1.5 m/s 向前推进搜索，
    // 高度保持待机值；机头保持前向让目标穿越视场
    png.on_position(make_position(-2.5, 50000));
    png.tick();
    EXPECT_FLOAT_EQ(png.last_target().velocity[0], 1.5f);
    EXPECT_FLOAT_EQ(png.last_target().velocity[1], 0);
    EXPECT_FLOAT_EQ(png.last_target().velocity[2], 0);
    EXPECT_FLOAT_EQ(png.last_target().yawspeed, 0);
    EXPECT_TRUE(std::isnan(png.last_target().position[2]));
    EXPECT_TRUE(std::isnan(png.last_target().yaw));

    // 有效检测帧 → INTERCEPT
    fpv_msgs::msg::RectMsg valid;
    valid.x = 300;
    valid.y = 200;
    valid.width = 80;
    valid.height = 60;
    png.on_detection(valid);
    EXPECT_EQ(png.state(), VpngState::INTERCEPT);

    // 首次 PNG 数学运行完成初始化（png_tick 由 tick 触发前的内部节拍门控驱动）
    png.on_position(make_position(-2.5, 100000));
    png.tick();
    EXPECT_TRUE(png.png_initialized());

    // 连续 300 帧丢失（lost_thresh 默认 300）→ TRACK_LOST：
    // 沿最后已知速度继续追击（60% 衰减），yawspeed 保持上一次的 FOV 偏航指令
    fpv_msgs::msg::RectMsg lost;
    lost.width = -1;
    for (int i = 0; i < 300; ++i)
    {
        png.on_detection(lost);
    }
    png.on_position(make_position(-2.5, 150000));
    png.tick();
    EXPECT_EQ(png.state(), VpngState::TRACK_LOST);
    // 追击延续：TRACK_LOST 沿最后 coast 速度的 60% 继续追击（此前 INTERCEPT
    // 以 2 m/s 沿初始 LOS 合成速度，方向由注入的固定检测框决定，数值确定）
    EXPECT_NEAR(png.last_target().velocity[0], 1.1900171f, 1e-4);
    EXPECT_NEAR(png.last_target().velocity[1], 0.13815722f, 1e-4);
    // 垂直分量被高度保持覆盖：本机已在待机高度，vz 收敛为 0（水平追击保留）
    EXPECT_NEAR(png.last_target().velocity[2], 0.0f, 1e-4);
    EXPECT_FLOAT_EQ(png.last_target().yawspeed, -0.2f);

    // 目标重现 → INTERCEPT 且 PNG 重新初始化
    png.on_detection(valid);
    EXPECT_EQ(png.state(), VpngState::INTERCEPT);
    EXPECT_FALSE(png.png_initialized());

    // 命中事件 → DONE 悬停
    png.simulate_hit();
    EXPECT_EQ(png.state(), VpngState::DONE);
    png.tick();
    EXPECT_FLOAT_EQ(png.last_target().velocity[0], 0);
    EXPECT_FLOAT_EQ(png.last_target().yawspeed, 0);

    // DONE 后检测帧不再改变状态
    png.on_detection(valid);
    EXPECT_EQ(png.state(), VpngState::DONE);
}

TEST(VisionPngStateMachine, ResetReturnsToTakeOffState)
{
    VisionPng png;
    fpv_msgs::msg::RectMsg valid;
    valid.x = 300;
    valid.y = 200;
    valid.width = 80;
    valid.height = 60;
    png.start_searching();
    png.on_detection(valid);
    EXPECT_EQ(png.state(), VpngState::INTERCEPT);
    png.reset();
    EXPECT_EQ(png.state(), VpngState::TAKE_OFF);
    EXPECT_FALSE(png.png_initialized());
    // 复位后重新走一遍状态机
    png.start_searching();
    png.on_detection(valid);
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
