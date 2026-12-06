#include <gtest/gtest.h>

#include <cmath>
#include "fpv_png_guidance/png_guidance.hpp"

namespace fpv_png_guidance
{

TEST(PngGuidance, StationaryTargetProducesClosingVelocity)
{
    PngGuidance guidance;
    const auto first = guidance.Update(Eigen::Vector3d::Zero(),
                                       Eigen::Vector3d(20, 0, -10),
                                       Eigen::Vector3d::Zero(), 0.0);
    ASSERT_TRUE(first.valid);
    EXPECT_NEAR(first.range_m, std::sqrt(500.0), 1e-9);
    EXPECT_GT(first.velocity_ned.x(), 0.0);
    EXPECT_LT(first.velocity_ned.z(), 0.0);
    EXPECT_NEAR(first.velocity_ned.norm(), 32.0, 1e-9);
    EXPECT_GT(first.acceleration_ned.x(), 0.0);
    EXPECT_LT(first.acceleration_ned.z(), 0.0);

    const auto second = guidance.Update(Eigen::Vector3d::Zero(),
                                        Eigen::Vector3d(20, 0, -10),
                                        first.velocity_ned, 0.05);
    EXPECT_NEAR(second.los_rate_rad_s, 0.0, 1e-9);
    EXPECT_GT(second.velocity_ned.x(), 0.0);
    EXPECT_LT(second.velocity_ned.z(), 0.0);
}

TEST(PngGuidance, CrossingTargetProducesLeadInCorrectDirection)
{
    PngGuidance guidance;
    guidance.Update(Eigen::Vector3d::Zero(), Eigen::Vector3d(20, 0, 0),
                    Eigen::Vector3d::Zero(), 0.0);
    const auto output = guidance.Update(Eigen::Vector3d::Zero(),
                                        Eigen::Vector3d(20, 1, 0),
                                        Eigen::Vector3d(3, 0, 0), 0.05);
    ASSERT_TRUE(output.valid);
    EXPECT_GT(output.los_rate_rad_s, 0.0);
    EXPECT_GT(output.velocity_ned.y(), 0.0);
    EXPECT_GT(output.velocity_ned.x(), 0.0);
    EXPECT_GT(output.acceleration_ned.y(), 0.0);
}

TEST(PngGuidance, ElevationAndSpeedAreLimited)
{
    PngGuidance guidance;
    const auto output = guidance.Update(Eigen::Vector3d::Zero(),
                                        Eigen::Vector3d(0, 0, -100),
                                        Eigen::Vector3d(20, 0, 0), 0.0);
    ASSERT_TRUE(output.valid);
    EXPECT_LE(output.velocity_ned.norm(), 32.0 + 1e-9);
    EXPECT_NEAR(output.velocity_ned.z() / output.velocity_ned.norm(),
                -std::sin(M_PI / 4.0), 1e-9);
}

TEST(PngGuidance, LongGapReinitializesToCurrentLos)
{
    PngGuidance guidance;
    guidance.Update(Eigen::Vector3d::Zero(), Eigen::Vector3d(20, 0, 0),
                    Eigen::Vector3d::Zero(), 0.0);
    guidance.Update(Eigen::Vector3d::Zero(), Eigen::Vector3d(20, 1, 0),
                    Eigen::Vector3d(3, 0, 0), 0.05);
    const auto output = guidance.Update(Eigen::Vector3d::Zero(),
                                        Eigen::Vector3d(0, 20, 0),
                                        Eigen::Vector3d::Zero(), 1.0);
    ASSERT_TRUE(output.valid);
    EXPECT_NEAR(output.velocity_ned.x(), 0.0, 1e-9);
    EXPECT_GT(output.velocity_ned.y(), 0.0);
}

TEST(PngGuidance, TerminalRangeMaintainsMissileRammingSpeed)
{
    PngGuidance guidance;
    const auto output = guidance.Update(Eigen::Vector3d::Zero(),
                                        Eigen::Vector3d(1, 0, 0),
                                        Eigen::Vector3d(25, 0, 0), 0.0);
    ASSERT_TRUE(output.valid);
    EXPECT_GE(output.velocity_ned.norm(), 30.0);
    EXPECT_GT(output.acceleration_ned.x(), 0.0);
}

TEST(PngGuidance, CoincidentVehiclesProduceNoCommand)
{
    PngGuidance guidance;
    const auto output = guidance.Update(Eigen::Vector3d::Zero(),
                                        Eigen::Vector3d::Zero(),
                                        Eigen::Vector3d::Zero(), 0.05);
    EXPECT_FALSE(output.valid);
    EXPECT_TRUE(output.velocity_ned.isZero());
}

TEST(PngGuidanceMath, AngularRateAndRotationFollowRightHandRule)
{
    const Eigen::Vector3d north(1, 0, 0);
    const double angle = 0.1;
    const Eigen::Vector3d rotated(std::cos(angle), std::sin(angle), 0);
    const auto rate = PngGuidance::LosAngularRate(north, rotated, 0.05);
    EXPECT_NEAR(rate.x(), 0.0, 1e-12);
    EXPECT_NEAR(rate.y(), 0.0, 1e-12);
    EXPECT_NEAR(rate.z(), angle / 0.05, 1e-9);

    const auto limited = PngGuidance::RotateDirection(north, Eigen::Vector3d(0, 0, 100),
                         0.05, 2.0);
    EXPECT_NEAR(limited.y(), std::sin(0.1), 1e-9);
    EXPECT_NEAR(limited.norm(), 1.0, 1e-12);
}

}  // namespace fpv_png_guidance
