#include <gtest/gtest.h>
#include <cmath>
#include "fpv_keyboard_control/flight_keys.h"
#include "fpv_keyboard_control/flight_targets.h"

namespace fpv_keyboard_control
{
using px4_msgs::msg::VehicleLocalPosition;

TEST(FlightTargets, DirectionUsesHeadingAndLimitsDiagonalSpeed)
{
    FlightTargets targets(flight_profile("medium"));
    VehicleLocalPosition position{};
    position.heading = M_PI_2;
    targets.capture(position);
    auto command = targets.trajectory(pitch_forward, position, 0);
    EXPECT_NEAR(command.velocity[0], 0, 1e-5);
    EXPECT_NEAR(command.velocity[1], 10, 1e-5);
    command = targets.trajectory(pitch_forward | roll_right, position, 0);
    EXPECT_NEAR(std::hypot(command.velocity[0], command.velocity[1]), 10, 1e-5);
    EXPECT_LT(command.velocity[0], 0);
    EXPECT_TRUE(std::isnan(command.acceleration[0]));
}

TEST(FlightTargets, ReleaseCapturesAltitudeAndYaw)
{
    FlightTargets targets(flight_profile("medium"));
    VehicleLocalPosition position{};
    targets.capture(position);
    auto command = targets.trajectory(climb | yaw_right, position, 0.1f);
    EXPECT_FLOAT_EQ(command.velocity[2], -0.9f);
    EXPECT_TRUE(std::isnan(command.position[2]));
    position.z = -3;
    const auto hold = targets.trajectory(0, position, 0.1f);
    EXPECT_FLOAT_EQ(hold.position[2], -3);
    EXPECT_FLOAT_EQ(hold.yaw, command.yaw);
    EXPECT_TRUE(std::isnan(hold.velocity[2]));
    position.z = -2.8f;
    EXPECT_FLOAT_EQ(targets.trajectory(0, position, 0.1f).position[2], -3);
    EXPECT_FLOAT_EQ(targets.trajectory(descend, position, 0.1f).velocity[2], 0.9f);
}

TEST(FlightTargets, AcroCommandsBodyRatesAndCollective)
{
    FlightTargets targets(flight_profile("medium"));
    targets.set_throttle(0.25f);
    auto command = targets.rates(pitch_forward | roll_right | yaw_left | climb, 0.5f);
    EXPECT_NEAR(command.pitch, -M_PI, 1e-5);
    EXPECT_NEAR(command.roll, M_PI, 1e-5);
    EXPECT_LT(command.yaw, 0);
    EXPECT_FLOAT_EQ(command.thrust_body[2], -0.33f);
    command = targets.rates(0, 0.1f);
    EXPECT_FLOAT_EQ(command.thrust_body[2], -0.33f);
    EXPECT_FLOAT_EQ(command.roll, 0);
}

TEST(FlightTargets, SlowAndUnityUseTheirOwnDirectionTargets)
{
    VehicleLocalPosition position{};
    FlightTargets slow(flight_profile("slow")), unity(flight_profile("unity"));
    EXPECT_FLOAT_EQ(slow.trajectory(pitch_forward, position, 0).velocity[0], 1);
    auto command = unity.trajectory(pitch_forward, position, 0);
    EXPECT_NEAR(command.acceleration[0], 9.81 * std::tan(M_PI / 3), 1e-4);
    EXPECT_TRUE(std::isnan(command.velocity[0]));
    EXPECT_FLOAT_EQ(unity.trajectory(0, position, 0).acceleration[0], 0);
}
}
