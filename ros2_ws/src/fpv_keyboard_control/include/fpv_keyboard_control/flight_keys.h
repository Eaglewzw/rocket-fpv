#pragma once

namespace fpv_keyboard_control
{
enum FlightKey
{
    arm = 1, mode = 1 << 1, hover = 1 << 4,
    climb = 1 << 5, descend = 1 << 6, roll_right = 1 << 7, roll_left = 1 << 8,
    pitch_forward = 1 << 9, pitch_back = 1 << 10, yaw_right = 1 << 11, yaw_left = 1 << 12
};
}
