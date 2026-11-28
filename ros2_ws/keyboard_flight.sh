#!/usr/bin/env bash
# Build the C++ overlay and start one interactive Rocket FPV SITL session.
set -e
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/humble/setup.bash
source "${PX4_ROS_WS:-$HOME/ros2_ws}/install/setup.bash"
cd "$workspace"
colcon build --symlink-install --packages-select fpv_keyboard_control
source install/local_setup.bash
exec /usr/bin/python3 "$workspace/../Gazebo/px4/run_hover.py" --keyboard "$@"
