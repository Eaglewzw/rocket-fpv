<h1 align="center">Rocket FPV</h1>

<p align="center"><strong>English</strong> · <a href="README.zh-CN.md">简体中文</a></p>

<p align="center">
  <a href="https://px4.io/"><img src="https://img.shields.io/badge/PX4-v1.16_SITL-blue.svg" alt="PX4"></a>
  <a href="https://docs.ros.org/en/humble/"><img src="https://img.shields.io/badge/ROS2-Humble-green.svg" alt="ROS 2"></a>
  <a href="https://gazebosim.org/"><img src="https://img.shields.io/badge/Gazebo-Harmonic-orange.svg" alt="Gazebo"></a>
  <a href="https://onnxruntime.ai/"><img src="https://img.shields.io/badge/ONNX_Runtime-CUDA-76B900.svg" alt="ONNX Runtime"></a>
</p>

Simulation platform for **Rocket FPV**, a rocket-shaped 5-inch quadcopter. Includes SolidWorks CAD assets, Unity flight assets, Gazebo aerodynamics, and a ROS 2 + PX4 autonomous high-speed interception stack.

> **For simulation only.** Thrust and drag parameters have not been calibrated on a physical test rig; do not use these drawings or parameters to build or fly a physical aircraft.

<p align="center">
  <a href="CAD/rocket-fpv.jpg"><img src="CAD/rocket-fpv.jpg" alt="Studio rendering of the SolidWorks assembly on a display stand" width="39.5%"></a>
  <a href="Unity/Media/stage-2-flight.mp4?raw=true"><img src="Unity/Media/stage-2-preview.gif" alt="Unity third-person recording of forward pitch, crosswind drift, and rotor stop on ground contact" width="58.5%"></a>
</p>

---

## Vision Interception Demo

<p align="center">
  <a href="Gazebo/Media/vision-intercept.mp4?raw=true"><img src="Gazebo/Media/vision-intercept-preview.gif" alt="Synchronized 3-view interception demo: FPV YOLO detection, Gazebo 3D third-person view, 2D trajectory, and relative distance" width="80%"></a>
  <br>
  <i>Synchronized 3-view demo: Interceptor FPV (90 Hz YOLOv5), Gazebo 3D view, 2D top-view trajectory, and relative distance. Click preview for the full MP4.</i>
</p>

## Modules

| Module | Description | Package |
| :--- | :--- | :--- |
| **Detection** | Real-time target drone detection | `fpv_vision_detect` |
| **Vision Guidance** | Camera-based 3D interception guidance | `fpv_vision_png` |
| **Position Guidance** | Ground-truth 3D interception guidance | `fpv_png_guidance` |
| **Camera Bridge** | Gazebo camera and gimbal ROS 2 bridge | `fpv_camera_control` |
| **Target Simulator** | Moving target drone simulation | `fpv_target_sim` |
| **Keyboard Control** | Manual flight control in Gazebo | `fpv_keyboard_control` |

## Quick Start

Requires ROS 2 Humble, Gazebo Harmonic, PX4 SITL (`~/PX4-Autopilot`), `px4_msgs` (`~/ros2_ws`), `MicroXRCEAgent`, and ONNX Runtime.

```bash
# Build
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
cd ros2_ws && colcon build --symlink-install && cd ..

# Run vision-guided interception
source ros2_ws/install/local_setup.bash
python3 Gazebo/px4/run_intercept.py
```

Add `--guidance ground-truth` for position-based guidance, or `--headless` to run without the Gazebo window.

---