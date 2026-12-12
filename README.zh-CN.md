<h1 align="center">火箭穿越机（Rocket FPV）</h1>

<p align="center"><a href="README.md">English</a> · <strong>简体中文</strong></p>

<p align="center">
  <a href="https://px4.io/"><img src="https://img.shields.io/badge/PX4-v1.16_SITL-blue.svg" alt="PX4"></a>
  <a href="https://docs.ros.org/en/humble/"><img src="https://img.shields.io/badge/ROS2-Humble-green.svg" alt="ROS 2"></a>
  <a href="https://gazebosim.org/"><img src="https://img.shields.io/badge/Gazebo-Harmonic-orange.svg" alt="Gazebo"></a>
  <a href="https://onnxruntime.ai/"><img src="https://img.shields.io/badge/ONNX_Runtime-CUDA-76B900.svg" alt="ONNX Runtime"></a>
</p>

火箭外形 5 英寸 FPV 四旋翼仿真实验平台，包含 SolidWorks 装配模型、Unity 飞行资产、Gazebo 气动模型与 ROS 2 + PX4 自主拦截仿真。

> **仅供仿真实验，不建议上实机。** 推力和阻力参数尚未经实物台架标定，不推荐依据这些图纸或参数制造、装机或试飞。

<p align="center">
  <a href="CAD/rocket-fpv.jpg"><img src="CAD/rocket-fpv.jpg" alt="火箭穿越机 SolidWorks 总装棚拍渲染" width="39.5%"></a>
  <a href="Unity/Media/stage-2-flight.mp4?raw=true"><img src="Unity/Media/stage-2-preview.gif" alt="Unity 第三人称实录，依次展示机身前倾、侧风漂移、右桨触地停转及复位" width="58.5%"></a>
</p>

---

## 视觉拦截演示

<p align="center">
  <a href="Gazebo/Media/vision-intercept.mp4?raw=true"><img src="Gazebo/Media/vision-intercept-preview.gif" alt="三视角同步拦截演示：机载 FPV 视觉检测、Gazebo 3D 第三人称视角、2D 俯视轨迹与相对距离曲线" width="80%"></a>
  <br>
  <i>三视角同步演示：机载 FPV（90 Hz YOLOv5）、Gazebo 3D 第三人称视角、2D 轨迹与相对距离收敛曲线，点击预览图查看完整 MP4。</i>
</p>

## 功能模块

| 模块 | 说明 | 功能包 |
| :--- | :--- | :--- |
| **目标检测** | 实时视觉目标检测 | `fpv_vision_detect` |
| **视觉制导** | 基于视觉的三维拦截制导 | `fpv_vision_png` |
| **位置制导** | 基于目标位置的三维拦截制导 | `fpv_png_guidance` |
| **相机桥接** | Gazebo 相机与云台 ROS 2 桥接 | `fpv_camera_control` |
| **靶机仿真** | 动态目标机运动仿真 | `fpv_target_sim` |
| **键盘控制** | Gazebo 手动飞行控制 | `fpv_keyboard_control` |

## 快速运行

需预先安装 ROS 2 Humble、Gazebo Harmonic、PX4 SITL（`~/PX4-Autopilot`）、`px4_msgs`（`~/ros2_ws`）、`MicroXRCEAgent` 和 ONNX Runtime。

```bash
# 编译
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
cd ros2_ws && colcon build --symlink-install && cd ..

# 运行视觉拦截仿真
source ros2_ws/install/local_setup.bash
python3 Gazebo/px4/run_intercept.py
```

加 `--guidance ground-truth` 切换为位置制导，加 `--headless` 可无窗口运行。

---

