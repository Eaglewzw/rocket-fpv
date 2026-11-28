# 火箭穿越机 / Rocket FPV

一架火箭外形的 5 英寸 FPV 四旋翼。仓库包含 SolidWorks 装配与工程图、Gazebo 仿真模型和 Unity 资产。

A rocket-shaped 5-inch FPV quadcopter, with a SolidWorks assembly and drawings, a Gazebo model and Unity assets.

> **仅供仿真实验，不建议上实机。** 推力和阻力参数尚未经实物台架标定，不推荐依据这些图纸或参数制造、装机或试飞。
>
> **For simulation only. Real-world use is not recommended.** Thrust and drag parameters have not been calibrated on a physical test rig. We do not recommend using these drawings or parameters to build or fly an aircraft.

![SolidWorks 整机装配与内部布局 / SolidWorks assembly and internal layout](RF-02/CAD/assembly-views.jpg)

两套仿真均沿用 CAD 装配的桨位和桨轴。机头镜窗内的相机可调俯仰。机身水平时，0° 对地，90° 朝前。

Both simulation models use the rotor positions and axes from the CAD assembly. The camera tilts behind the nose window. With the body level, it looks straight down at 0° and straight ahead at 90°.

## 打开工程 / Open the project

| 环境 / Platform | 中文 | English |
|---|---|---|
| SolidWorks 2025 | 打开[总装配](RF-02/CAD/RF-02.SLDASM)或[工程图](RF-02/CAD/RF-02-GA.SLDDRW)。`Parts` 文件夹须与总装配放在同一目录。 | Open the [assembly](RF-02/CAD/RF-02.SLDASM) or [drawing](RF-02/CAD/RF-02-GA.SLDDRW). Keep the `Parts` folder next to the assembly file. |
| Gazebo Harmonic | Windows 安装 Pixi 后运行[预览启动器](RF-02/Gazebo/Open-Gazebo.cmd)。Linux 命令和相机控制见[仿真指南](RF-02/仿真使用.md)。 | On Windows, install Pixi and run the [preview launcher](RF-02/Gazebo/Open-Gazebo.cmd). The [simulation guide (Chinese)](RF-02/仿真使用.md) includes Linux commands and camera controls. |
| Unity 2022.3 | 在使用内置渲染管线的 3D 项目中导入[资源包](RF-02/Unity/RF-02.unitypackage)，然后打开 `Assets/RF02/Bench.unity`。 | Import the [asset package](RF-02/Unity/RF-02.unitypackage) into a 3D project using the Built-in Render Pipeline, then open `Assets/RF02/Bench.unity`. |

## 设计资料 / Design files

- [装配与选型 / Assembly and component selection](RF-02/装配与选型.md)
- [内部装配 / Internal layout](RF-02/内部装配.png)
- [机头镜窗细节 / Nose window detail](RF-02/机头装配近照.png)
- [俯仰端点画面 / Camera views at the tilt limits](RF-02/相机俯仰行程.png)
