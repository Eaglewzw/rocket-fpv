# RF-02 火箭外形四旋翼

RF-02 是一架火箭外形的 5 英寸 FPV 四旋翼。本仓库包含 REV L 的 SolidWorks 装配与工程图、Gazebo 仿真模型和 Unity 资产。

> **仅供仿真实验，不建议上实机。** 本仓库用于在虚拟环境中研究装配布局、相机俯仰和机体运动。推力与阻力等参数采用仿真假设，尚未经过实物台架标定。不推荐依据本仓库的图纸或参数制造、装机或试飞。

两套仿真沿用原装配的四个桨位和桨轴。机头的透明保护窗内有一个可调俯仰的镜头。

![Gazebo 雾白、蓝灰与橙色点缀的模型，左为斜侧视图，右为沿机头方向的俯视图](RF-02/Gazebo/外观预览.jpg)

## 打开工程

| 环境 | 入口 |
|---|---|
| SolidWorks 2025 | 打开[总装配](RF-02/CAD/RF-02.SLDASM)或[工程图](RF-02/CAD/RF-02-GA.SLDDRW)，保留同目录下的 `Parts` 文件夹。 |
| Gazebo Harmonic | Windows 安装 Pixi 后运行[预览启动器](RF-02/Gazebo/Open-Gazebo.cmd)。Linux 启动命令和相机控制见[仿真指南](RF-02/仿真使用.md)。 |
| Unity 2022.3 | 在 Built-in 3D 项目导入[资源包](RF-02/Unity/RF-02.unitypackage)，打开 `Assets/RF02/Bench.unity`。 |

## 设计资料

- [装配与选型](RF-02/装配与选型.md)和[内部装配图](RF-02/内部装配.png)。
- [镜头装配近照](RF-02/机头装配近照.png)和[俯仰端点画面](RF-02/相机俯仰行程.png)。
