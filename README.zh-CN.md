<h1 align="center">火箭穿越机</h1>

<p align="center"><a href="README.md">English</a> · <strong>简体中文</strong></p>

本仓库提供火箭穿越机的仿真实验资产，包括 SolidWorks 装配与工程图、Gazebo 模型和 Unity 资产。机体是一架火箭外形的 5 英寸 FPV 四旋翼。

> **仅供仿真实验，不建议上实机。** 推力和阻力参数尚未经实物台架标定，不推荐依据这些图纸或参数制造、装机或试飞。

<p align="center">
  <a href="RF-02/CAD/rocket-fpv.jpg"><img src="RF-02/CAD/rocket-fpv.jpg" alt="火箭穿越机 SolidWorks 总装的棚拍渲染：机身近水平置于展台，镜头透过机头保护窗朝向正前方" width="80%"></a>
</p>

两套仿真均沿用 CAD 装配的桨位和桨轴。机头镜窗内的相机可调俯仰。机身水平时，0° 垂直对地，90° 朝向正前方。

## 打开工程

| 环境 | 使用方法 |
|---|---|
| SolidWorks 2025 | 打开[总装配](RF-02/CAD/RF-02.SLDASM)或[工程图](RF-02/CAD/RF-02-GA.SLDDRW)。把 `Parts` 文件夹与总装配放在同一目录。 |
| Gazebo Harmonic | Windows 下安装 Pixi 后运行[预览启动器](RF-02/Gazebo/Open-Gazebo.cmd)。Linux 启动命令和相机控制见[仿真指南](RF-02/仿真使用.md)。 |
| Unity 2022.3 | 在使用内置渲染管线的 3D 项目中导入[资源包](RF-02/Unity/RF-02.unitypackage)，然后打开 `Assets/RF02/Bench.unity`。 |

## 设计资料

- [装配与选型](RF-02/装配与选型.md)
