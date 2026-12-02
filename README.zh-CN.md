<h1 align="center">火箭穿越机</h1>

<p align="center"><a href="README.md">English</a> · <strong>简体中文</strong></p>

本仓库提供火箭穿越机的仿真实验资产，包括 SolidWorks 装配与工程图、Gazebo 模型和 Unity 资产。机体是一架火箭外形的 5 英寸 FPV 四旋翼。

> **仅供仿真实验，不建议上实机。** 推力和阻力参数尚未经实物台架标定，不推荐依据这些图纸或参数制造、装机或试飞。

<p align="center">
  <a href="CAD/rocket-fpv.jpg"><img src="CAD/rocket-fpv.jpg" alt="火箭穿越机 SolidWorks 总装的棚拍渲染：机身近水平置于展台，镜头透过机头保护窗朝向正前方" width="80%"></a>
</p>

## ROS 2 拦截仿真

在仓库根目录运行：

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
source ros2_ws/install/setup.bash
python3 Gazebo/px4/run_intercept.py
```

加 `--guidance ground-truth` 测试位置输入的独立 PNG；加 `--headless` 可无窗口运行。

## Unity 飞行实录

<p align="center">
  <a href="Unity/Media/stage-2-flight.mp4?raw=true"><img src="Unity/Media/stage-2-preview.gif" alt="Unity 第三人称实录，依次展示机身前倾、侧风漂移、右桨触地停转及复位" width="80%"></a>
</p>

前倾 60° 爬升时，水平速度达到 30.32 m/s。单独的悬停测试中，10 m/s 侧风在 1.5 秒内将机体向右推移了 3.84 m。最后一段慢放可以看到右桨触地停转，复位后重新转动。
