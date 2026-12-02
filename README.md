<h1 align="center">Rocket FPV</h1>

<p align="center"><strong>English</strong> · <a href="README.zh-CN.md">简体中文</a></p>

This repository provides assets for simulation experiments with Rocket FPV, a rocket-shaped 5-inch quadcopter. It includes the SolidWorks assembly and drawings, a Gazebo model, and Unity assets.

> **For simulation only.** The thrust and drag parameters have not been calibrated on a physical test rig. We do not recommend using these drawings or parameters to build or fly an aircraft.

<p align="center">
  <a href="CAD/rocket-fpv.jpg"><img src="CAD/rocket-fpv.jpg" alt="Studio rendering of the SolidWorks assembly on a display stand, with the camera facing forward behind the nose window" width="80%"></a>
</p>

## Unity flight recording

<p align="center">
  <a href="Unity/Media/stage-2-flight.mp4?raw=true"><img src="Unity/Media/stage-2-preview.gif" alt="Unity third-person recording of forward pitch, crosswind drift, and the right rotor stopping on ground contact" width="80%"></a>
</p>

The aircraft pitches forward to 60° and reaches 30.32 m/s horizontally while climbing. In a separate hover test, a 10 m/s crosswind carries it 3.84 m sideways in 1.5 s. Slow motion shows the right rotor stopping on ground contact and spinning again after reset.

## ROS 2 interception simulation

Run from the repository root:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
source ros2_ws/install/setup.bash
python3 Gazebo/px4/run_intercept.py
```

Add `--guidance ground-truth` for standalone position-based PNG; add `--headless` to hide the Gazebo window.