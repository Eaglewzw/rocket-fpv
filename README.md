<h1 align="center">Rocket FPV</h1>

<p align="center"><strong>English</strong> · <a href="README.zh-CN.md">简体中文</a></p>

This repository provides assets for simulation experiments with Rocket FPV, a rocket-shaped 5-inch quadcopter. It includes the SolidWorks assembly and drawings, a Gazebo model, and Unity assets.

> **For simulation only.** The thrust and drag parameters have not been calibrated on a physical test rig. We do not recommend using these drawings or parameters to build or fly an aircraft.

<p align="center">
  <a href="RF-02/CAD/rocket-fpv.jpg"><img src="RF-02/CAD/rocket-fpv.jpg" alt="Studio rendering of the SolidWorks assembly on a display stand, with the camera facing forward behind the nose window" width="80%"></a>
</p>

Both simulation models use the rotor positions and axes from the CAD assembly. The camera tilts behind the nose window. With the body level, it looks straight down at 0° and straight ahead at 90°.

## Unity flight recording

<p align="center">
  <a href="RF-02/Unity/Media/stage-2-flight.mp4?raw=true"><img src="RF-02/Unity/Media/stage-2-preview.gif" alt="Unity third-person recording of forward pitch, crosswind drift, and the right rotor stopping on ground contact" width="80%"></a>
</p>

The aircraft pitches forward to 60° and reaches 30.32 m/s horizontally while climbing. In a separate hover test, a 10 m/s crosswind carries it 3.84 m sideways in 1.5 s. Slow motion shows the right rotor stopping on ground contact and spinning again after reset. [Download the full 24-second recording with telemetry (MP4)](RF-02/Unity/Media/stage-2-flight.mp4?raw=true).

## Open the project

| Platform | Getting started |
|---|---|
| SolidWorks 2025 | Open the [assembly](RF-02/CAD/RF-02.SLDASM) or the [drawing](RF-02/CAD/RF-02-GA.SLDDRW). Keep the `Parts` folder next to the assembly file. |
| Gazebo Harmonic | On Windows, install Pixi and run the [preview launcher](RF-02/Gazebo/Open-Gazebo.cmd). The [simulation guide (in Chinese)](RF-02/仿真使用.md) includes Linux commands and camera controls. |
| Unity 2022.3 | Import the [asset package](RF-02/Unity/RF-02.unitypackage) into a 3D project using the Built-in Render Pipeline, then open `Assets/RF02/Bench.unity`. |

## Design files

- [Assembly and component selection](RF-02/装配与选型.md)
