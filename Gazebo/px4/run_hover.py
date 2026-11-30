"""Launch an isolated Rocket FPV integration test using the local PX4 v1.16 SITL build."""
import argparse
from contextlib import ExitStack
import fcntl
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
GAZEBO = HERE.parent


def make_world(px4, dest, dynamics_plugin):
    # Compose the free-body bench and Rocket FPV at run time to follow CAD/model revisions.
    tree = ET.parse(GAZEBO / "worlds/bench.sdf")
    world = tree.find("world")
    world.set("name", "flight_bench")
    include = world.find("include")
    model = ET.parse(GAZEBO / "models/rocket_fpv/model.sdf").find("model")
    model.insert(0, include.find("pose"))
    world.remove(include)
    world.append(model)
    body = model.find("link[@name='body']")
    body.set("name", "base_link")
    for parent in model.findall("joint/parent"):
        if parent.text == "body":
            parent.text = "base_link"

    gz_assets = px4 / "Tools/simulation/gz"
    stock = ET.parse(gz_assets / "models/x500_base/model.sdf")
    for name in ("imu_sensor", "air_pressure_sensor", "magnetometer_sensor", "navsat_sensor"):
        sensor = stock.find(f".//link[@name='base_link']/sensor[@name='{name}']")
        sensor.insert(0, ET.fromstring(ET.tostring(body.find("sensor[@name='imu']/pose"))))
        body.append(sensor)
    for library, system in (("air-pressure", "AirPressure"), ("magnetometer", "Magnetometer"),
                            ("navsat", "NavSat")):
        ET.SubElement(world, "plugin", filename=f"gz-sim-{library}-system",
                      name=f"gz::sim::systems::{system}")
    defaults = ET.parse(gz_assets / "worlds/default.sdf").find("world")
    for tag in ("spherical_coordinates", "magnetic_field", "atmosphere"):
        world.append(defaults.find(tag))
    ET.SubElement(world, "gravity").text = "0 0 -9.81"
    # The bench applies the Unity air loads to the rigid body. Gazebo's
    # optional rotor drag would add four more forces below its mass centre.
    for motor in model.findall("plugin[rotorDragCoefficient]"):
        motor.find("rotorDragCoefficient").text = "0"
        motor.find("rollingMomentCoefficient").text = "0"
        motor.find("commandSubTopic").text = "command/effective_motor_speed"
    dynamics = ET.SubElement(model, "plugin", filename=str(dynamics_plugin), name="rocket_fpv::FlightDynamics")
    ET.SubElement(dynamics, "body_link").text = "base_link"
    tree.write(dest, encoding="utf-8", xml_declaration=True)


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=6)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4", type=Path, default=Path.home() / "PX4-Autopilot")
    display = parser.add_mutually_exclusive_group()
    display.add_argument("--gui", dest="gui", action="store_true", help="Open the Gazebo main window")
    display.add_argument("--headless", dest="gui", action="store_false", help="Run without a display")
    parser.set_defaults(gui=None)
    parser.add_argument("--keyboard", action="store_true",
                        help="Drive Rocket FPV from the C++ ROS 2 keyboard node in the Gazebo window")
    speed = parser.add_mutually_exclusive_group()
    speed.add_argument("--unity-speed", dest="flight_profile", action="store_const", const="unity",
                       help="Use the Unity angle and rate targets")
    speed.add_argument("--slow-speed", dest="flight_profile", action="store_const", const="slow",
                       help="Fly at the slower 1 m/s Angle target")
    parser.set_defaults(flight_profile="medium")
    args = parser.parse_args()
    if args.gui is None:
        args.gui = args.keyboard
    return run_session(args)


def run_session(args):
    if args.keyboard:
        from ament_index_python.packages import get_package_prefix
        prefix = Path(get_package_prefix("fpv_keyboard_control"))
        keyboard = prefix / "lib/fpv_keyboard_control/keyboard_control_node"
        bridge = Path(get_package_prefix("ros_gz_bridge")) / "lib/ros_gz_bridge/parameter_bridge"
    px4 = args.px4.resolve()
    build = px4 / "build/px4_sitl_default"
    run = Path(tempfile.mkdtemp(prefix="rocket-fpv-sitl-"))
    print(f"Run directory: {run}", flush=True)
    shutil.copytree(build / "etc", run / "etc")
    shutil.copy2(HERE / "4902_gz_rocket_fpv", run / "etc/init.d-posix/airframes")
    if args.keyboard:
        # Unity keeps the simulated vehicle armed on the pad until the next Space press.
        airframe = run / "etc/init.d-posix/airframes/4902_gz_rocket_fpv"
        tilt_limit = {"medium": 30, "slow": 10, "unity": 60}[args.flight_profile]
        with airframe.open("a") as config:
            config.write("\nparam set-default COM_DISARM_PRFLT -1\nparam set-default COM_DISARM_LAND -1\n")
            config.write(f"param set-default MPC_TILTMAX_AIR {tilt_limit}\n")
    # 本会话不使用 MAVLink（Offboard 走 uXRCE-DDS），禁用 PX4 默认自启的四个
    # MAVLink 实例（GCS/Onboard/相机载荷/云台）。注意该脚本被 rcS source，
    # 不能在脚本内用 exit，直接替换为注释即可。
    (run / "etc/init.d-posix/px4-rc.mavlink").write_text(
        "#!/bin/sh\n# MAVLink disabled: this session communicates over uXRCE-DDS only.\n")
    (run / "rootfs").mkdir()
    env = dict(os.environ, GZ_PARTITION=run.name, GZ_IP="127.0.0.1",
               GZ_SIM_RESOURCE_PATH=str(GAZEBO / "models"), ROS_DOMAIN_ID="91",
               ROS_LOCALHOST_ONLY="1", PX4_SYS_AUTOSTART="4902", PX4_GZ_STANDALONE="1",
               PX4_GZ_MODEL_NAME="rocket_fpv", PX4_GZ_WORLD="flight_bench",
               PX4_UXRCE_DDS_NS="", PX4_UXRCE_DDS_PORT="20919")
    with ExitStack() as stack:
        # The test and keyboard demo share one PX4 instance and DDS namespace.
        lock = stack.enter_context(Path(__file__).open("rb"))
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            sys.exit("Rocket FPV is already running. Use the open window or close it before starting another session.")

        plugin_source = GAZEBO / "plugins/rocket_fpv_dynamics"
        plugin_build = GAZEBO / "build/rocket_fpv_dynamics"
        subprocess.run(["cmake", "--log-level=WARNING", "-S", plugin_source, "-B", plugin_build], check=True)
        subprocess.run(["cmake", "--build", plugin_build], check=True)
        make_world(px4, run / "world.sdf", plugin_build / "librocket_fpv_dynamics.so")

        def launch(name, command):
            log = stack.enter_context((run / f"{name}.log").open("w"))
            p = subprocess.Popen(command, cwd=run, env=env, stdout=log, stderr=subprocess.STDOUT,
                                 start_new_session=True)
            stack.callback(stop, p)
            return p

        gz = ["gz", "sim", "-r"] + ([] if args.gui else ["-s", "--headless-rendering"])
        if args.gui and args.keyboard:
            env["GZ_GUI_PLUGIN_PATH"] = os.pathsep.join(filter(None, (str(prefix / "lib"), env.get("GZ_GUI_PLUGIN_PATH"))))
            env.update(LC_ALL="C.UTF-8", LANGUAGE="en")
            gz.extend(["--gui-config", GAZEBO / "keyboard.config"])
        servers = [launch("gazebo", gz + [run / "world.sdf"]),
                   launch("agent", ["MicroXRCEAgent", "udp4", "-p", "20919"]),
                   launch("px4", [build / "bin/px4", "-d", "-i", "0", "-w",
                                  run / "rootfs", run / "etc"])]
        if args.keyboard:
            servers.append(launch("bench_bridge", [bridge,
                "/flight_bench/keys@std_msgs/msg/Int32[gz.msgs.Int32"]))
            flight = subprocess.Popen([keyboard, "--ros-args", "-p", f"flight_profile:={args.flight_profile}"], env=env, cwd=run,
                                      start_new_session=True)
            stack.callback(stop, flight)
        else:
            flight = launch("flight", [sys.executable, "-s", "-u", HERE / "hover.py", run])
        while flight.poll() is None:
            if args.keyboard and args.gui and servers[0].poll() == 0:
                return 0
            if any(p.poll() is not None for p in servers):
                raise RuntimeError(f"Simulation service exited. See logs in {run}")
            time.sleep(0.2)
        if not args.keyboard:
            print((run / "flight.log").read_text(), end="")
        return flight.returncode


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
