"""Dual-vehicle intercept simulation: Rocket FPV + x500 target with the vision chain.

Launches Gazebo with both vehicles, PX4 SITL for each, the camera bridge,
the selected 3D PNG guidance node and the target motion driver, then judges
the intercept from Gazebo ground truth. The Gazebo window opens by default;
--headless keeps camera rendering active through hardware EGL.
"""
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
sys.path.insert(0, str(HERE))
from run_hover import make_world, stop  # noqa: E402

GAZEBO = HERE.parent


def add_target(world, px4):
    # 广场石砖地面：PBR albedo_map 贴图（传感器渲染已验证可用）。
    # 注：不能注入无贴图的 ambient/diffuse <material>——会让本机 Gazebo 8.15 的
    # OGRE2 传感器渲染只输出清屏色（相机全盲，已多轮实证）。PBR 贴图路径无此问题。
    floor_visual = world.find("model[@name='floor']/link[@name='floor']/visual[@name='floor_visual']")
    mat = ET.SubElement(floor_visual, "material")
    # 基础底色：纹理加载失败时也能看到暖灰地面而非纯黑
    ET.SubElement(mat, "ambient").text = "0.75 0.72 0.68 1"
    ET.SubElement(mat, "diffuse").text = "0.80 0.77 0.73 1"
    pbr = ET.SubElement(mat, "pbr")
    metal = ET.SubElement(pbr, "metal")
    ET.SubElement(metal, "metalness").text = "0.0"
    ET.SubElement(metal, "roughness").text = "0.9"
    # 纹理通过模型资源路径引用（GZ_SIM_RESOURCE_PATH 包含 Gazebo/models）
    ET.SubElement(metal, "albedo_map").text = "materials/textures/plaza_tiles.jpg"
    scene = ET.SubElement(world, "scene")
    ET.SubElement(scene, "ambient").text = "0.7 0.7 0.7 1"
    ET.SubElement(scene, "background").text = "0.55 0.62 0.72 1"
    # x500/model.sdf 本身不带传感器（都在 x500_base 里），内联 x500_base 作为
    # 目标机并复制四个电机插件；commandSubTopic 为相对路径，模型改名后解析为
    # /target_drone/command/motor_speed，与 PX4 instance 1 的话题一致。
    gz_assets = px4 / "Tools/simulation/gz"
    target = ET.parse(gz_assets / "models/x500_base/model.sdf").find("model")
    target.set("name", "target_drone")
    target.find("pose").text = "20 0 0.15 0 0 0"
    for motor in ET.parse(gz_assets / "models/x500/model.sdf").find("model").findall("plugin"):
        target.append(motor)
    world.append(target)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4", type=Path, default=Path.home() / "PX4-Autopilot")
    parser.add_argument("--no-detect", action="store_true",
                        help="Skip the YOLO detection node (isolates GPU load from the sim)")
    parser.add_argument("--guidance", choices=("vision", "ground-truth"), default="vision",
                        help="Use camera PNG or position-based PNG from Gazebo ground truth")
    parser.add_argument("--headless", action="store_true",
                        help="Run server-only with hardware EGL camera rendering")
    parser.add_argument("--success-radius", type=float, default=0.5,
                        help="Ground-truth distance in metres that counts as an intercept")
    parser.add_argument("--timeout", type=float, default=240.0,
                        help="Monitor timeout in seconds")
    args = parser.parse_args()
    gui = not args.headless
    # PX4 rcS 偶发启动竞态（双实例并发初始化）会让会话在起飞前夭折，
    # 这类启动失败自动重试一次；制导阶段的判定失败不重试。
    for attempt in (1, 2):
        try:
            return run_session(args, gui)
        except RuntimeError as e:
            if attempt == 2:
                raise  # 二次仍失败：真实问题，如实上报
            print(f"Startup race detected, retrying session ({e})", flush=True)
            time.sleep(3)


def run_session(args, gui):
    from ament_index_python.packages import get_package_prefix
    camera = Path(get_package_prefix("fpv_camera_control")) / "lib/fpv_camera_control/camera_control_node"
    detect = Path(get_package_prefix("fpv_vision_detect")) / "lib/fpv_vision_detect/vision_detect_node"
    if args.guidance == "ground-truth":
        guidance = Path(get_package_prefix("fpv_png_guidance")) / "lib/fpv_png_guidance/png_guidance_node"
    else:
        guidance = Path(get_package_prefix("fpv_vision_png")) / "lib/fpv_vision_png/vision_png_node"
    target_sim = Path(get_package_prefix("fpv_target_sim")) / "lib/fpv_target_sim/target_sim_node"

    px4 = args.px4.resolve()
    build = px4 / "build/px4_sitl_default"
    run = Path(tempfile.mkdtemp(prefix="rocket-fpv-intercept-"))
    print(f"Run directory: {run}", flush=True)
    shutil.copytree(build / "etc", run / "etc")
    # 关键：构建树的 etc 里没有（或是空的）自定义气动框架，必须用仓库版本覆盖——
    # 否则 rcS 拿不到 PX4_SIMULATOR=gz / SIM_GZ_EN，会掉进 mavlink 仿真器分支，
    # 等 TCP 4560 超时退出，uxrce 客户端根本不启动，解锁永远被拒。
    shutil.copy2(HERE / "4902_gz_rocket_fpv", run / "etc/init.d-posix/airframes/4902_gz_rocket_fpv")

    # 拦截机：Offboard 专用参数 + 放宽 Offboard 信号丢失窗口（检测/跟踪的 GPU
    # 突发会让 lockstep 时钟抖动，setpoint 流出现空档）。
    airframe = run / "etc/init.d-posix/airframes/4902_gz_rocket_fpv"
    tilt_limit = 70 if args.guidance == "ground-truth" else 60
    with airframe.open("a") as config:
        config.write("\nparam set-default COM_DISARM_PRFLT -1\nparam set-default COM_DISARM_LAND -1\n")
        config.write("param set-default FD_FAIL_R 0\nparam set-default FD_FAIL_P 0\n")
        config.write(f"param set-default MPC_TILTMAX_AIR {tilt_limit}\nparam set-default COM_OF_LOSS_T 3.0\n")
        config.write("param set-default MPC_XY_VEL_MAX 35.0\nparam set-default MPC_Z_VEL_MAX_UP 20.0\n")
        config.write("param set-default MPC_Z_VEL_MAX_DN 8.0\nparam set-default MPC_XY_VEL_P_ACC 4.5\n")
        config.write("param set-default MPC_Z_VEL_P_ACC 4.5\nparam set-default MPC_Z_VEL_I_ACC 2.0\n")
    # 目标机：脚本驱动的靶机，跳过完整解锁自检（双机仿真下 EKF 偶发姿态一致性
    # 告警会永久卡住解锁）；无 RC；全量 DDS 话题集（否则 vehicle_status_v1 与
    # vehicle_local_position 不发布）。这些参数用 PX4_* 环境变量设置不生效，
    # 必须写进 airframe 文件。
    x500_airframe = run / "etc/init.d-posix/airframes/4001_gz_x500"
    with x500_airframe.open("a") as config:
        # CBRK_ARMING_CHECK 在 PX4 1.16 已移除（health-and-arming-checks 重构），
        # 靶机的解锁自检依赖 EKF 数据正常流入即可。
        config.write("\nparam set-default COM_RC_IN_MODE 4\nparam set-default UXRCE_DDS_PTCFG 1\n")
        config.write("param set-default COM_OF_LOSS_T 3.0\n")
    # 本会话不使用 MAVLink（Offboard 走 uXRCE-DDS），禁用 PX4 默认自启的四个
    # MAVLink 实例（GCS/Onboard/相机载荷/云台）。注意该脚本被 rcS source，
    # 不能在脚本内用 exit，直接替换为注释即可。
    (run / "etc/init.d-posix/px4-rc.mavlink").write_text(
        "#!/bin/sh\n# MAVLink disabled: this session communicates over uXRCE-DDS only.\n")
    (run / "rootfs").mkdir()
    (run / "rootfs_target").mkdir()  # 双 PX4 共享 rootfs 时 logger 建目录竞态会崩实例

    runtime_dirs = [Path.home() / "onnxruntime" / name for name in ("lib", "cuda_libs")]
    runtime_path = os.pathsep.join(str(path) for path in runtime_dirs if path.is_dir())
    env = dict(os.environ, GZ_PARTITION=run.name, GZ_IP="127.0.0.1",
               GZ_SIM_RESOURCE_PATH=os.pathsep.join(
                   filter(None, (str(GAZEBO / "models"), str(px4 / "Tools/simulation/gz/models")))),
               ROS_DOMAIN_ID="91", ROS_LOCALHOST_ONLY="1",
               PX4_SYS_AUTOSTART="4902", PX4_GZ_STANDALONE="1",
               PX4_GZ_MODEL_NAME="rocket_fpv", PX4_GZ_WORLD="flight_bench",
               PX4_UXRCE_DDS_NS="", PX4_UXRCE_DDS_PORT="20919")
    env["LD_LIBRARY_PATH"] = os.pathsep.join(
        filter(None, (runtime_path, env.get("LD_LIBRARY_PATH"))))
    target_env = dict(env, PX4_SYS_AUTOSTART="4001", PX4_GZ_MODEL_NAME="target_drone")
    target_env.pop("PX4_GZ_MODEL_POSE", None)

    with ExitStack() as stack:
        lock = stack.enter_context(Path(__file__).open("rb"))
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            sys.exit("Rocket FPV is already running. Close the open session first.")

        # 上一次会话异常退出留下的 PX4 孤儿进程会导致 "PX4 server already running"。
        subprocess.run(["pkill", "-9", "-f", r"px4 -d -i . -w /tmp/rocket-fpv"], check=False)
        time.sleep(1)

        plugin_source = GAZEBO / "plugins/rocket_fpv_dynamics"
        plugin_build = GAZEBO / "build/rocket_fpv_dynamics"
        subprocess.run(["cmake", "--log-level=WARNING", "-S", plugin_source, "-B", plugin_build],
                       check=True)
        subprocess.run(["cmake", "--build", plugin_build], check=True)
        make_world(px4, run / "world.sdf", plugin_build / "librocket_fpv_dynamics.so")
        world = ET.parse(run / "world.sdf")
        add_target(world.getroot().find("world"), px4)
        world.write(run / "world.sdf", encoding="utf-8", xml_declaration=True)

        def launch(name, command, process_env=None):
            log = stack.enter_context((run / f"{name}.log").open("w"))
            p = subprocess.Popen(command, cwd=run, env=process_env or env, stdout=log,
                                 stderr=subprocess.STDOUT, start_new_session=True)
            stack.callback(stop, p)
            return p

        gz = ["gz", "sim", "-r"] + (["-s", "--headless-rendering"] if args.headless else [])
        gz_env = env
        nvidia_egl = Path("/usr/share/glvnd/egl_vendor.d/10_nvidia.json")
        if args.headless and nvidia_egl.is_file():
            gz_env = dict(env,
                          __EGL_VENDOR_LIBRARY_FILENAMES=str(nvidia_egl),
                          __GLX_VENDOR_LIBRARY_NAME="nvidia")
            gz_env.pop("DISPLAY", None)
            gz_env.pop("LIBGL_ALWAYS_SOFTWARE", None)
        servers = [launch("gazebo", gz + [run / "world.sdf"], gz_env),
                   launch("agent", ["MicroXRCEAgent", "udp4", "-p", "20919"]),
                   launch("px4", [build / "bin/px4", "-d", "-i", "0", "-w",
                                  run / "rootfs", run / "etc"]),
                   launch("px4_target", [build / "bin/px4", "-d", "-i", "1", "-w",
                                         run / "rootfs_target", run / "etc"], target_env),
                   launch("camera", [camera]),
                   *([] if args.no_detect or args.guidance == "ground-truth" else
                     [launch("vision_detect", [detect, "--ros-args", "-p", "target_confidence:=0.35",
                                                        "-p", "enable_tracking:=false",
                                                        "-p", "process_every_nth_frame:=1"])]),
                   launch("guidance", [guidance]),
                   launch("target_sim", [target_sim, "--ros-args",
                                         "-p", "motion_mode:=circle",
                                         "-p", "radius:=1.8",
                                         "-p", "angular_speed:=0.2",
                                         "-p", "circle_altitude:=-12.5",
                                         "-p", "center_x:=0.0",
                                         "-p", "center_y:=0.0"]),
                   launch("flight", [sys.executable, "-s", "-u", HERE / "monitor_distance.py",
                                     run, str(args.success_radius), str(args.timeout)])]
        # 可选：受控对照实验用合成视觉注入器（以子进程方式启动，与判官同环境）
        if os.environ.get("RF_SYNTHETIC_VISION"):
            synth = os.environ["RF_SYNTHETIC_VISION"]
            servers.append(launch("synthetic_vision",
                                  [sys.executable, "-s", "-u", synth]))
        while servers[-1].poll() is None:
            if any(p.poll() is not None for p in servers[:-1]):
                raise RuntimeError(f"Simulation service exited. See logs in {run}")
            time.sleep(0.2)
        print((run / "flight.log").read_text(), end="")
        return servers[-1].returncode


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
