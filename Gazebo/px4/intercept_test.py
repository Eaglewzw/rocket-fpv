"""ROS 2 keyboard injection and pass/fail judge for the dual-vehicle intercept test.

Run via run_hover.py --intercept --auto. Injects the key sequence on
/flight_bench/keys (arm, climb, intercept), monitors the true distance between
the interceptor and the target drone from the Gazebo world poses, publishes
/intercept/hit once inside hit_radius so the guidance can hold position, and
prints INTERCEPT_PASS/INTERCEPT_FAIL.
"""
import csv
import json
import math
from pathlib import Path
import sys

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus
from std_msgs.msg import Bool, Int32

# Bit masks of FlightKey in fpv_keyboard_control/include/fpv_keyboard_control/flight_keys.h.
KEY_ARM = 1
KEY_INTERCEPT = 1 << 2
KEY_CLIMB = 1 << 5

# Key schedule relative to the arm edge. With the arm edge at t>=3 s this
# reproduces the nominal 3/8/13/16 s plan (climb 8..13 s, intercept 16 s).
# keyboard_control_node.cpp input_callback only accepts the arm bit when its
# ready_ gate is open, otherwise it prints "Waiting for PX4 preflight checks"
# and swallows the press (no re-fire while the bit stays held), so the arm edge
# waits for exactly that condition: fresh vehicle_status_v1 with
# pre_flight_checks_pass plus a valid local position.
ARM_FLOOR_S = 3.0
CLIMB_DELAY_S = 5.0
CLIMB_HOLD_S = 5.0
INTERCEPT_DELAY_S = 13.0
ROW_PERIOD_S = 0.1
FRESH_S = 2.0

# Model names in the flight_bench world (see run_hover.py make_world).
INTERCEPTOR_MODEL = "rocket_fpv"
TARGET_MODEL = "target_drone"


class InterceptTest(Node):
    def __init__(self):
        super().__init__("intercept_test")
        self.success_radius = self.declare_parameter("success_radius", 1.0).value
        self.hit_radius = self.declare_parameter("hit_radius", 0.8).value
        self.timeout_s = self.declare_parameter("timeout_s", 150.0).value
        self.ready_timeout_s = self.declare_parameter("ready_timeout_s", 60.0).value
        self.csv_path = Path(self.declare_parameter(
            "csv_path", "/tmp/rocket-fpv-intercept-test.csv").value)
        self.summary_path = Path(self.declare_parameter(
            "summary_path", "/tmp/rocket-fpv-intercept-summary.json").value)
        # The keyboard node treats the last /flight_bench/keys message as the held
        # keys and reacts only to newly pressed bits, so held phases republish the
        # same mask every loop (>=10 Hz) and single-edge presses are followed by a
        # mask without that bit.
        self.keys = self.create_publisher(Int32, "/flight_bench/keys", 20)
        self.hit_pub = self.create_publisher(Bool, "/intercept/hit", 10)
        self.status = self.ilocal = self.tlocal = None
        self.stamps = {}
        for cls, name, key in ((VehicleStatus, "/fmu/out/vehicle_status", "status"),
                               (VehicleLocalPosition, "/fmu/out/vehicle_local_position", "ilocal"),
                               (VehicleLocalPosition, "/px4_1/fmu/out/vehicle_local_position", "tlocal")):
            version = getattr(cls, "MESSAGE_VERSION", 0)
            suffix = f"_v{version}" if version else ""
            self.create_subscription(cls, f"{name}{suffix}",
                                     lambda msg, attr=key: self.on_message(attr, msg),
                                     qos_profile_sensor_data)
        # 距离与命中判定用 Gazebo 世界真值：两台 PX4 的 local 坐标系原点各在自己
        # 出生点，直接相减会带出生偏移，而 SITL 的 GNSS 链路并不保证出数。
        # dynamic_pose/info 是 hover.py 同款真值源，与车辆传感器无关。
        self.self_pose = self.target_pose = None
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, "/world/flight_bench/dynamic_pose/info", self.on_pose)
        self.csv_path.parent.mkdir(parents=True, exist_ok=True)
        self.hit = False
        self.hit_time = None
        self.min_dist = None

    def on_message(self, key, msg):
        setattr(self, key, msg)
        self.stamps[key] = self.get_clock().now()

    def on_pose(self, msg):
        for pose in msg.pose:
            if pose.name == INTERCEPTOR_MODEL:
                self.self_pose = pose.position
            elif pose.name == TARGET_MODEL:
                self.target_pose = pose.position

    def now(self):
        return self.get_clock().now()

    def fresh(self, key):
        stamp = self.stamps.get(key)
        return stamp is not None and (self.now() - stamp).nanoseconds / 1e9 <= FRESH_S

    def ready(self):
        # Mirror the keyboard node's ready_ gate (px4_offboard.cpp ready() plus the
        # local position validity check in position_callback).
        if self.status is None or not self.fresh("status") or not self.fresh("ilocal"):
            return False
        if not self.status.pre_flight_checks_pass:
            return False
        pos = self.ilocal
        return bool(pos.xy_valid and pos.z_valid and pos.v_xy_valid and pos.v_z_valid
                    and math.isfinite(pos.heading))

    def distance(self):
        if self.self_pose is None or self.target_pose is None:
            return None
        delta = (self.self_pose.x - self.target_pose.x,
                 self.self_pose.y - self.target_pose.y,
                 self.self_pose.z - self.target_pose.z)
        return math.sqrt(sum(d * d for d in delta))

    def send_keys(self, mask):
        self.keys.publish(Int32(data=mask))

    def run(self, writer):
        start = self.now()
        arm_t = armed_t = intercept_t = None
        armed_confirmed = False
        verdict = None
        elapsed = 0.0
        next_report = 0.0
        last_row = -ROW_PERIOD_S
        while True:
            for _ in range(12):
                rclpy.spin_once(self, timeout_sec=0.004)
            t = (self.now() - start).nanoseconds / 1e9
            dist = self.distance()
            elapsed = t - intercept_t if intercept_t is not None else 0.0

            if arm_t is None:
                if self.ready() and t >= ARM_FLOOR_S:
                    arm_t = t
                    print(f"PX4 ready at t={t:.1f}s, pressing arm", flush=True)
                self.send_keys(KEY_ARM if arm_t is not None else 0)
            elif not armed_confirmed:
                # 键盘节点只响应新按下的位：如果首个 arm 边沿撞上它尚未就绪，
                # 边沿被吞且"按住"不会重触发。所以每 1.5 s 短暂松键再按下，
                # 直到 PX4 状态确认解锁；确认后立刻停止补按以免误上锁。
                re_edge = (t - arm_t) % 1.5 >= 1.4
                self.send_keys(0 if re_edge else KEY_ARM)
                if self.status is not None and \
                        self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED:
                    armed_confirmed = True
                    armed_t = t
                    print(f"Interceptor armed at t={t:.1f}s", flush=True)
            elif intercept_t is None:
                since_arm = t - armed_t
                if since_arm >= INTERCEPT_DELAY_S:
                    # Single edge: one message with the bit, the next loop drops it.
                    self.send_keys(KEY_INTERCEPT)
                    intercept_t = t
                    print(f"Injecting intercept at t={t:.1f}s (armed+{since_arm:.1f}s)", flush=True)
                elif since_arm >= CLIMB_DELAY_S + CLIMB_HOLD_S:
                    self.send_keys(KEY_ARM)
                elif since_arm >= CLIMB_DELAY_S:
                    self.send_keys(KEY_ARM | KEY_CLIMB)
                else:
                    self.send_keys(KEY_ARM)
            else:
                self.send_keys(0)

            if dist is not None:
                if intercept_t is not None and t - last_row >= ROW_PERIOD_S:
                    # 附带两机 gz 真值位置，便于事后核对轨迹与坐标系。
                    sp, tp = self.self_pose, self.target_pose
                    writer.writerow((f"{t:.3f}", f"{dist:.3f}",
                                     f"{sp.x:.3f}", f"{sp.y:.3f}", f"{sp.z:.3f}",
                                     f"{tp.x:.3f}", f"{tp.y:.3f}", f"{tp.z:.3f}"))
                    last_row = t
                if self.min_dist is None or dist < self.min_dist:
                    self.min_dist = dist
                if not self.hit and dist <= self.hit_radius:
                    # 命中事件发给制导端（VisionPng 收到后 DONE 悬停），本地也记录。
                    self.hit = True
                    self.hit_time = elapsed
                    self.hit_pub.publish(Bool(data=True))
                    print(f"Hit at t={t:.1f}s, dist={dist:.3f} m", flush=True)

            if intercept_t is not None:
                if self.hit or (dist is not None and dist <= self.success_radius):
                    verdict = True
                    break
                if elapsed >= self.timeout_s:
                    verdict = False
                    break
            elif arm_t is None and t >= self.ready_timeout_s:
                verdict = False
                elapsed = t
                print(f"PX4 not ready after {self.ready_timeout_s:.0f}s", flush=True)
                break

            if t >= next_report:
                next_report = t + 10.0
                armed = self.status is not None and \
                    self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED
                print(f"t={t:.0f}s ready={self.ready()} armed={int(armed)} "
                      f"dist={dist if dist is None else f'{dist:.2f}'} "
                      f"min={self.min_dist if self.min_dist is None else f'{self.min_dist:.2f}'}",
                      flush=True)
        return verdict, elapsed


if __name__ == "__main__":
    output = Path(sys.argv[1]) if len(sys.argv) > 1 else None
    rclpy.init(args=[])
    node = InterceptTest()
    try:
        with node.csv_path.open("w", newline="") as out:
            writer = csv.writer(out)
            writer.writerow(("time_s", "dist_m", "self_x", "self_y", "self_z",
                             "target_x", "target_y", "target_z"))
            verdict, elapsed = node.run(writer)
        min_dist = node.min_dist if node.min_dist is not None else float("nan")
        if verdict:
            print(f"INTERCEPT_PASS min_dist={min_dist:.3f} t={elapsed:.1f}")
        else:
            print(f"INTERCEPT_FAIL min_dist={min_dist:.3f}")
        summary = dict(min_distance=min_dist, hit=node.hit,
                       hit_after_intercept_s=node.hit_time, elapsed=round(elapsed, 3))
        print(json.dumps(summary, indent=2))
        node.summary_path.write_text(json.dumps(summary, indent=2) + "\n")
        if output is not None:
            (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        sys.exit(0 if verdict else 1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
