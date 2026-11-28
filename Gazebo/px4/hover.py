"""ROS 2 Offboard takeoff, hover and land test. Run via run_hover.py."""
import csv
import json
import math
from pathlib import Path
import sys
import time

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLandDetected, VehicleLocalPosition, VehicleStatus)

HEIGHT = 2.0
SETTLE_SECONDS = 12
HOLD_SECONDS = 20
MAX_HEIGHT_ERROR = 0.15
MAX_DRIFT = 0.25


class Hover(Node):
    def __init__(self):
        super().__init__("hover_test")
        self.status = self.local = self.land = self.truth = None
        for cls, topic, attr in ((VehicleStatus, "vehicle_status", "status"),
                                 (VehicleLocalPosition, "vehicle_local_position", "local"),
                                 (VehicleLandDetected, "vehicle_land_detected", "land")):
            version = getattr(cls, "MESSAGE_VERSION", 0)
            suffix = f"_v{version}" if version else ""
            self.create_subscription(cls, f"/fmu/out/{topic}{suffix}",
                                     lambda msg, key=attr: setattr(self, key, msg),
                                     qos_profile_sensor_data)
        self.cmd = self.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", 10)
        self.mode = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", 10)
        self.sp = self.create_publisher(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", 10)
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, "/world/flight_bench/dynamic_pose/info", self.on_pose)

    def on_pose(self, msg):
        for pose in msg.pose:
            if pose.name == "rocket_fpv":
                stamp = msg.header.stamp
                p = pose.position
                self.truth = (stamp.sec + stamp.nsec * 1e-9, p.x, p.y, p.z)
                return

    def send(self, command, p1=0.0, p2=0.0):
        self.cmd.publish(VehicleCommand(timestamp=self.local.timestamp, command=command,
                                        param1=p1, param2=p2, target_system=self.status.system_id,
                                        target_component=1, source_system=250, source_component=1,
                                        from_external=True))

    def setpoint(self, target, yaw):
        stamp = self.local.timestamp
        self.mode.publish(OffboardControlMode(timestamp=stamp, position=True))
        nan3 = [math.nan] * 3
        self.sp.publish(TrajectorySetpoint(timestamp=stamp, position=target,
                                           velocity=nan3, acceleration=nan3, jerk=nan3,
                                           yaw=yaw, yawspeed=math.nan))

    def fly(self, writer):
        start = time.monotonic()
        next_report = start + 10
        target = baseline = arm_time = None
        last_cmd = last_sample = -math.inf
        landing = airborne = False
        samples = []
        while time.monotonic() - start < 115:
            for _ in range(12):
                rclpy.spin_once(self, timeout_sec=0.004)
            truth = self.truth
            if target is None and time.monotonic() >= next_report:
                print("Waiting for preflight:",
                      f"pose={bool(truth)} status={bool(self.status)} local={bool(self.local)}",
                      f"land={bool(self.land)} checks={self.status and self.status.pre_flight_checks_pass}")
                next_report = time.monotonic() + 10
            if not all((truth, self.status, self.local, self.land)):
                continue
            t, x, y, z = truth
            if target is None:
                if not (self.local.xy_valid and self.local.z_valid and self.status.pre_flight_checks_pass):
                    continue
                baseline = (x, y, z)
                target = [self.local.x, self.local.y, self.local.z - HEIGHT]
                yaw = self.local.heading
                ready = t
                print(f"Ready at sim t={t:.2f}, target NED={target}", flush=True)
            offboard = self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
            armed = self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED
            if not landing:
                self.setpoint(target, yaw)

            if arm_time is None:
                if armed and offboard:
                    arm_time = t
                    print(f"Armed in Offboard at sim t={t:.2f}", flush=True)
                elif t - ready >= 2 and t - last_cmd > 1:
                    if offboard:
                        self.send(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                    else:
                        self.send(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                    last_cmd = t
                continue

            elapsed = t - arm_time
            height = z - baseline[2]
            drift = math.hypot(x - baseline[0], y - baseline[1])
            airborne |= not self.land.landed and height > 0.5
            if not landing and not (armed and offboard):
                raise RuntimeError(f"Lost armed Offboard at {elapsed:.2f}s")
            if t - last_sample >= 0.09:
                phase = "landing" if landing else ("hover" if elapsed >= SETTLE_SECONDS else "climb")
                writer.writerow((f"{elapsed:.3f}", phase, f"{x:.5f}", f"{y:.5f}",
                                 f"{height:.5f}", f"{drift:.5f}", int(armed), int(offboard)))
                if phase == "hover":
                    samples.append((elapsed, height, drift))
                last_sample = t
            if elapsed >= SETTLE_SECONDS + HOLD_SECONDS and not landing:
                self.send(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                last_cmd = t
                landing = True
            if landing:
                if self.land.landed and not armed:
                    break
                if offboard:
                    self.setpoint(target, yaw)
                    if t - last_cmd >= 1:
                        self.send(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                        last_cmd = t
        else:
            raise RuntimeError("Timed out waiting for telemetry, preflight, takeoff, or landing")

        heights = [h for _, h, _ in samples]
        max_error = max(abs(h - HEIGHT) for h in heights)
        max_drift = max(d for _, _, d in samples)
        span = samples[-1][0] - samples[0][0]
        max_gap = max(b[0] - a[0] for a, b in zip(samples, samples[1:]))
        passed = (airborne and span >= HOLD_SECONDS - 0.3 and max_gap < 0.5
                  and max_error <= MAX_HEIGHT_ERROR and max_drift <= MAX_DRIFT)
        return dict(passed=passed, airborne=airborne, landed_and_disarmed=True,
                    target_height_m=HEIGHT, hover_samples=len(samples), hover_span_s=span,
                    max_sample_gap_s=max_gap, min_height_m=min(heights), max_height_m=max(heights),
                    mean_height_m=sum(heights)/len(heights), max_height_error_m=max_error,
                    max_horizontal_displacement_m=max_drift)


if __name__ == "__main__":
    output = Path(sys.argv[1])
    rclpy.init(args=[])
    node = Hover()
    try:
        with (output / "trajectory.csv").open("w", newline="") as out:
            writer = csv.writer(out)
            writer.writerow(("sim_s_since_arm", "phase", "world_x_m", "world_y_m",
                             "height_above_start_m", "horizontal_displacement_m", "armed", "offboard"))
            result = node.fly(writer)
        print(json.dumps(result, indent=2))
        (output / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
        sys.exit(0 if result["passed"] else 1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
