"""Ground-truth distance monitor and judge for the dual-vehicle intercept sim.

Subscribes the Gazebo world poses of rocket_fpv and target_drone, publishes
/intercept/hit once inside hit_radius (the vision_png node holds position on
that event), writes a distance CSV, and exits INTERCEPT_PASS/INTERCEPT_FAIL.
Also tracks /fpv_camera/image_raw rate as a chain-health diagnostic.
"""
import csv
import json
import math
from pathlib import Path
import sys
import threading

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool

INTERCEPTOR_MODEL = "rocket_fpv"
TARGET_MODEL = "target_drone"
DEFAULT_HIT_RADIUS = 0.5


class Monitor(Node):
    def __init__(self, run_dir, success_radius, timeout_s):
        super().__init__("distance_monitor")
        self.success_radius = success_radius
        self.hit_radius = min(DEFAULT_HIT_RADIUS, success_radius)
        self.timeout_s = timeout_s
        self.run_dir = Path(run_dir)
        self.csv_path = self.run_dir / "distance.csv"
        self.start = self.now()
        self.pose_lock = threading.Lock()
        self.self_pose = self.target_pose = None
        self.min_dist = None
        self.hit = False
        self.hit_dist = None
        self.img_count = 0
        self.hit_pub = self.create_publisher(Bool, "/intercept/hit", 10)
        self.create_subscription(Image, "/fpv_camera/image_raw",
                                 lambda msg: self.count_image(), qos_profile_sensor_data)
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, "/world/flight_bench/dynamic_pose/info", self.on_pose)
        self.csv_path.parent.mkdir(parents=True, exist_ok=True)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def count_image(self):
        self.img_count += 1

    def on_pose(self, msg):
        self_p = target_p = None
        for pose in msg.pose:
            if pose.name == INTERCEPTOR_MODEL:
                self_p = pose.position
            elif pose.name == TARGET_MODEL:
                target_p = pose.position
        with self.pose_lock:
            if self_p is not None:
                self.self_pose = self_p
            if target_p is not None:
                self.target_pose = target_p
            if self.self_pose is not None and self.target_pose is not None:
                delta = (self.self_pose.x - self.target_pose.x,
                         self.self_pose.y - self.target_pose.y,
                         self.self_pose.z - self.target_pose.z)
                dist = math.sqrt(sum(d * d for d in delta))
                if self.min_dist is None or dist < self.min_dist:
                    self.min_dist = dist
                if not self.hit and dist <= self.hit_radius:
                    self.hit = True
                    self.hit_dist = dist

    def snapshot(self):
        with self.pose_lock:
            if self.self_pose is None or self.target_pose is None:
                return None, None, None, self.min_dist, self.hit, self.hit_dist
            delta = (self.self_pose.x - self.target_pose.x,
                     self.self_pose.y - self.target_pose.y,
                     self.self_pose.z - self.target_pose.z)
            dist = math.sqrt(sum(d * d for d in delta))
            return dist, self.self_pose, self.target_pose, self.min_dist, self.hit, self.hit_dist

    def run(self):
        hit_published = False
        hit_time = None
        with self.csv_path.open("w", newline="") as out:
            writer = csv.writer(out)
            writer.writerow(("time_s", "dist_m", "self_x", "self_y", "self_z",
                             "target_x", "target_y", "target_z"))
            last_row = -0.2
            img_mark = 0.0
            img_before = 0
            verdict = None
            while True:
                rclpy.spin_once(self, timeout_sec=0.004)
                t = self.now() - self.start
                dist, sp, tp, min_dist, hit, hit_dist = self.snapshot()

                if t - img_mark >= 10.0:
                    rate = (self.img_count - img_before) / (t - img_mark)
                    print(f"t={t:5.1f}s dist={dist if dist is None else f'{dist:.2f}'} "
                          f"min={min_dist if min_dist is None else f'{min_dist:.2f}'} "
                          f"img={rate:.1f}Hz", flush=True)
                    img_mark = t
                    img_before = self.img_count

                if dist is not None:
                    row_interval = 0.02 if dist < 3.0 else 0.2
                    if t - last_row >= row_interval:
                        writer.writerow((f"{t:.3f}", f"{dist:.3f}",
                                         f"{sp.x:.3f}", f"{sp.y:.3f}", f"{sp.z:.3f}",
                                         f"{tp.x:.3f}", f"{tp.y:.3f}", f"{tp.z:.3f}"))
                        last_row = t
                    if (hit or (min_dist is not None and min_dist <= self.success_radius)) and hit_time is None:
                        hit_time = t

                if hit_time is not None and t - hit_time >= 0.12:
                    if not hit_published:
                        hit_published = True
                        self.hit_pub.publish(Bool(data=True))
                        print(f"Hit at t={hit_time:.1f}s, min_dist={self.min_dist:.3f} m", flush=True)
                    verdict = True
                    break
                if t >= self.timeout_s:
                    verdict = False
                    break

        img_rate = self.img_count / max(self.now() - self.start, 0.1)
        summary = dict(passed=verdict, min_distance=self.min_dist, hit=self.hit,
                       hit_distance=self.hit_dist, success_radius=self.success_radius,
                       camera_frames=self.img_count, camera_hz=round(img_rate, 2))
        print("INTERCEPT_PASS" if verdict else "INTERCEPT_FAIL", flush=True)
        print(json.dumps(summary, indent=2), flush=True)
        (self.run_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        return 0 if verdict else 1


def main():
    rclpy.init(args=[])
    node = Monitor(sys.argv[1], float(sys.argv[2]), float(sys.argv[3]))
    try:
        code = node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
