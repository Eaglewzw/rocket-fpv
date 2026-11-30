"""Exercise the real keyboard executable against isolated ROS 2 telemetry."""
import os
import signal
import subprocess
import time
import uuid

import pytest
import rclpy
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLocalPosition, VehicleRatesSetpoint, VehicleStatus)
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Int32


class ManualFlight:
    def __init__(self, node, logfile):
        self.node = node
        self.logfile = logfile
        self.keys = node.create_publisher(Int32, 'keys', 10)
        self.status = node.create_publisher(VehicleStatus, 'fmu/out/vehicle_status_v1', qos_profile_sensor_data)
        self.position = node.create_publisher(VehicleLocalPosition, 'fmu/out/vehicle_local_position', qos_profile_sensor_data)
        self.trajectories, self.rates, self.commands, self.heartbeats = [], [], [], []
        for msg, topic, received in (
                (TrajectorySetpoint, 'trajectory_setpoint', self.trajectories),
                (VehicleRatesSetpoint, 'vehicle_rates_setpoint', self.rates),
                (VehicleCommand, 'vehicle_command', self.commands),
                (OffboardControlMode, 'offboard_control_mode', self.heartbeats)):
            node.create_subscription(msg, 'fmu/in/' + topic, received.append, 10)
        self.armed = True
        self.offboard = True
        self.z = -2.0

    def tick(self):
        stamp = time.monotonic_ns() // 1000
        self.status.publish(VehicleStatus(
            timestamp=stamp, pre_flight_checks_pass=True, system_id=1,
            arming_state=VehicleStatus.ARMING_STATE_ARMED if self.armed else VehicleStatus.ARMING_STATE_DISARMED,
            nav_state=VehicleStatus.NAVIGATION_STATE_OFFBOARD if self.offboard else VehicleStatus.NAVIGATION_STATE_POSCTL))
        self.position.publish(VehicleLocalPosition(
            timestamp=stamp, timestamp_sample=stamp, z=self.z, z_valid=True, v_z_valid=True, v_xy_valid=True))
        until = time.monotonic() + 0.02
        while time.monotonic() < until:
            rclpy.spin_once(self.node, timeout_sec=0.005)

    def wait(self, predicate, timeout=4.0):
        until = time.monotonic() + timeout
        while not predicate():
            assert time.monotonic() < until, self.logfile.read_text()
            self.tick()


@pytest.fixture
def flight(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    namespace = '/keyboard_test_' + uuid.uuid4().hex
    rclpy.init()
    node = rclpy.create_node('mock_px4', namespace=namespace)
    logfile = tmp_path / 'keyboard.log'
    try:
        with logfile.open('w') as output:
            process = subprocess.Popen([
                os.environ['KEYBOARD_NODE'], '--ros-args', '-r', '__ns:=' + namespace,
                '-r', '/flight_bench/keys:=' + namespace + '/keys'],
                stdout=output, stderr=subprocess.STDOUT)
            try:
                bench = ManualFlight(node, logfile)
                bench.wait(lambda: bench.trajectories and bench.keys.get_subscription_count() == 1, timeout=10)
                yield bench
            finally:
                process.send_signal(signal.SIGINT)
                process.wait(timeout=5)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_key_stream_stops_during_climb(flight):
    flight.keys.publish(Int32(data=(1 << 5) | (1 << 9)))  # W + forward
    flight.wait(lambda: flight.trajectories[-1].velocity[2] < -0.8 and flight.trajectories[-1].velocity[0] > 9)
    flight.z = -3.0
    # PX4 keeps reporting position. No key release or zero mask is sent.
    flight.wait(lambda: flight.trajectories[-1].position[2] == -3.0, timeout=1.5)
    hold = flight.trajectories[-1]
    assert list(hold.velocity[:2]) == [0.0, 0.0]
    flight.z = -2.8
    flight.tick()
    assert flight.trajectories[-1].position[2] == -3.0
    flight.keys.publish(Int32(data=1 << 6))  # Fresh S input works immediately.
    flight.wait(lambda: flight.trajectories[-1].velocity[2] > 0.8)


def test_key_stream_stops_in_acro(flight):
    flight.keys.publish(Int32(data=(1 << 1) | (1 << 5) | (1 << 7)))  # M, W and right
    flight.wait(lambda: flight.rates and flight.rates[-1].roll > 3)
    flight.wait(lambda: flight.rates[-1].roll == 0, timeout=1.5)
    throttle = flight.rates[-1].thrust_body[2]
    stamp = flight.rates[-1].timestamp
    flight.wait(lambda: flight.rates[-1].timestamp > stamp + 100000)
    assert flight.rates[-1].thrust_body[2] == throttle
    assert throttle < 0


def test_leaving_offboard_while_armed(flight):
    flight.keys.publish(Int32(data=1 << 5))
    flight.wait(lambda: flight.trajectories[-1].velocity[2] < -0.8)
    flight.offboard = False
    flight.wait(lambda: 'Left Offboard mode.' in flight.logfile.read_text())
    # Allow in-flight DDS messages to drain, then watch past a command retry interval.
    flight.tick()
    count = len(flight.trajectories)
    stamp = flight.heartbeats[-1].timestamp
    flight.wait(lambda: flight.heartbeats[-1].timestamp > stamp + 750000)
    log = flight.logfile.read_text()
    assert 'Motors armed.' in log and 'Motors disarmed.' not in log
    assert len(flight.trajectories) == count
    assert not flight.commands
    flight.armed = False
    flight.wait(lambda: 'Motors disarmed.' in flight.logfile.read_text())
