#!/usr/bin/env python3
"""Передаёт телеметрию раннера из локального TCP-потока в ROS 2."""

import json
import math
import queue
import socket
import threading

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String


MOTOR_IDS = (11, 12, 13, 21, 22, 23, 31, 32, 33, 41, 42, 43, 51, 52, 53)
MOTOR_NAMES = tuple(f"motor_{motor_id}" for motor_id in MOTOR_IDS)
MAX_LINE_BYTES = 65536


def joint_state_from_telemetry(telemetry):
    """Создаёт JointState при наличии всех 15 углов, иначе возвращает None."""
    motors = telemetry.get("motors_deg")
    stamp = telemetry.get("timestamp")
    if not isinstance(motors, list) or len(motors) != len(MOTOR_NAMES):
        return None
    if any(isinstance(value, bool) or not isinstance(value, (int, float)) for value in motors):
        return None
    try:
        angles = [float(value) for value in motors]
    except (ValueError, OverflowError):
        return None
    if any(not math.isfinite(angle) for angle in angles):
        return None
    if isinstance(stamp, bool) or not isinstance(stamp, (int, float)):
        return None
    if stamp < 0 or stamp >= 2**31 or not math.isfinite(stamp):
        return None

    seconds = int(stamp)
    nanoseconds = round((stamp - seconds) * 1_000_000_000)
    if nanoseconds == 1_000_000_000:
        seconds += 1
        nanoseconds = 0

    message = JointState()
    message.header.stamp.sec = seconds
    message.header.stamp.nanosec = nanoseconds
    message.name = list(MOTOR_NAMES)
    message.position = [math.radians(angle) for angle in angles]
    return message


class TelemetryBridge(Node):
    """Читает JSON Lines раннера и публикует телеметрию в ROS 2."""

    def __init__(self):
        super().__init__("dog_telemetry_bridge")
        self.declare_parameter("host", "127.0.0.1")
        self.declare_parameter("port", 2829)
        self.host = self.get_parameter("host").value
        self.port = self.get_parameter("port").value

        self.telemetry_publisher = self.create_publisher(String, "/dog/telemetry", 10)
        self.joint_publisher = self.create_publisher(JointState, "/joint_states", 10)
        self.samples = queue.Queue(maxsize=100)
        self.stop_event = threading.Event()
        self.reader = threading.Thread(target=self._read_socket, name="telemetry_tcp", daemon=True)
        self.reader.start()
        self.create_timer(0.01, self._publish_pending)

    def _enqueue(self, raw_line):
        try:
            line = raw_line.decode("utf-8")
            telemetry = json.loads(line)
            if not isinstance(telemetry, dict):
                raise ValueError("expected a JSON object")
        except (UnicodeDecodeError, json.JSONDecodeError, ValueError) as error:
            self.get_logger().warning(f"Invalid telemetry message: {error}")
            return

        sample = (line, telemetry)
        try:
            self.samples.put_nowait(sample)
        except queue.Full:
            self.samples.get_nowait()
            self.samples.put_nowait(sample)

    def _receive(self, connection):
        buffer = bytearray()
        connection.settimeout(0.5)
        while not self.stop_event.is_set():
            try:
                chunk = connection.recv(4096)
            except socket.timeout:
                continue
            if not chunk:
                raise ConnectionError("telemetry stream closed")
            buffer.extend(chunk)
            while b"\n" in buffer:
                line, _, remainder = buffer.partition(b"\n")
                buffer = bytearray(remainder)
                if len(line) > MAX_LINE_BYTES:
                    raise ValueError("telemetry line is too long")
                if line:
                    self._enqueue(line)
            if len(buffer) > MAX_LINE_BYTES:
                raise ValueError("telemetry line is too long")

    def _read_socket(self):
        disconnected = False
        while not self.stop_event.is_set():
            try:
                with socket.create_connection((self.host, self.port), timeout=1.0) as connection:
                    if disconnected:
                        self.get_logger().info("Telemetry connection restored")
                    else:
                        self.get_logger().info("Connected to telemetry stream")
                    disconnected = False
                    self._receive(connection)
            except (OSError, ConnectionError, ValueError) as error:
                if not disconnected and not self.stop_event.is_set():
                    self.get_logger().warning(f"Telemetry connection unavailable: {error}")
                disconnected = True
                self.stop_event.wait(1.0)

    def _publish_pending(self):
        while True:
            try:
                line, telemetry = self.samples.get_nowait()
            except queue.Empty:
                return
            self.telemetry_publisher.publish(String(data=line))
            joints = joint_state_from_telemetry(telemetry)
            if joints is not None:
                self.joint_publisher.publish(joints)

    def destroy_node(self):
        self.stop_event.set()
        self.reader.join(timeout=2.0)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TelemetryBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
