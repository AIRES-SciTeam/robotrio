#!/usr/bin/env python3
"""Send measured XGO motor positions from ROS 2 directly to Gazebo Transport."""

from dataclasses import dataclass
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

from gz.msgs.double_pb2 import Double
from gz.transport import Node as GazeboNode
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
import yaml

from motor_quantizer import MotorQuantizer


MODEL_DIR = Path("/robotrio/models/xgo-lite3")
MOTOR_IDS = ("11", "12", "13", "21", "22", "23", "31", "32", "33", "41", "42", "43", "51", "52", "53")


@dataclass(frozen=True)
class Target:
    joint: str
    zero_deg: float | None
    scale: float | None
    offset: float | None

    @property
    def calibrated(self):
        return self.zero_deg is not None

    def position(self, motor_deg):
        return (motor_deg - self.zero_deg) * self.scale + self.offset


@dataclass(frozen=True)
class Motor:
    minimum: float
    maximum: float
    targets: tuple[Target, ...]


def finite_number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return float(value)


def load_mapping(mapping_file, model_sdf):
    """Validate the mapping against the model; leave null calibration fields pending."""
    with open(mapping_file, encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict) or data.get("version") != 1:
        raise ValueError("motor map must have version: 1")
    raw_motors = data.get("motors")
    if not isinstance(raw_motors, dict) or set(raw_motors) != set(MOTOR_IDS):
        raise ValueError(f"motor map must contain exactly these motor IDs: {', '.join(MOTOR_IDS)}")

    model = ET.parse(model_sdf).getroot().find("model")
    if model is None or not model.get("name"):
        raise ValueError("model SDF has no named model")
    joints = {}
    for joint in model.findall("joint"):
        if joint.get("type") == "fixed":
            continue
        name = joint.get("name")
        lower = finite_number(float(joint.findtext("axis/limit/lower")), f"{name} lower limit")
        upper = finite_number(float(joint.findtext("axis/limit/upper")), f"{name} upper limit")
        joints[name] = (lower, upper)

    motors = {}
    used_joints = set()
    pending = []
    endpoint_mismatches = []
    for motor_id in MOTOR_IDS:
        entry = raw_motors[motor_id]
        if not isinstance(entry, dict):
            raise ValueError(f"motor {motor_id} must be a mapping")
        minimum = finite_number(entry.get("min"), f"motor {motor_id} min")
        maximum = finite_number(entry.get("max"), f"motor {motor_id} max")
        if minimum >= maximum:
            raise ValueError(f"motor {motor_id} min must be below max")
        raw_targets = entry.get("targets")
        if not isinstance(raw_targets, list) or not raw_targets:
            raise ValueError(f"motor {motor_id} must have nonempty targets")
        targets = []
        for item in raw_targets:
            if not isinstance(item, dict):
                raise ValueError(f"motor {motor_id} target must be a mapping")
            joint = item.get("joint")
            if joint not in joints or joint in used_joints:
                raise ValueError(f"motor {motor_id} has unknown or duplicate joint: {joint}")
            used_joints.add(joint)
            fields = (item.get("zero_deg"), item.get("scale"), item.get("offset"))
            if all(value is None for value in fields):
                target = Target(joint, None, None, None)
                pending.append(joint)
            elif any(value is None for value in fields):
                raise ValueError(f"motor {motor_id} / {joint}: set all calibration fields or leave all null")
            else:
                zero = finite_number(fields[0], f"{joint} zero_deg")
                scale = finite_number(fields[1], f"{joint} scale")
                offset = finite_number(fields[2], f"{joint} offset")
                if scale == 0:
                    raise ValueError(f"{joint} scale must be nonzero")
                target = Target(joint, zero, scale, offset)
                lower, upper = joints[joint]
                for motor_deg in (minimum, maximum):
                    position = target.position(motor_deg)
                    if not lower <= position <= upper:
                        endpoint_mismatches.append(
                            f"{joint}: {motor_deg} deg maps to {position:.4f}, outside [{lower}, {upper}]"
                        )
                        break
            targets.append(target)
        motors[motor_id] = Motor(minimum, maximum, tuple(targets))
    if used_joints != set(joints):
        raise ValueError(f"motor map does not cover model joints: {sorted(set(joints) - used_joints)}")
    return model.get("name"), motors, joints, pending, endpoint_mismatches


def commands_from_joint_state(message, motors, limits, quantizer=None):
    if len(message.name) != len(message.position) or len(set(message.name)) != len(message.name):
        raise ValueError("JointState names and positions differ or names repeat")
    positions = dict(zip(message.name, message.position))
    expected = {f"motor_{motor_id}" for motor_id in motors}
    if set(positions) != expected:
        raise ValueError("JointState must contain exactly the configured motor names")

    motor_degrees = {}
    for motor_id, motor in motors.items():
        raw_rad = finite_number(positions[f"motor_{motor_id}"], f"motor {motor_id} position")
        raw_deg = math.degrees(raw_rad)
        if not motor.minimum <= raw_deg <= motor.maximum:
            raise ValueError(f"motor {motor_id} reading {raw_deg:.2f} deg is outside [{motor.minimum}, {motor.maximum}]")
        motor_degrees[motor_id] = raw_deg

    mapped_degrees = quantizer.preview(motor_degrees) if quantizer else motor_degrees
    commands = {}
    for motor_id, motor in motors.items():
        for target in motor.targets:
            if not target.calibrated:
                continue
            position = target.position(mapped_degrees[motor_id])
            lower, upper = limits[target.joint]
            if not math.isfinite(position) or not lower <= position <= upper:
                raise ValueError(f"{target.joint} target {position:.4f} is outside [{lower}, {upper}]")
            commands[target.joint] = position
    if quantizer:
        quantizer.commit(mapped_degrees)
    return commands


class JointReceiver(Node):
    def __init__(self):
        super().__init__("xgo_joint_receiver")
        self.declare_parameter("mapping_file", str(MODEL_DIR / "motor_map.yaml"))
        self.declare_parameter("model_sdf", str(MODEL_DIR / "model.sdf"))
        self.declare_parameter("input_topic", "/joint_states")
        self.declare_parameter("max_sample_age_sec", 0.0)
        self.max_age = float(self.get_parameter("max_sample_age_sec").value)
        if self.max_age < 0:
            raise ValueError("max_sample_age_sec must be nonnegative")

        self.model_name, self.motors, self.limits, pending, endpoint_mismatches = load_mapping(
            self.get_parameter("mapping_file").value,
            self.get_parameter("model_sdf").value,
        )
        self.gz_node = GazeboNode()
        self.gz_publishers = {}
        for motor in self.motors.values():
            for target in motor.targets:
                topic = f"/model/{self.model_name}/joint/{target.joint}/0/cmd_pos"
                publisher = self.gz_node.advertise(topic, Double)
                if not publisher:
                    raise RuntimeError(f"cannot advertise Gazebo topic {topic}")
                self.gz_publishers[target.joint] = publisher

        self.pending = pending
        self.quantizer = MotorQuantizer()
        self.last_stamp = None
        self.last_received = None
        self.timed_out = False
        self.first_sample_logged = False
        self.first_command_logged = False
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        topic = self.get_parameter("input_topic").value
        self.subscription = self.create_subscription(JointState, topic, self.on_joint_state, qos)
        self.create_timer(1.0, self.check_connection)
        self.get_logger().info(f"Receiving {topic}; publishing to {len(self.gz_publishers)} Gazebo joint topics")
        if pending:
            self.get_logger().warning(
                f"Calibration is missing for {len(pending)} targets; no commands will be sent. "
                f"Joints: {', '.join(pending)}"
            )
        if endpoint_mismatches:
            self.get_logger().warning(
                "Motor range endpoints exceed SDF limits; current samples will still be checked: "
                + "; ".join(endpoint_mismatches)
            )

    def on_joint_state(self, message):
        self.last_received = time.monotonic()
        if not self.first_sample_logged:
            self.get_logger().info("Received first JointState sample")
            self.first_sample_logged = True
        if self.timed_out:
            self.get_logger().info("JointState stream restored")
            self.timed_out = False

        stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
        if stamp != (0, 0):
            if self.last_stamp is not None and stamp <= self.last_stamp:
                self.get_logger().warning("Ignoring duplicate or older JointState")
                return
            if self.max_age > 0:
                age = time.time() - (stamp[0] + stamp[1] * 1e-9)
                if age > self.max_age or age < -self.max_age:
                    self.get_logger().warning(f"Ignoring JointState with invalid age: {age:.2f} s")
                    return

        try:
            commands = commands_from_joint_state(message, self.motors, self.limits, self.quantizer)
        except ValueError as error:
            self.get_logger().warning(str(error))
            return
        if stamp != (0, 0):
            self.last_stamp = stamp
        if self.pending:
            self.get_logger().warning(
                f"Calibration missing for {len(self.pending)} targets; no commands sent"
            )
            return
        for joint, position in commands.items():
            command = Double()
            command.data = position
            if not self.gz_publishers[joint].publish(command):
                self.get_logger().warning(f"Failed to publish Gazebo command for {joint}")
        if not self.first_command_logged:
            self.get_logger().info(f"Published first set of {len(commands)} Gazebo joint commands")
            self.first_command_logged = True

    def check_connection(self):
        if self.last_received is None:
            return
        if time.monotonic() - self.last_received > 2.0 and not self.timed_out:
            self.get_logger().warning("JointState stream stopped; retaining last Gazebo targets")
            self.timed_out = True


def main(args=None):
    rclpy.init(args=args)
    try:
        node = JointReceiver()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
