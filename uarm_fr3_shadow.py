#!/usr/bin/env python3
"""Read-only U-Arm/FR3 comparison. Never publishes robot or gripper commands."""
import argparse
import math
from pathlib import Path
import re
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent / ".shadow_deps"))
import serial
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import JointState

NAMES = [f"fr3_joint{i}" for i in range(1, 8)]
SIGNS = (1, 1, 1, -1, 1, 1, 1)
# Simulation assumption only, NOT calibrated and NOT suitable for commanding hardware.
RAD_PER_UNIT = math.radians(270) / 2000
LOWER = (-2.7437, -1.7837, -2.9007, -3.0421, -2.8065, 0.5445, -3.0159)
UPPER = (2.7437, 1.7837, 2.9007, -0.1518, 2.8065, 4.5169, 3.0159)


def ordered_state(msg):
    if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
        raise ValueError("joint-state names and positions are invalid")
    positions = dict(zip(msg.name, msg.position))
    if any(name not in positions for name in NAMES):
        raise ValueError("joint-state message is missing an FR3 joint")
    result = tuple(positions[name] for name in NAMES)
    if not all(math.isfinite(value) for value in result):
        raise ValueError("joint-state message contains a non-finite position")
    if len(msg.velocity) != len(msg.name):
        raise ValueError("joint-state message is missing velocities")
    velocities = dict(zip(msg.name, msg.velocity))
    speed = tuple(velocities[name] for name in NAMES)
    if not all(math.isfinite(value) for value in speed):
        raise ValueError("joint-state message contains a non-finite velocity")
    return result, speed


def read_uarm(port):
    result = {}
    start = time.monotonic()
    for servo_id in range(8):
        port.reset_input_buffer()
        port.write(f"#{servo_id:03d}PRAD!".encode("ascii"))
        time.sleep(0.01)
        response = port.read(port.in_waiting or 1).decode("ascii", errors="replace")
        match = re.search(rf"#{servo_id:03d}P(\d{{4}})", response)
        if not match:
            raise ValueError(f"U-Arm ID {servo_id}: invalid or missing response {response!r}")
        result[servo_id] = int(match.group(1))
    if time.monotonic() - start > 0.5:
        raise ValueError("U-Arm sample was too slow")
    return result


def shadow_targets(reference, current, raw_reference, raw):
    target = tuple(reference[i] + SIGNS[i] * (raw[i] - raw_reference[i]) * RAD_PER_UNIT for i in range(7))
    return target, tuple(target[i] - current[i] for i in range(7))


class StateReader(Node):
    def __init__(self):
        super().__init__("uarm_fr3_readonly_shadow")
        self.state = None
        self.received = None
        self.error = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(JointState, "/franka/joint_states", self.callback, qos)

    def callback(self, msg):
        try:
            self.state = ordered_state(msg)
            self.received = time.monotonic()
            self.error = None
        except ValueError as exc:
            self.state = None
            self.error = str(exc)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--duration", type=float, default=0, help="seconds; 0 to run until stopped")
    parser.add_argument("--interval", type=float, default=1.0, help="minimum seconds between reports")
    args = parser.parse_args()
    if args.duration < 0 or args.interval <= 0:
        parser.error("duration must be nonnegative and interval must be positive")
    rclpy.init()
    node = StateReader()
    try:
        with serial.Serial(args.port, 115200, timeout=0.1, write_timeout=0.1) as port:
            deadline = time.monotonic() + 8
            while node.state is None and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.2)
            if node.state is None:
                raise RuntimeError(f"No valid FR3 state: {node.error or 'timed out'}")
            raw_reference = read_uarm(port)
            rclpy.spin_once(node, timeout_sec=0.2)
            if node.state is None or time.monotonic() - node.received > 0.5:
                raise RuntimeError("FR3 state stale or invalid during reference capture")
            reference, speed = node.state
            if max(map(abs, speed)) > 0.02:
                raise RuntimeError("FR3 is moving; keep it still during reference capture")
            print("READ-ONLY SHADOW: no commands are sent to FR3 or its gripper", flush=True)
            print("PROVISIONAL mapping and scale; not validated for robot motion", flush=True)
            print("FR3 reference q (rad):", [round(x, 4) for x in reference], flush=True)
            print("U-Arm reference raw:", raw_reference, flush=True)
            start = time.monotonic()
            while rclpy.ok():
                if args.duration and time.monotonic() - start >= args.duration:
                    break
                raw = read_uarm(port)
                rclpy.spin_once(node, timeout_sec=0.2)
                if node.state is None or time.monotonic() - node.received > 0.5:
                    raise RuntimeError("FR3 state became stale or invalid; stopping shadow")
                current, speed = node.state
                target, delta = shadow_targets(reference, current, raw_reference, raw)
                violations = [NAMES[i] for i in range(7) if not LOWER[i] < target[i] < UPPER[i]]
                grip = max(0.0, min(1.0, (raw[7] - 1095) / (1605 - 1095))) * 0.08
                print(f"raw={list(raw.values())}  FR3_actual={[round(x, 3) for x in current]}  "
                      f"hypothetical_target={[round(x, 3) for x in target]}  "
                      f"target_minus_actual={[round(x, 3) for x in delta]}  "
                      f"hypothetical_gripper_width_m={grip:.3f}  "
                      f"outside_model_limits={violations}", flush=True)
                until = time.monotonic() + args.interval
                while time.monotonic() < until and rclpy.ok():
                    rclpy.spin_once(node, timeout_sec=min(0.1, max(0.0, until-time.monotonic())))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nShadow stopped.")
