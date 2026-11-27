#!/usr/bin/env python3
"""U-Arm to FR3 kinematic preview; never connects to a real robot."""
import argparse
import math
from pathlib import Path
import re
import time

import mujoco
import mujoco.viewer
import numpy as np
import serial


# The physical U-Arm order is measured. Correspondence and signs on FR3 remain
# provisional until each simulated joint has been checked by the operator.
JOINT_IDS = [0, 1, 2, 3, 4, 5, 6]
# ID 3 / FR3 joint 4 is reversed based on the operator's observation.
JOINT_SIGNS = [1, 1, 1, -1, 1, 1, 1]
HOME = np.array([0.0, -0.5, 0.0, -2.0, 0.0, 1.5, 0.78])
RAD_PER_UNIT = math.radians(270.0) / 2000.0  # upstream assumption, not calibrated


def read_sample(port, ids):
    result = []
    for servo_id in ids:
        port.reset_input_buffer()
        port.write(f"#{servo_id:03d}PRAD!".encode("ascii"))
        time.sleep(0.01)
        response = port.read(port.in_waiting or 1).decode("ascii", errors="replace")
        match = re.search(rf"#{servo_id:03d}P(\d{{4}})", response)
        if not match:
            raise ValueError(f"ID {servo_id} has no valid response: {response!r}")
        result.append(int(match.group(1)))
    return dict(zip(ids, result))


def map_joint_targets(sample, baseline, signs, limits):
    target = HOME.copy()
    for i, servo_id in enumerate(JOINT_IDS):
        target[i] += signs[i] * (sample[servo_id] - baseline[servo_id]) * RAD_PER_UNIT
    return np.clip(target, limits[:, 0], limits[:, 1])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--demo", action="store_true", help="use generated input instead of serial")
    parser.add_argument("--demo-joint", type=int, choices=range(1, 8), default=1, help="FR3 joint to animate in demo mode")
    parser.add_argument("--duration", type=float, default=0, help="exit after seconds; 0 means until closed")
    parser.add_argument("--signs", type=int, nargs=7, choices=[-1, 1], default=JOINT_SIGNS, metavar="SIGN", help="provisional directions for FR3 joints 1 through 7")
    parser.add_argument("--gripper-id", type=int, default=7, choices=range(1000), help="U-Arm gripper servo ID")
    parser.add_argument("--gripper-closed", type=float, default=1095, help="raw value when closed")
    parser.add_argument("--gripper-open", type=float, default=1605, help="raw value when open")
    args = parser.parse_args()
    if args.gripper_open == args.gripper_closed:
        parser.error("gripper open and closed values must differ")
    model_path = Path(__file__).resolve().with_name("fr3_hand_mujoco.urdf")
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    joints = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"fr3_joint{i}") for i in range(1, 8)]
    if any(j < 0 for j in joints):
        raise RuntimeError("FR3 model is missing one or more named joints")
    addresses = [model.jnt_qposadr[j] for j in joints]
    fingers = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"fr3_finger_joint{i}") for i in (1, 2)]
    if any(j < 0 for j in fingers):
        raise RuntimeError("FR3 model is missing gripper joints")
    finger_addresses = [model.jnt_qposadr[j] for j in fingers]
    limits = model.jnt_range[joints]
    data.qpos[addresses] = HOME
    data.qpos[finger_addresses] = 0.02
    mujoco.mj_forward(model, data)
    port = None if args.demo else serial.Serial(args.port, 115200, timeout=0.1, write_timeout=0.1)
    try:
        ids = sorted(set(range(7)) | {args.gripper_id})
        baseline = {i: 1500 for i in ids} if args.demo else read_sample(port, ids)
        print("Initial raw values by ID:", baseline, flush=True)
        print(f"FR3 kinematic preview only; provisional joint mapping {JOINT_IDS}, signs {args.signs}; gripper ID {args.gripper_id}.", flush=True)
        print("Joint mapping, signs and scale must be calibrated before any real-robot use.", flush=True)
        print("Close the viewer or press Ctrl+C to stop.", flush=True)
        start = time.monotonic()
        with mujoco.viewer.launch_passive(model, data) as viewer:
            viewer.cam.distance = 2.2
            viewer.cam.lookat[:] = [0, 0, 0.45]
            viewer.cam.azimuth = 135
            viewer.cam.elevation = -20
            while viewer.is_running():
                elapsed = time.monotonic() - start
                if args.duration and elapsed >= args.duration:
                    break
                sample = baseline.copy() if args.demo else read_sample(port, ids)
                if args.demo:
                    sample[JOINT_IDS[args.demo_joint - 1]] += 180 * math.sin(elapsed)
                    sample[args.gripper_id] += 600 * math.sin(elapsed)
                target = map_joint_targets(sample, baseline, args.signs, limits)
                with viewer.lock():
                    data.qpos[addresses] = target
                    ratio = (sample[args.gripper_id] - args.gripper_closed) / (args.gripper_open - args.gripper_closed)
                    opening = np.clip(ratio, 0.0, 1.0) * 0.04
                    data.qpos[finger_addresses] = opening
                    mujoco.mj_forward(model, data)
                viewer.sync()
                if args.demo:
                    time.sleep(0.02)
    finally:
        if port is not None:
            port.close()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nStopped.")
