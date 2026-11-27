#!/usr/bin/env python3
"""Offline U-Arm to FR3 target preview. No ROS, serial or robot commands.

This is a test prototype, not a robot controller or safety function. Input is
JSON lines with t, raw (IDs 0..6), q (FR3 joint1..7), enabled, and fresh.
Each JSON output is a hypothetical target or a stopped status.
"""
import json
import math
import sys

SIGNS = (1, 1, 1, -1, 1, 1, 1)
SCALE = math.radians(270) / 2000  # simulation assumption; not calibrated
LOWER = (-2.7437, -1.7837, -2.9007, -3.0421, -2.8065, 0.5445, -3.0159)
UPPER = (2.7437, 1.7837, 2.9007, -0.1518, 2.8065, 4.5169, 3.0159)


class OfflineBridge:
    def __init__(self, max_gap=0.5):
        self.max_gap = max_gap
        self.reference = None
        self.last_time = None
        self.rearm_required = False

    def stop(self, reason):
        self.reference = None
        self.rearm_required = True
        return {"status": "stopped", "reason": reason, "target": None}

    def step(self, sample):
        try:
            t, raw, q = sample["t"], sample["raw"], sample["q"]
            enabled, fresh = sample["enabled"], sample["fresh"]
            if type(enabled) is not bool or type(fresh) is not bool:
                raise ValueError("flags must be boolean")
            if type(t) not in (int, float) or not math.isfinite(t):
                raise ValueError("invalid time")
            if not isinstance(raw, list) or not isinstance(q, list) or len(raw) != 7 or len(q) != 7:
                raise ValueError("expected seven raw and seven q values")
            if any(type(x) not in (int, float) or not math.isfinite(x) for x in raw + q):
                raise ValueError("non-finite input")
        except (KeyError, TypeError, ValueError) as exc:
            return self.stop("invalid input: " + str(exc))
        previous = self.last_time
        self.last_time = t
        if previous is not None and (t <= previous or t - previous > self.max_gap):
            return self.stop("timestamp discontinuity or stale input")
        if not fresh:
            return self.stop("input or state unavailable")
        if not enabled:
            self.reference = None
            self.rearm_required = False
            return {"status": "disabled", "target": None}
        if self.rearm_required:
            return {"status": "stopped", "reason": "release enable before rearming", "target": None}
        if self.reference is None:
            self.reference = (tuple(raw), tuple(q))
        raw0, q0 = self.reference
        target = [q0[i] + SIGNS[i] * (raw[i] - raw0[i]) * SCALE for i in range(7)]
        if any(not LOWER[i] < target[i] < UPPER[i] for i in range(7)):
            return self.stop("hypothetical target outside model limits")
        return {"status": "preview", "target": target}


def main():
    bridge = OfflineBridge()
    for line in sys.stdin:
        try:
            sample = json.loads(line)
            if not isinstance(sample, dict):
                raise ValueError("expected JSON object")
            result = bridge.step(sample)
        except (ValueError, TypeError) as exc:
            result = bridge.stop("invalid JSON: " + str(exc))
        print(json.dumps(result, allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
