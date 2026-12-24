#!/usr/bin/env python3
"""The control loop with a fake robot: replay a recorded simulation and compare the targets.

    python3 example_loop.py --motion C02

traces/<motion>.npz holds the sensor values of one simulated trial (hold the first pose, play the clip,
go back to the first pose and hold it) and the motor targets the deploy code gave. This script feeds the same sensor values
through TrackingPolicy and checks that it gives the same targets. Use it to check the installation and
the cycle time on the robot computer. Replace the three marked places with real robot I/O.
"""

from __future__ import annotations

import argparse
import time
from pathlib import Path

import numpy as np

from tracking_runner import TrackingPolicy

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--motion", default="C02")
parser.add_argument("--folder", type=Path, default=Path(__file__).resolve().parent)
args = parser.parse_args()

pol = TrackingPolicy.from_files(args.folder, args.motion)
print(f"self-test: network differs from the stored pairs by {pol.self_test(args.folder):.2e} (tolerance 1e-4)")
trace = np.load(args.folder / "traces" / f"{args.motion}.npz")
names = [str(n) for n in trace["motor_names"]]
assert names == pol.motor_names
hold_start_steps = int(trace["hold_start_steps"])

# REAL ROBOT (1): move the motors slowly to pol.start_pose before this point.
print("start pose [rad]:", {n: round(v, 3) for n, v in pol.start_pose.items()})

pol.reset(trace["quat"][0])  # REAL ROBOT (2): give the present IMU quaternion (w, x, y, z)
worst, times = 0.0, []
for i in range(len(trace["quat"])):
    if i == hold_start_steps:
        pol.start()  # on the robot: when the operator gives the start signal
    t0 = time.perf_counter()
    targets = pol.inference(
        gyro=trace["gyro"][i],                              # REAL ROBOT (3): the four sensor values of this cycle,
        quat_wxyz=trace["quat"][i],                         # then send `targets` to the motors
        joint_pos=dict(zip(names, trace["motor_pos"][i])),
        joint_vel=dict(zip(names, trace["motor_vel"][i])),
    )
    times.append(time.perf_counter() - t0)
    worst = max(worst, float(np.abs(np.array([targets[n] for n in names]) - trace["target"][i]).max()))
    if i % 50 == 0:
        print(f"t = {i * 0.02:5.1f} s  phase {pol.phase:10s} clip frame {pol.frame:4d}/{pol.num_frames - 1}")

times_ms = 1000.0 * np.array(times)
print(f"{len(times)} cycles. inference time: median {np.median(times_ms):.2f} ms, max {times_ms.max():.2f} ms (budget 20 ms)")
print(f"largest target difference from the recorded trace: {worst:.2e} rad (tolerance 1e-4)")
if worst > 1e-4:
    raise SystemExit("FAIL: targets differ from the trace")
print("PASS")
