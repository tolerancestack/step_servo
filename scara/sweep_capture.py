#!/usr/bin/env python3
"""sweep_capture.py - torque OFF; you sweep the pin by hand over the WHOLE table while this
logs the pusher state + camera frames, in the same CSV/AVI format as run_policy.py.
Feed the output dir to analysis_20261207/joint_fit_1207.py to measure the elbow/shoulder
offset vs the training data. Wide coverage is the point: a camera shift moves every pin
position the same way, a joint offset doesn't, so covering the table separates the two.

  python sweep_capture.py --port /dev/cu.usbmodem5B910313081 --seconds 60
Writes /tmp/scara_sweep_<time>/scara_policy_sweep.{csv,avi}. Restart Camo first.
"""
import argparse
import csv
import os
import time

import cv2

from common import DEFAULT_CAMERA, Camera, add_port_args, config_from_args
from robot import ScaraArm

ap = argparse.ArgumentParser()
add_port_args(ap)
ap.add_argument("--camera", type=int, default=DEFAULT_CAMERA)
ap.add_argument("--seconds", type=float, default=60.0)
ap.add_argument("--hz", type=float, default=10.0)
a = ap.parse_args()

out = time.strftime("/tmp/scara_sweep_%Y%m%d_%H%M%S")
os.makedirs(out)
arm = ScaraArm(config_from_args(a))
arm.connect()
arm.torque(False)
cam = Camera(a.camera)
vid = cv2.VideoWriter(os.path.join(out, "scara_policy_sweep.avi"), cv2.VideoWriter_fourcc(*"MJPG"), a.hz, (640, 360))
f = open(os.path.join(out, "scara_policy_sweep.csv"), "w", newline="")
log = csv.writer(f)
log.writerow(["t", "x", "y"])
print(f"torque OFF. Sweep the pin slowly over the whole table for {a.seconds:.0f} s (Ctrl-C stops).")
t0 = time.time()
try:
    while time.time() - t0 < a.seconds:
        tick = time.time()
        x, y = arm.pusher_xy()
        _, bgr, age = cam.latest()
        log.writerow([f"{tick - t0:.3f}", f"{x:.1f}", f"{y:.1f}"])
        vid.write(cv2.resize(bgr, (640, 360)))
        print(f"\r t {tick - t0:5.1f}  pin x={x:6.1f} y={y:6.1f}  frame age {age:.2f}s ", end="", flush=True)
        time.sleep(max(0.0, 1.0 / a.hz - (time.time() - tick)))
except KeyboardInterrupt:
    pass
finally:
    vid.release()
    f.close()
    arm.disconnect()
    cam.close()
print("\nsaved", out)
