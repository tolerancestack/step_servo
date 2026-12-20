#!/usr/bin/env python3
"""calibrate.py — joint-zero + direction calibration for the Push-T SCARA.

Interactive (one go):
  python calibrate.py --port shoulder=/dev/cu.usbmodemA3,elbow=/dev/cu.usbmodemB3

Staged (each step is its own command; state kept in .cal_state.json):
  python calibrate.py --port ... --step zero          # arm held STRAIGHT OUT along +x
  python calibrate.py --port ... --step dir shoulder  # shoulder turned ~30 deg CCW (from above)
  python calibrate.py --port ... --step dir elbow     # elbow turned ~30 deg CCW
  python calibrate.py --port ... --step finish        # firmware limits + scara_calibration.json
  python calibrate.py --port ... --step check         # print joint angles + pusher x,y

Torque stays OFF throughout. Writes Homing_Offset + firmware angle limits into
each step_servo (persisted to its flash once torque is off).
"""
import argparse
import json
import math
from dataclasses import asdict

import robot as R
from common import add_port_args, config_from_args
from kinematics import fk

STATE = R.HERE / ".cal_state.json"

ap = argparse.ArgumentParser()
add_port_args(ap)
ap.add_argument("--step", nargs="+", metavar="STEP",
                help="zero | dir shoulder | dir elbow | finish | check")
a = ap.parse_args()

arm = R.ScaraArm(config_from_args(a))
# Calibration is exactly when the board offsets and the saved file disagree
# (after --step zero, until --step finish rewrites the file), so skip that guard here.
arm._check_offsets = lambda: None
arm.connect()
try:
    arm.configure()                                 # torque off, Lock 0, Return_Delay 0, ...
    if not a.step:
        arm.calibrate()
        a.step = ["check"]
    step = a.step[0]
    if step == "zero":
        offsets = {}
        for bus in arm.buses.values():
            offsets.update(bus.set_half_turn_homings())
        c0 = arm._read_counts()
        STATE.write_text(json.dumps({"homing_offset": offsets, "c0": c0, "sign": {}}))
        print("zeroed:", c0, "(expect ~2048 each); offsets", offsets)
    elif step == "dir":
        j = a.step[1]
        st = json.loads(STATE.read_text())
        d = arm._read_counts()[j] - st["c0"][j]
        if abs(d) < 100:
            raise SystemExit(f"{j}: only moved {d:+d} counts — turn it ~30 deg and re-run this step")
        st["sign"][j] = 1 if d > 0 else -1
        STATE.write_text(json.dumps(st))
        print(f"{j}: {d:+d} counts ({d * 360 / 4096:+.0f} deg) -> sign {st['sign'][j]:+d}")
    elif step == "finish":
        st = json.loads(STATE.read_text())
        missing = [j for j in R.JOINTS if j not in st["sign"]]
        if missing:
            raise SystemExit(f"direction not recorded yet for: {missing}")
        arm.cal = R.Calibration(st["homing_offset"], st["sign"])
        arm._write_angle_limits()
        R.CAL_PATH.write_text(json.dumps({**asdict(arm.cal), "geometry": asdict(arm.g)}, indent=2))
        STATE.unlink()
        print("saved", R.CAL_PATH)
    if a.step[0] in ("check", "finish") and R.CAL_PATH.exists():
        if arm.cal is None:
            d = json.loads(R.CAL_PATH.read_text())
            arm.cal = R.Calibration(d["homing_offset"], d["sign"])
        q = arm.joint_angles()
        x, y = fk(arm.g, *q)
        print("joints: shoulder %+.1f deg, elbow %+.1f deg -> pusher x=%.0f y=%.0f mm"
              % (math.degrees(q[0]), math.degrees(q[1]), x, y))
        print("(straight out along +x = (L1 + L2, 0), about (300, 0) on this build; swinging the whole arm CCW -> y goes positive)")
finally:
    arm.disconnect()
