#!/usr/bin/env python3
"""guard_check.py — the 2026-11-07 column-crash scenarios, on two virtual servos.

  ../firmware/build/sim_pty 1 &  ../firmware/build/sim_pty 2 &
  python guard_check.py /dev/ttysA /dev/ttysB

1. Elbow bent the "other" way at startup: engage + hold must not swing the shoulder
   (old IK picked the mirror pose -> big shoulder move).
2. A target that maps to a far-away joint goal must be refused by the guard.
"""
import math
import sys
import time

import robot as R
from kinematics import counts_to_angle

R.CAL_PATH = R.HERE / "sim_calibration.json"
cfg = R.ScaraConfig(ports={"shoulder": sys.argv[1], "elbow": sys.argv[2]}, baud=115200)
arm = R.ScaraArm(cfg)
arm.connect()
arm.configure()
arm.cal = R.Calibration({"shoulder": 0, "elbow": 0}, {"shoulder": 1, "elbow": 1})

# pose: shoulder +40 deg, elbow -50 deg (bent clockwise = the side IK did NOT default to)
for j, deg in (("shoulder", 40), ("elbow", -50)):
    b = arm.joint_bus[j]
    b.write("Goal_Position", j, int(2048 + deg * 4096 / 360), normalize=False)
    b.enable_torque(j)
time.sleep(2.0)
arm.torque(False)
c0 = arm._read_counts()
print("start counts", c0, "elbow %+.0f deg" % math.degrees(counts_to_angle(c0["elbow"], 1)))

ok = True
arm.engage()
for _ in range(100):                       # 2 s of "stick at rest" at 50 Hz
    arm.command_xy(*arm.target_xy)
    time.sleep(0.02)
c1 = arm._read_counts()
d = {j: c1[j] - c0[j] for j in R.JOINTS}
print("1) after 2 s hold: moved", d, "| elbow side", arm.g.elbow_sign, "| guard trips", arm.guard_trips)
ok &= all(abs(v) < 15 for v in d.values()) and arm.g.elbow_sign == -1

# 2) a target whose IK solution is far from the current joints (other side of the arm)
x, y = arm.target_xy
before = arm._read_counts()
arm.command_xy(-x, -y)
time.sleep(1.0)
after = arm._read_counts()
d2 = {j: after[j] - before[j] for j in R.JOINTS}
print("2) far target: guard trips", arm.guard_trips, "moved", d2)
ok &= arm.guard_trips >= 1 and all(abs(v) < 15 for v in d2.values())

arm.torque(False)
arm.disconnect()
print("PASS" if ok else "FAIL")
