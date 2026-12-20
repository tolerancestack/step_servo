#!/usr/bin/env python3
"""sim_check.py — exercise robot.py + kinematics against two virtual servos.

  (cd ../firmware && make sim)
  ../firmware/build/sim_pty 1 &   ../firmware/build/sim_pty 2 &     # note the two /dev/ttysNNN
  python sim_check.py /dev/ttysA /dev/ttysB

The "turn the joint CCW by hand" calibration step is faked by driving the virtual
joint 30 deg with torque, then releasing it (the sim holds position when limp).
Use --flip-elbow to fake an elbow motor mounted the other way round.
"""
import argparse
import json
import math
import time

import robot as R
from kinematics import fk

ap = argparse.ArgumentParser()
ap.add_argument("shoulder_port")
ap.add_argument("elbow_port")
ap.add_argument("--flip-elbow", action="store_true")
a = ap.parse_args()

R.CAL_PATH = R.HERE / "sim_calibration.json"
if R.CAL_PATH.exists():
    R.CAL_PATH.unlink()
cfg = R.ScaraConfig(ports={"shoulder": a.shoulder_port, "elbow": a.elbow_port}, baud=115200)
arm = R.ScaraArm(cfg)
arm.connect()
arm.configure()

# put the virtual arm somewhere arbitrary (not straight) first
for j, raw in (("shoulder", 3000), ("elbow", 900)):
    b = arm.joint_bus[j]
    b.write("Goal_Position", j, raw, normalize=False)
    b.enable_torque(j)
time.sleep(1.5)
arm.torque(False)

physical_ccw = {"shoulder": +1, "elbow": -1 if a.flip_elbow else +1}   # counts per CCW, "hardware truth"


def fake_hand(prompt):
    print("   >", prompt.split(",")[0])
    for j in R.JOINTS:
        if j.upper() in prompt:
            b = arm.joint_bus[j]
            now = b.read("Present_Position", j, normalize=False)
            b.write("Goal_Position", j, now + physical_ccw[j] * 341, normalize=False)   # 30 deg
            b.enable_torque(j)
            time.sleep(1.0)
            b.disable_torque(j)
            return ""
    return ""


cal = arm.calibrate(ask=fake_hand)
assert cal.sign == physical_ccw, f"direction detect wrong: {cal.sign} vs {physical_ccw}"
print("PASS direction detection", cal.sign)

# calibration left both joints 30 deg CCW of straight. FK must say so.
q = arm.joint_angles()
print("joints after cal: %.1f, %.1f deg (expect ~30, ~30)" % tuple(map(math.degrees, q)))
assert all(abs(math.degrees(v) - 30) < 2 for v in q)

arm.engage()
worst = 0.0
for (x, y) in [(230, 0), (250, 120), (150, -150), (80, 60), (330, 50), (500, 0), (10, 0), (230, 0)]:
    arm.move_to(x, y, speed_mm_s=200)
    time.sleep(0.6)
    tx, ty = arm.target_xy
    mx, my = arm.pusher_xy()
    err = math.hypot(mx - tx, my - ty)
    worst = max(worst, err)
    print("asked (%4d,%4d) -> target (%6.1f,%6.1f)  measured (%6.1f,%6.1f)  err %.2f mm"
          % (x, y, tx, ty, mx, my, err))
arm.torque(False)
lim = {j: (arm.joint_bus[j].read("Min_Position_Limit", j, normalize=False),
           arm.joint_bus[j].read("Max_Position_Limit", j, normalize=False)) for j in R.JOINTS}
print("firmware limits", lim, "| cal file:", json.loads(R.CAL_PATH.read_text())["sign"])
arm.disconnect()
print("PASS" if worst < 2.0 else "FAIL", "worst tracking error %.2f mm" % worst)
