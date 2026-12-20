#!/usr/bin/env python3
"""set_elbow_offset.py - shift the elbow calibration by DEG degrees (camera-based recal).

DEG = the elbow offset joint_fit_1207.py reports for a run/sweep (actual = logged + DEG).
Elbow sign is -1 and Present = Actual - Homing_Offset, so +DEG means Homing_Offset += DEG*4096/360.
Torque goes OFF. Writes the board (EEPROM, Lock-gated) and scara_calibration.json together
(backup .bak_<date> first), then prints the joint readout so you can sanity-check it.

  python set_elbow_offset.py --port /dev/cu.usbmodem5B910313081 --deg 7.0          # dry run
  python set_elbow_offset.py --port /dev/cu.usbmodem5B910313081 --deg 7.0 --apply
"""
import argparse
import json
import math
import shutil
import time

from common import add_port_args, config_from_args
from kinematics import fk
import robot as R

ap = argparse.ArgumentParser()
add_port_args(ap)
ap.add_argument("--deg", type=float, required=True)
ap.add_argument("--apply", action="store_true")
a = ap.parse_args()

cal = json.loads(R.CAL_PATH.read_text())
old = cal["homing_offset"]["elbow"]
d = round(a.deg * 4096 / 360) * (-cal["sign"]["elbow"])   # sign -1 -> +counts for +deg
new = old + d
print(f"elbow Homing_Offset {old} -> {new} ({d:+d} counts = {d * 360 / 4096 * -cal['sign']['elbow']:+.2f} deg)")
if abs(new) > 2047:
    raise SystemExit("out of range for the 11-bit sign-magnitude register")

arm = R.ScaraArm(config_from_args(a))
arm._check_offsets = lambda: None
arm.connect()
try:
    arm.torque(False)
    q = arm.joint_angles()
    print("before: shoulder %+.1f elbow %+.1f deg -> pin (%.0f, %.0f)" % (*map(math.degrees, q), *fk(arm.g, *q)))
    if not a.apply:
        print("dry run; add --apply to write")
        raise SystemExit
    shutil.copy(R.CAL_PATH, str(R.CAL_PATH) + time.strftime(".bak_%Y%m%d_%H%M%S"))
    bus, j = next((b, j) for b in arm.buses.values() for j in b.motors if j == "elbow")
    bus.write("Lock", j, 0, normalize=False)
    bus.write("Homing_Offset", j, new, normalize=False)
    bus.write("Lock", j, 1, normalize=False)
    live = bus.read("Homing_Offset", j, normalize=False)
    if live != new:
        raise SystemExit(f"readback {live} != {new}; calibration file NOT changed")
    cal["homing_offset"]["elbow"] = new
    R.CAL_PATH.write_text(json.dumps(cal, indent=2))
    arm.cal = R.Calibration(cal["homing_offset"], cal["sign"])
    q = arm.joint_angles()
    print("after:  shoulder %+.1f elbow %+.1f deg -> pin (%.0f, %.0f)" % (*map(math.degrees, q), *fk(arm.g, *q)))
    print("saved", R.CAL_PATH)
finally:
    arm.disconnect()
