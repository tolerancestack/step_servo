#!/usr/bin/env python3
"""lerobot_homing_check.py — run LeRobot's calibration homing step against one servo.

set_half_turn_homings() relies on Present_Position = Actual - Homing_Offset (sign-
magnitude bit 11). If our firmware had the sign backwards, present would not land on
2047. Read-only apart from Homing_Offset / position limits (restored to 0 / 0..4095).

  python lerobot_homing_check.py PORT [--id 1] [--baud 115200 for sim_pty]
"""
import argparse
from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus

ap = argparse.ArgumentParser()
ap.add_argument("port")
ap.add_argument("--id", type=int, default=1)
ap.add_argument("--baud", type=int, default=1000000)
a = ap.parse_args()

bus = FeetechMotorsBus(a.port, {"j": Motor(a.id, "sts3215", MotorNormMode.RANGE_M100_100)})
bus.port_handler.baudrate = a.baud
bus.connect()
bus.disable_torque()
before = bus.sync_read("Present_Position", normalize=False)["j"]
offs = bus.set_half_turn_homings()
after = bus.sync_read("Present_Position", normalize=False)["j"]
print("present before=%d  homing_offset written=%d  present after=%d" % (before, offs["j"], after))
bus.reset_calibration()
restored = bus.sync_read("Present_Position", normalize=False)["j"]
print("after reset_calibration present=%d" % restored)
bus.disconnect()
print("PASS" if abs(after - 2047) <= 1 and abs(restored - before) <= 1 else "FAIL")
