#!/usr/bin/env python3
"""geared_demo.py - short motion demo for one geared joint (joint units, 4096 per joint rev).
  python scara/geared_demo.py PORT [--center 2048] [--say]
Sweep +-45 deg, 10 deg clock ticks, fast +-30 deg snaps, then a streamed 50 Hz sine wave.
Torque is cut on exit, on lost reads, any Servo_Status bit, or > --guard joint units from center.
"""
import argparse, math, os, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "firmware", "tools"))
from sts_cli import Bus  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("port"); ap.add_argument("--id", type=int, default=1)
ap.add_argument("--center", type=int, default=2048); ap.add_argument("--guard", type=int, default=1150)
ap.add_argument("--say", action="store_true")
a = ap.parse_args()
bus = Bus(a.port, 115200); bus.s.timeout = 0.002; ID = a.id; C = a.center
DEG = 4096 / 360.0


def say(m):
    print(">>", m, flush=True)
    if a.say: subprocess.Popen(["say", m])


def w8(r, v): bus.write(ID, r, [v & 0xFF])
def w16(r, v): bus.write(ID, r, [v & 0xFF, (v >> 8) & 0xFF])


def pos():
    for _ in range(4):
        try:
            d = bus.read(ID, 56, 2); v = d[0] | d[1] << 8
            return -(v & 0x7FFF) if v & 0x8000 else v
        except IOError:
            pass
    raise RuntimeError("lost reads")


def check():
    p = pos()
    if abs(p - C) > a.guard: raise RuntimeError(f"guard: {p}")
    st = bus.read(ID, 65, 1)[0]
    if st: raise RuntimeError(f"Servo_Status 0x{st:02x}")
    return p


def goto(deg, wait):
    w16(42, int(round(C + deg * DEG))); t0 = time.time()
    while time.time() - t0 < wait: check(); time.sleep(0.01)


try:
    w16(48, 1000); w8(72, 0); w16(46, 0); w8(41, 0)
    p = pos(); w16(42, p); w8(40, 1); time.sleep(0.3)
    goto(0, 1.0)
    say("Sweep")
    for d in (45, -45, 45, 0): goto(d, 1.6)
    say("Clock")
    for k in range(1, 9): goto(10 * k - 40, 0.45)
    goto(0, 1.0)
    say("Snaps")
    w16(46, 1500); w8(41, 254)
    for d in (30, -30, 30, -30, 0): goto(d, 0.7)
    w16(46, 0); w8(41, 0)
    say("Wave")
    t0 = time.time(); amp = 40 * DEG; f = 0.5
    while (t := time.time() - t0) < 8.0:
        env = min(1.0, t / 1.5, (8.0 - t) / 1.5)
        w16(42, int(round(C + env * amp * math.sin(2 * math.pi * f * t))))
        check(); time.sleep(0.02)
    goto(0, 1.2)
    say("Done")
except KeyboardInterrupt:
    print("ctrl-c")
except Exception as e:
    print("ABORT:", e)
finally:
    for _ in range(3):
        try: w8(40, 0)
        except Exception: pass
    print("torque off")
