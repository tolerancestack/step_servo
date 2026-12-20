"""Filmable linear-actuator demo for a step_servo node configured with set_stroke.py.
Phases: slow full-stroke sweep, fast point-to-point moves, then a hold (push the carriage, it comes back).
  python linear_demo.py PORT [--phases sweep points hold] [--hold-s 15] [--mm-per-rev 40]"""
import argparse, sys, time
from sts_cli import Bus, sm_decode

ap = argparse.ArgumentParser()
ap.add_argument("port"); ap.add_argument("--id", type=int, default=1)
ap.add_argument("--phases", nargs="+", default=["sweep", "points", "hold"])
ap.add_argument("--hold-s", type=float, default=15.0)
ap.add_argument("--mm-per-rev", type=float, default=40.0)
ap.add_argument("--tl", type=int, default=1000)
a = ap.parse_args(); b = Bus(a.port, 1_000_000); I = a.id
LO, HI = b.u16(I, 9), b.u16(I, 11); RATIO = b.u16(I, 37) / 100
MM = a.mm_per_rev * RATIO / 4096                     # mm per count
mid = (LO + HI) // 2; m = 60                         # stay 60 counts inside the soft limits


def pos(): return b.u16(I, 56)
def mm(c): return (c - mid) * MM


def profile(speed, accel):
    b.w16(I, 46, speed); b.write(I, 41, [accel])


def off(msg):
    b.write(I, 40, [0]); print("TORQUE OFF:", msg); sys.exit(1)


def move(tgt, timeout=8.0, tol=3):
    b.w16(I, 42, tgt); t0 = time.time()
    while time.time() - t0 < timeout:
        p = pos()
        if b.read(I, 40, 1)[0] == 0: off(f"firmware dropped torque at {p}")
        if abs(p - tgt) <= tol: return time.time() - t0
        time.sleep(0.02)
    off(f"move to {tgt} timed out at {pos()}")


try:
    b.w16(I, 48, a.tl); b.w16(I, 42, pos()); profile(300, 20)
    b.write(I, 40, [1]); time.sleep(0.6)
    print(f"stroke {LO}..{HI} counts, {MM:.3f} mm/count, mid {mid}", flush=True)
    move(mid); time.sleep(0.5)
    if "sweep" in a.phases:
        profile(400, 20)                                 # ~31 mm/s at 40 mm/rev, 8:1
        for tgt in (LO + m, HI - m, mid):
            dt = move(tgt, timeout=20)
            print(f"sweep -> {mm(tgt):+6.1f} mm  ({dt:.1f} s, at {mm(pos()):+6.1f})", flush=True)
            time.sleep(0.6)
    if "points" in a.phases:
        profile(1500, 100)                               # ~117 mm/s, 10000 counts/s^2
        span = (HI - LO) / 2 - m
        for f in (0.5, -0.5, 0.9, -0.2, 0.2, -0.9, 0.0):
            tgt = int(mid + f * span); dt = move(tgt)
            time.sleep(0.15); p = pos()
            print(f"point -> {mm(tgt):+6.1f} mm  in {dt:.2f} s, settled at {mm(p):+6.1f} mm (err {(p - tgt) * MM:+.2f} mm)", flush=True)
            time.sleep(0.6)
    if "hold" in a.phases:
        profile(600, 30); move(mid)
        print(f"HOLD at mid for {a.hold_s:.0f} s: push the carriage, it should return", flush=True)
        t0 = time.time(); worst = 0; last = 0
        while time.time() - t0 < a.hold_s:
            p = pos(); e = (p - mid) * MM; worst = max(worst, abs(e))
            if b.read(I, 40, 1)[0] == 0: off(f"firmware dropped torque (pushed {e:+.1f} mm)")
            if time.time() - last > 0.5:
                print(f"  error {e:+6.2f} mm   (max pushed {worst:.1f} mm)", flush=True); last = time.time()
            time.sleep(0.02)
        print(f"hold done: max displacement {worst:.1f} mm, final error {(pos() - mid) * MM:+.2f} mm")
    b.write(I, 40, [0]); print("done, torque off")
except KeyboardInterrupt:
    off("Ctrl-C")
except Exception as ex:
    off(repr(ex))
