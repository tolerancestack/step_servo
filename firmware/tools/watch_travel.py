"""Torque-off travel logger: slide the axis by hand; logs unwrapped raw encoder (motor revs) + Present_Position.
  python watch_travel.py PORT [--id 1] [--seconds 60] [--log /tmp/travel.csv]"""
import argparse, time
from sts_cli import Bus

ap = argparse.ArgumentParser()
ap.add_argument("port"); ap.add_argument("--id", type=int, default=1)
ap.add_argument("--seconds", type=float, default=60); ap.add_argument("--log", default="/tmp/travel.csv")
a = ap.parse_args()
b = Bus(a.port, 1_000_000); I = a.id
b.write(I, 40, [0])                                      # torque off
f = open(a.log, "w"); f.write("t,raw,revs,present\n")
last = None; turns = 0; t0 = time.time(); lo = hi = None; lastp = 0
while time.time() - t0 < a.seconds:
    raw = b.u16(I, 75); pres = b.u16(I, 56)
    if last is not None:
        d = raw - last
        if d > 8192: turns -= 1
        elif d < -8192: turns += 1
    last = raw
    revs = turns + raw / 16384.0
    lo = revs if lo is None else min(lo, revs); hi = revs if hi is None else max(hi, revs)
    t = time.time() - t0
    f.write(f"{t:.3f},{raw},{revs:.4f},{pres}\n")
    if t - lastp > 1.0:
        print(f"t {t:4.1f}s  revs {revs:+8.3f}  present {pres:4d}   range {lo:+.3f}..{hi:+.3f} ({hi - lo:.3f} revs)", flush=True)
        lastp = t
    time.sleep(0.01)
f.close()
print(f"DONE: travel {hi - lo:.3f} motor revs (min {lo:+.3f}, max {hi:+.3f})")
