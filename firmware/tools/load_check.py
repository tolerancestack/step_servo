"""Torque headroom on a linear axis: full-stroke moves at given speeds, logging Present_Load (reg 60;
firmware maps loop following error to 0..1000, 1000 = error >= 1 full step = field at its torque clamp)
and speed. Reports, per move, the share of cruise time at |load| >= 950 and the median load.
  python load_check.py PORT [--speeds 1500 2000] [--accel 40]"""
import argparse, sys, time
import numpy as np
from sts_cli import Bus, sm_decode

ap = argparse.ArgumentParser()
ap.add_argument("port"); ap.add_argument("--id", type=int, default=1)
ap.add_argument("--speeds", type=int, nargs="+", default=[1500, 2000]); ap.add_argument("--accel", type=int, default=40)
ap.add_argument("--mm-per-rev", type=float, default=40.0); ap.add_argument("--tl", type=int, default=1000)
a = ap.parse_args(); b = Bus(a.port, 1_000_000); I = a.id
LO, HI = b.u16(I, 9), b.u16(I, 11); MM = a.mm_per_rev * b.u16(I, 37) / 100 / 4096
A, B = LO + 80, HI - 80


def off(msg):
    b.write(I, 40, [0]); print("TORQUE OFF:", msg); sys.exit(1)


def move(tgt, timeout):
    b.w16(I, 42, tgt); t0 = time.time(); R = []
    while time.time() - t0 < timeout:
        d = b.read(I, 56, 6)                                        # pos, speed, load
        p = d[0] | d[1] << 8; ld = sm_decode(d[4] | d[5] << 8, 10)
        R.append((time.time() - t0, p * MM, ld))
        if abs(p - tgt) <= 3: return np.array(R), True
        time.sleep(0.004)
    return np.array(R), False


try:
    b.w16(I, 48, a.tl); b.write(I, 73, [0]); b.w16(I, 46, 600); b.write(I, 41, [a.accel])
    b.w16(I, 42, b.u16(I, 56)); b.write(I, 40, [1]); time.sleep(0.6); move(A, 12)
    for sp in a.speeds:
        b.w16(I, 46, sp)
        for tgt, lab in ((B, "+"), (A, "-")):
            R, ok = move(tgt, (B - A) / sp * 2.5 + 2)
            t, x, ld = R.T; v = np.abs(np.gradient(x, t))
            cruise = (np.abs(x - x[0]) > 25) & (np.abs(x - x[-1]) > 25)   # away from the ends of the move
            lc = np.abs(ld[cruise]) if cruise.any() else np.abs(ld)
            print(f"speed {sp} ({sp * MM:4.0f} mm/s) {lab}: {'ok' if ok else 'TIMEOUT'} {t[-1]:.2f} s, cruise v median {np.median(v[cruise]) if cruise.any() else 0:4.0f} mm/s, "
                  f"|load| median {np.median(lc):4.0f}, p90 {np.percentile(lc, 90):4.0f}, at >=950 {100 * np.mean(lc >= 950):3.0f}% of cruise", flush=True)
            time.sleep(0.4)
    b.write(I, 40, [0]); print("done, torque off")
except KeyboardInterrupt:
    off("Ctrl-C")
except Exception as ex:
    off(repr(ex))
