#!/usr/bin/env python3
"""enable_trials.py - does move behaviour depend on the enable instance?
  python scara/enable_trials.py PORT [--n 6] [--a 300] [--b 1500] [--lo 0] [--hi 1800]
Per trial: torque off 0.5 s, torque on in place (goal = present), wait 0.5 s, A, B, A at the
firmware default speed/accel. Logs position, reports per-move peak speed and overshoot.
Torque is cut at once if position leaves [lo, hi] (checked from the first sample, setup included),
on lost reads, or on any Servo_Status bit.
"""
import argparse, csv, os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "firmware", "tools"))
from sts_cli import Bus  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("port"); ap.add_argument("--id", type=int, default=1)
ap.add_argument("--n", type=int, default=6)
ap.add_argument("--a", type=int, default=300); ap.add_argument("--b", type=int, default=1500)
ap.add_argument("--lo", type=int, default=0); ap.add_argument("--hi", type=int, default=1800)
ap.add_argument("--tl", type=int, default=1000); ap.add_argument("--secs", type=float, default=2.5)
ap.add_argument("--csv", default="scara/enable_trials.csv")
ap.add_argument("--lead", type=int, default=0, help="Field_Lead_ms reg 72 (firmware default 30)")
a = ap.parse_args()
bus = Bus(a.port, 115200); bus.s.timeout = 0.002; ID = a.id
rows = []


def w8(r, v): bus.write(ID, r, [v & 0xFF])
def w16(r, v): bus.write(ID, r, [v & 0xFF, (v >> 8) & 0xFF])


def rpos():
    try: d = bus.read(ID, 56, 2)
    except IOError: return None
    v = d[0] | d[1] << 8
    return -(v & 0x7FFF) if v & 0x8000 else v


def off():
    for _ in range(3):
        try: w8(40, 0)
        except Exception: pass


def run(trial, tag, goal, secs):
    if goal is not None: w16(42, goal)
    t0 = time.time(); tr = []; miss = 0
    while time.time() - t0 < secs:
        x = rpos()
        if x is None:
            miss += 1
            if miss > 3: raise RuntimeError("lost reads")
            continue
        miss = 0; t = time.time() - t0; tr.append((t, x)); rows.append((trial, tag, goal, round(t, 4), x))
        if not a.lo <= x <= a.hi: raise RuntimeError(f"left window: {x} ({tag})")
    st = bus.read(ID, 65, 1)[0]
    if st: raise RuntimeError(f"Servo_Status 0x{st:02x} ({tag})")
    return tr


def stats(tr, start, goal):
    s = 1 if goal > start else -1
    v = [abs(tr[i + 6][1] - tr[i][1]) / (tr[i + 6][0] - tr[i][0]) for i in range(len(tr) - 6)]
    over = max(s * (x - goal) for _, x in tr)
    return int(max(v)) if v else 0, over, tr[-1][1] - goal


try:
    w8(55, 0); w16(46, 0); w8(41, 0); w16(48, a.tl); w8(74, 0); w8(21, 32); w8(232, 0); w8(72, a.lead)
    p0 = rpos()
    if p0 is None or not a.lo <= p0 <= a.hi:
        raise RuntimeError(f"start position {p0} outside window [{a.lo},{a.hi}] - turn the coupling into range")
    print(f"{'trial':>5} {'move':>11} {'peak c/s':>8} {'over':>5} {'err':>4}")
    for k in range(1, a.n + 1):
        off(); time.sleep(0.5)
        x = rpos(); w16(42, x); w8(40, 1)
        run(k, "enable", None, 0.5)
        prev = x
        for g in (a.a, a.b, a.a):
            tr = run(k, f"{prev}->{g}", g, a.secs)
            pk, ov, er = stats(tr, prev, g)
            print(f"{k:5d} {prev:5d}>{g:<5d} {pk:8d} {ov:5d} {er:4d}", flush=True)
            prev = g
except KeyboardInterrupt:
    print("ctrl-c")
except Exception as e:
    print("ABORT:", e)
finally:
    off()
    try: w8(55, 1)
    except Exception: pass
    with open(a.csv, "w", newline="") as fh:
        c = csv.writer(fh); c.writerow(["trial", "move", "goal", "t", "pos"]); c.writerows(rows)
    print("torque off")
