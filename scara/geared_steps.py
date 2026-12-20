#!/usr/bin/env python3
"""geared_steps.py - step-response sweep for one joint (written for the 10:1 geared shoulder).
  python scara/geared_steps.py PORT --a 1024 --b 3072 --p 32,64,128 [--kpr 0] [--damp 0]
      [--speed 0] [--accel 0] [--tl 1000] [--hold 1.5] [--csv out.csv]
For each P (reg 21; kp = 0.0625*2**KpRange*P /s): torque on at A, settle, move A->B->A, logging
Present Position as fast as USB allows. Reports per move: rise time (10-90 %), overshoot (counts),
settle time into +-tol, final error, and hold peak-peak over the last 0.5 s. Torque is cut on exit,
on any read failure, on a fault bit, or if position leaves [min(A,B)-margin, max(A,B)+margin].
Counts are MOTOR counts (4096/rev); output angle = counts/4096*360/ratio.
"""
import argparse, csv, sys, time, os
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "firmware", "tools"))
from sts_cli import Bus  # noqa: E402


def sm(v, b=15):
    return -(v & ((1 << b) - 1)) if v & (1 << b) else v


ap = argparse.ArgumentParser()
ap.add_argument("port"); ap.add_argument("--id", type=int, default=1)
ap.add_argument("--baud", type=int, default=115200)
ap.add_argument("--a", type=int, default=1024); ap.add_argument("--b", type=int, default=3072)
ap.add_argument("--p", default="32"); ap.add_argument("--kpr", type=int, default=0)
ap.add_argument("--damp", type=int, default=0)
ap.add_argument("--speed", type=int, default=0); ap.add_argument("--accel", type=int, default=0)
ap.add_argument("--tl", type=int, default=1000); ap.add_argument("--hold", type=float, default=1.5)
ap.add_argument("--tol", type=int, default=3); ap.add_argument("--margin", type=int, default=400)
ap.add_argument("--ratio", type=float, default=10.0); ap.add_argument("--csv", default="")
a = ap.parse_args()
bus = Bus(a.port, a.baud); bus.s.timeout = 0.002; ID = a.id
lo, hi = min(a.a, a.b) - a.margin, max(a.a, a.b) + a.margin  # noqa
rows = []


def w8(addr, v): bus.write(ID, addr, [v & 0xFF])
def w16(addr, v): bus.write(ID, addr, [v & 0xFF, (v >> 8) & 0xFF])


def rpos():
    try: d = bus.read(ID, 56, 2)
    except IOError: return None
    return None if not d or len(d) < 2 else sm(d[0] | d[1] << 8)


def off():
    for _ in range(3):
        try: w8(40, 0)
        except Exception: pass


def log_until(goal, secs, tag, p):
    t0 = time.time(); out = []; miss = 0
    while time.time() - t0 < secs:
        x = rpos()
        if x is None:
            miss += 1
            if miss > 3: raise RuntimeError("lost reads")
            continue
        miss = 0
        t = time.time() - t0; out.append((t, x)); rows.append((p, tag, goal, round(t, 4), x))
        if not lo <= x <= hi: raise RuntimeError(f"out of window: {x}")
    return out


def metrics(tr, start, goal):
    d = goal - start; s = 1 if d > 0 else -1
    def first(frac):
        for t, x in tr:
            if s * (x - start) >= frac * abs(d): return t
        return None
    t10, t90 = first(0.1), first(0.9)
    over = max(s * (x - goal) for _, x in tr)
    settle = None
    for i in range(len(tr) - 1, -1, -1):
        if abs(tr[i][1] - goal) > a.tol: settle = tr[i + 1][0] if i + 1 < len(tr) else None; break
    else: settle = 0.0
    tail = [x for t, x in tr if t > tr[-1][0] - 0.5]
    return dict(rise=(t90 - t10) if t10 is not None and t90 is not None else None, over=over,
                settle=settle, err=tr[-1][1] - goal, pp=max(tail) - min(tail), n=len(tr))


def f(v, fmt): return "  -  " if v is None else format(v, fmt)


try:
    w8(55, 0)                                  # unlock EEPROM (P is EEPROM-class)
    w8(232, a.kpr); w8(74, a.damp); w8(72, 0)          # Field_Lead_ms 0: 30 ms default runs away above ~700 c/s
    w16(46, a.speed); w8(41, a.accel); w16(48, a.tl)
    p0 = rpos()
    if p0 is None: raise RuntimeError("no position")
    lo, hi = min(lo, p0 - a.margin), max(hi, p0 + a.margin)
    w16(42, p0); w8(40, 1); time.sleep(0.3)
    w16(42, a.a); log_until(a.a, 2.5, "pre", 0)
    lo, hi = min(a.a, a.b) - a.margin, max(a.a, a.b) + a.margin
    print(f"{'P':>4} {'kp/s':>6} {'move':>9} {'rise s':>7} {'over':>5} {'settle s':>8} {'err':>4} {'pp':>3} {'Hz':>4}")
    for p in [int(x) for x in a.p.split(",")]:
        w8(21, p); kp = 0.0625 * 2 ** a.kpr * p
        time.sleep(0.3)
        for start, goal in ((a.a, a.b), (a.b, a.a)):
            w16(42, goal); tr = log_until(goal, a.hold + abs(goal - start) / 2000, f"{start}->{goal}", p)
            m = metrics(tr, start, goal)
            hz = m["n"] / tr[-1][0]
            print(f"{p:4d} {kp:6.1f} {start:4d}>{goal:<4d} {f(m['rise'],'7.3f')} {m['over']:5d} "
                  f"{f(m['settle'],'8.3f')} {m['err']:4d} {m['pp']:3d} {hz:4.0f}", flush=True)
            d = bus.read(ID, 65, 1)
            if d and d[0]: raise RuntimeError(f"Servo_Status 0x{d[0]:02x}")
except KeyboardInterrupt:
    print("ctrl-c")
except Exception as e:
    print("ABORT:", e)
finally:
    off()
    try: w8(21, 32); w8(232, 0); w8(74, 0); w8(72, 0); w8(55, 1)
    except Exception: pass
    if a.csv:
        with open(a.csv, "w", newline="") as fh:
            c = csv.writer(fh); c.writerow(["P", "move", "goal", "t", "pos"]); c.writerows(rows)
    print("torque off; P restored to 32, KpRange 0, Damp 0")
