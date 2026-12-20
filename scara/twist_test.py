#!/usr/bin/env python3
"""twist_test.py - hold stiffness vs P: torque on, hold, the operator twists the output by hand.
  python scara/twist_test.py PORT [--p 32,255] [--secs 10] [--say]
Per P: hold at the current position for --secs while logging Present Position; report the largest
deflection each way and, per release, the time to get back within +-3 counts. Torque cut on exit,
lost reads, any Servo_Status bit, or deflection > --abort counts.
"""
import argparse, csv, os, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "firmware", "tools"))
from sts_cli import Bus  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("port"); ap.add_argument("--id", type=int, default=1)
ap.add_argument("--p", default="32,255"); ap.add_argument("--kpr", type=int, default=0)
ap.add_argument("--secs", type=float, default=10.0); ap.add_argument("--tl", type=int, default=1000)
ap.add_argument("--abort", type=int, default=600); ap.add_argument("--say", action="store_true")
ap.add_argument("--csv", default="scara/twist_test.csv")
a = ap.parse_args()
bus = Bus(a.port, 115200); bus.s.timeout = 0.002; ID = a.id
rows = []


def say(msg):
    print(">>", msg, flush=True)
    if a.say: subprocess.Popen(["say", msg])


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


def releases(tr, hold, tol=3, min_dev=15):
    """each excursion beyond min_dev: peak deviation and time from peak back inside tol"""
    out = []; i = 0; n = len(tr)
    while i < n:
        if abs(tr[i][1] - hold) >= min_dev:
            j = i; pk = i
            while j < n and abs(tr[j][1] - hold) > tol:
                if abs(tr[j][1] - hold) > abs(tr[pk][1] - hold): pk = j
                j += 1
            back = tr[j][0] - tr[pk][0] if j < n else None
            out.append((tr[pk][1] - hold, back)); i = j + 1
        else:
            i += 1
    return out


try:
    w8(55, 0); w16(48, a.tl); w8(232, a.kpr); w8(74, 0)
    x = rpos(); w16(42, x); w8(40, 1); time.sleep(0.3)
    hold = rpos()
    for p in [int(v) for v in a.p.split(",")]:
        w8(21, p); kp = 0.0625 * 2 ** a.kpr * p
        say(f"P {p}. Twist now.")
        t0 = time.time(); tr = []; miss = 0
        while time.time() - t0 < a.secs:
            y = rpos()
            if y is None:
                miss += 1
                if miss > 3: raise RuntimeError("lost reads")
                continue
            miss = 0; t = time.time() - t0; tr.append((t, y)); rows.append((p, round(t, 4), y))
            if abs(y - hold) > a.abort: raise RuntimeError(f"deflection {y - hold} > {a.abort}")
        st = bus.read(ID, 65, 1)[0]
        if st: raise RuntimeError(f"Servo_Status 0x{st:02x}")
        say("Let go.")
        dev = [y - hold for _, y in tr]
        rel = releases(tr, hold)
        print(f"P {p:3d} (kp {kp:4.1f}/s): max +{max(dev)} / {min(dev)} counts "
              f"(+{max(dev) * 36 / 4096:.2f} / {min(dev) * 36 / 4096:.2f} deg output)  end {dev[-1]:+d}")
        for d, b in rel:
            print(f"      excursion {d:+5d} counts -> back within 3 in " + ("  -  (held at end)" if b is None else f"{b:.3f} s"))
        w16(42, hold); time.sleep(1.5)
except KeyboardInterrupt:
    print("ctrl-c")
except Exception as e:
    print("ABORT:", e)
finally:
    off()
    try: w8(21, 32); w8(55, 1)
    except Exception: pass
    with open(a.csv, "w", newline="") as fh:
        c = csv.writer(fh); c.writerow(["P", "t", "pos"]); c.writerows(rows)
    print("torque off, P restored to 32")
