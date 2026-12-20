#!/usr/bin/env python3
"""log_extents.py — torque OFF, log both joints while the arm is moved by hand.

Reads Present_Position from both boards at ~50 Hz, writes every sample to a CSV,
prints a 2 Hz status line with running min/max per joint and the pusher XY
(FK from scara_calibration.json). Ctrl-C to stop; prints a summary.

  python log_extents.py --port shoulder=/dev/cu.usbmodem14103,elbow=/dev/cu.usbmodem14203
"""
import argparse
import csv
import json
import math
import time
from pathlib import Path

import serial

from kinematics import ScaraGeometry, counts_to_angle, fk

IDS = {"shoulder": 1, "elbow": 2}


def pkt(sid, inst, p=b""):
    body = bytes([sid, len(p) + 2, inst]) + bytes(p)
    return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])


def read_pos(s, sid):
    s.reset_input_buffer()
    s.write(pkt(sid, 0x02, bytes([56, 2])))
    s.flush()
    buf, t0 = b"", time.time()
    while time.time() - t0 < 0.02:
        buf += s.read(16)
        i = buf.find(b"\xff\xff")
        if i >= 0 and len(buf) >= i + 8:
            d = buf[i + 5:i + 7]
            return d[0] | d[1] << 8
    return None


ap = argparse.ArgumentParser()
ap.add_argument("--port", required=True)
ap.add_argument("--out", default=str(Path(__file__).resolve().parent / "extents_log.csv"))
a = ap.parse_args()
ports = dict(kv.split("=", 1) for kv in a.port.split(","))
ser = {j: serial.Serial(ports[j], 1_000_000, timeout=0.005) for j in IDS}

cal = json.loads((Path(__file__).resolve().parent / "scara_calibration.json").read_text())
sign, g = cal["sign"], ScaraGeometry(**cal["geometry"])

for j, sid in IDS.items():                  # make sure nothing is energized
    ser[j].write(pkt(sid, 0x03, bytes([40, 0])))
    ser[j].flush()
time.sleep(0.05)

lo = {j: 99999 for j in IDS}
hi = {j: -1 for j in IDS}
xlo = ylo = 1e9
xhi = yhi = -1e9
n = 0
t_start = last = time.monotonic()
f = open(a.out, "w", newline="")
w = csv.writer(f)
w.writerow(["t", "shoulder", "elbow", "q1_deg", "q2_deg", "x", "y"])
print(f"logging to {a.out}  (torque OFF — move the arm by hand, Ctrl-C to stop)", flush=True)
try:
    while True:
        c = {j: read_pos(ser[j], IDS[j]) for j in IDS}
        if None in c.values():
            continue
        q1 = counts_to_angle(c["shoulder"], sign["shoulder"])
        q2 = counts_to_angle(c["elbow"], sign["elbow"])
        x, y = fk(g, q1, q2)
        for j in IDS:
            lo[j] = min(lo[j], c[j]); hi[j] = max(hi[j], c[j])
        xlo, xhi, ylo, yhi = min(xlo, x), max(xhi, x), min(ylo, y), max(yhi, y)
        now = time.monotonic()
        w.writerow([f"{now - t_start:.3f}", c["shoulder"], c["elbow"],
                    f"{math.degrees(q1):.2f}", f"{math.degrees(q2):.2f}", f"{x:.1f}", f"{y:.1f}"])
        n += 1
        if now - last >= 0.5:
            last = now
            print(f"t={now - t_start:6.1f}s  sh={c['shoulder']:4d} [{lo['shoulder']}..{hi['shoulder']}]  "
                  f"el={c['elbow']:4d} [{lo['elbow']}..{hi['elbow']}]  "
                  f"q1={math.degrees(q1):+6.1f} q2={math.degrees(q2):+6.1f}  xy=({x:6.1f},{y:6.1f})",
                  flush=True)
        time.sleep(0.02)
except KeyboardInterrupt:
    pass
finally:
    f.close()
    print(f"\n{n} samples. shoulder {lo['shoulder']}..{hi['shoulder']}  elbow {lo['elbow']}..{hi['elbow']}  "
          f"x {xlo:.0f}..{xhi:.0f}  y {ylo:.0f}..{yhi:.0f}", flush=True)
