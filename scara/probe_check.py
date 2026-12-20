#!/usr/bin/env python3
"""probe_check.py — enable torque on ONE joint, read the firmware's direction-probe
result from its console, torque off. Holds position only (goal = present first).

  python probe_check.py STS_PORT CONSOLE_PORT ID [--expect 1] [--hold 2]

Turns torque off immediately if the probe result differs from --expect, or if the
shaft moves more than --max-move counts from where it started.
"""
import argparse
import re
import time

import serial


def pkt(sid, inst, p=b""):
    body = bytes([sid, len(p) + 2, inst]) + bytes(p)
    return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])


def xfer(s, sid, inst, p=b"", reply=True):
    s.reset_input_buffer()
    s.write(pkt(sid, inst, p))
    s.flush()
    if not reply:
        return None
    buf, t0 = b"", time.time()
    while time.time() - t0 < 0.03:
        buf += s.read(32)
        i = buf.find(b"\xff\xff")
        if i >= 0 and len(buf) >= i + 4 and len(buf) >= i + 4 + buf[i + 3]:
            return buf[i + 5:i + 3 + buf[i + 3]]
    return None


def present(s, sid):
    d = xfer(s, sid, 0x02, bytes([56, 2]))
    return d[0] | d[1] << 8 if d and len(d) >= 2 else None


ap = argparse.ArgumentParser()
ap.add_argument("sts")
ap.add_argument("console")
ap.add_argument("id", type=int)
ap.add_argument("--expect", type=int, default=1)
ap.add_argument("--hold", type=float, default=2.0)
ap.add_argument("--max-move", type=int, default=80)
a = ap.parse_args()

s = serial.Serial(a.sts, 1_000_000, timeout=0.005)
con = serial.Serial(a.console, 115200, timeout=0.05)
p0 = present(s, a.id)
print("start present", p0)
xfer(s, a.id, 0x03, bytes([42, p0 & 0xFF, p0 >> 8]))      # goal = present
xfer(s, a.id, 0x03, bytes([40, 1]))                       # torque on -> probe
t0 = time.time()
con.reset_input_buffer()
txt, result, worst = "", None, 0
try:
    while time.time() - t0 < 3.5:
        txt += con.read(512).decode(errors="replace")
        p = present(s, a.id)
        if p is not None:
            worst = max(worst, abs(p - p0))
            if worst > a.max_move:
                print(f"moved {worst} counts > {a.max_move}: aborting")
                break
        lines = [l for l in txt.splitlines() if "dir=" in l]
        if lines and time.time() - t0 > 1.2:              # probe takes ~1 s incl. settle
            m = re.search(r"dir=(-?\d)(\?)?\s+slope=(-?[\d.]+)", lines[-1])
            if m and not m.group(2):
                result = (int(m.group(1)), float(m.group(3)))
                print(f"probe: dir={result[0]:+d} slope={result[1]:+.2f}  (max excursion {worst} counts)")
                break
        time.sleep(0.05)
    if result and result[0] == a.expect:
        time.sleep(a.hold)
        print("held", a.hold, "s; present", present(s, a.id), "start", p0)
    elif result:
        print("UNEXPECTED direction -> torque off now")
    else:
        print("no probe result read; console tail:", txt.strip().splitlines()[-1:] if txt.strip() else "(none)")
finally:
    xfer(s, a.id, 0x03, bytes([40, 0]))
    print("torque off")
