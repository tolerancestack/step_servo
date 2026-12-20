#!/usr/bin/env python3
"""follower_ab.py — run the same XY circle with different firmware follower settings
and compare tracking. Uses the runtime vendor registers 72 (Field_Lead_ms) and 73
(Stream_Interp) on both boards, then teleop_bare.py --path circle for each setting.

  python follower_ab.py                 # default set of configs
  python follower_ab.py --configs 0:0 1:0 1:15 1:30   # interp:lead_ms
"""
import argparse
import csv
import json
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import serial

from kinematics import ScaraGeometry, counts_to_angle, fk

HERE = Path(__file__).resolve().parent
PORTS = {1: "/dev/cu.usbmodem14103", 2: "/dev/cu.usbmodem14203"}
PY = sys.executable


def pkt(sid, inst, p=b""):
    body = bytes([sid, len(p) + 2, inst]) + bytes(p)
    return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])


def write_reg(port, sid, addr, val):
    s = serial.Serial(port, 1_000_000, timeout=0.03)
    s.write(pkt(sid, 0x03, bytes([addr, val])))
    s.flush()
    time.sleep(0.02)
    s.read(32)
    s.write(pkt(sid, 0x02, bytes([addr, 1])))
    s.flush()
    time.sleep(0.02)
    b = s.read(32)
    s.close()
    i = b.find(b"\xff\xff")
    return b[i + 5] if i >= 0 and len(b) > i + 5 else None


def analyse(fn, t0, g, sign):
    r = [x for x in csv.DictReader(open(fn)) if float(x["t"]) > t0]
    t = np.array([float(x["t"]) for x in r])
    T = np.array([[float(x["tx"]), float(x["ty"])] for x in r])
    P = np.array([fk(g, counts_to_angle(int(x["pos_sh"]), sign["shoulder"]),
                     counts_to_angle(int(x["pos_el"]), sign["elbow"])) for x in r])
    tu = np.arange(t[0], t[-1], 0.002)
    Ti = np.stack([np.interp(tu, t, T[:, i]) for i in (0, 1)], 1)
    Pi = np.stack([np.interp(tu, t, P[:, i]) for i in (0, 1)], 1)
    raw = np.hypot(*(Pi - Ti).T)

    def shifted(k):
        e = np.hypot(*(Pi[k:] - Ti[:len(Ti) - k]).T)
        return float(np.median(e))
    k = min(range(150), key=shifted)
    sp = np.convolve(np.hypot(*np.gradient(Pi, 0.002, axis=0).T), np.ones(10) / 10, mode="same")
    res = {"median": float(np.median(raw)), "p95": float(np.percentile(raw, 95)), "delay": 2 * k,
           "shape": shifted(k), "speed_std": float(np.std(sp)), "guard": r[-1]["guard"]}
    for j in ("pos_sh", "pos_el"):
        c = np.interp(tu, t, np.array([int(x[j]) for x in r], float))
        v = np.gradient(c, 0.002)
        v = v - np.convolve(v, np.ones(500) / 500, mode="same")
        res[j[4:] + "_rough"] = float(np.std(v))
    return res


ap = argparse.ArgumentParser()
ap.add_argument("--configs", nargs="+", default=["0:0", "1:0", "0:30", "1:30"])
ap.add_argument("--duration", type=float, default=16)
a = ap.parse_args()

cal = json.loads((HERE / "scara_calibration.json").read_text())
sign, g = cal["sign"], ScaraGeometry(**cal["geometry"])
rows = []
for cfg in a.configs:
    interp, lead = (int(v) for v in cfg.split(":"))
    for sid, port in PORTS.items():
        r73 = write_reg(port, sid, 73, interp)
        r72 = write_reg(port, sid, 72, lead)
        if r72 != lead or r73 != interp:
            sys.exit(f"ID {sid}: register readback {r72}/{r73} != {lead}/{interp}")
    fn = HERE / f"ab_i{interp}_l{lead}.csv"
    cmd = [PY, str(HERE / "teleop_bare.py"), "--port",
           f"shoulder={PORTS[1]},elbow={PORTS[2]}", "--path", "circle", "--path-radius", "30",
           "--path-period", "4", "--center", "190", "20", "--approach", "3", "--hz", "50",
           "--read-every", "1", "--goal-speed", "600", "--accel", "30",
           "--duration", str(a.duration), "--log", str(fn)]
    out = subprocess.run(cmd, capture_output=True, text=True, cwd=HERE)
    if out.returncode != 0 or not fn.exists():
        print(out.stdout[-800:], out.stderr[-800:])
        sys.exit(f"run {cfg} failed")
    m = analyse(fn, 3.5, g, sign)
    rows.append((cfg, m))
    print(f"interp={interp} lead={lead:2d}ms: pin err median {m['median']:.2f} p95 {m['p95']:.2f} mm | "
          f"delay {m['delay']:3d} ms shape {m['shape']:.2f} mm | pin speed std {m['speed_std']:5.1f} mm/s | "
          f"roughness sh {m['sh_rough']:4.0f} el {m['el_rough']:4.0f} counts/s | guard {m['guard']}", flush=True)
    time.sleep(1.0)

# leave the shipping defaults in place
for sid, port in PORTS.items():
    write_reg(port, sid, 73, 1)
    write_reg(port, sid, 72, 30)
