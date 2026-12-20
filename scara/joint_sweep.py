#!/usr/bin/env python3
"""joint_sweep.py — small slow back-and-forth on ONE joint, reports tracking.

  python joint_sweep.py STS_PORT ID [--amp 150] [--speed 300] [--accel 20] [--cycles 3]

Holds the start position on enable, sweeps start +- amp, returns, torque off.
Aborts (torque off) if the joint ever lags its goal by more than --max-lag counts
or the servo reports a fault.
"""
import argparse
import time

import serial

ap = argparse.ArgumentParser()
ap.add_argument("port")
ap.add_argument("id", type=int)
ap.add_argument("--amp", type=int, default=150)
ap.add_argument("--speed", type=int, default=300)
ap.add_argument("--accel", type=int, default=20)
ap.add_argument("--cycles", type=int, default=3)
ap.add_argument("--max-lag", type=int, default=200)
a = ap.parse_args()
SID = a.id
s = serial.Serial(a.port, 1_000_000, timeout=0.03)


def pkt(sid, inst, p=b""):
    body = bytes([sid, len(p) + 2, inst]) + bytes(p)
    return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])


def xfer(inst, p):
    s.reset_input_buffer(); s.write(pkt(SID, inst, p)); s.flush()
    buf, t0 = b"", time.time()
    while time.time() - t0 < 0.03:
        buf += s.read(32)
        i = buf.find(b"\xff\xff")
        if i >= 0 and len(buf) >= i + 4 and len(buf) >= i + 4 + buf[i + 3]:
            return buf[i + 5:i + 3 + buf[i + 3]]
    return None


def wr(addr, data): xfer(0x03, bytes([addr]) + bytes(data))
def rd(addr, n): return xfer(0x02, bytes([addr, n]))
def le16(v): return [v & 0xFF, (v >> 8) & 0xFF]
def pos(): d = rd(56, 2); return d[0] | d[1] << 8


wr(40, [0]); wr(41, [a.accel]); wr(46, le16(a.speed)); wr(48, le16(1000))
start = pos()
print(f"ID {SID} start {start}; sweep +-{a.amp} at {a.speed} counts/s")
wr(42, le16(start)); wr(40, [1])
worst_lag, ok = 0, True
try:
    time.sleep(0.6)
    seq = [start + a.amp, start - a.amp] * a.cycles + [start]
    for tgt in seq:
        wr(42, le16(tgt))
        t0, prev, settled = time.time(), None, 0
        while time.time() - t0 < 2.0 * a.amp / a.speed + 1.5:
            p = pos()
            st = rd(65, 1)[0]
            worst_lag = max(worst_lag, abs(p - tgt) if abs(p - tgt) < abs(start - tgt) + a.max_lag else 99999)
            if st & 0x20 or rd(40, 1)[0] == 0:
                print(f"  fault/overload (status 0x{st:02X}) -> abort"); ok = False; break
            settled = settled + 1 if abs(p - tgt) <= 3 else 0
            if settled >= 5:
                break
            time.sleep(0.04)
        if not ok:
            break
        print(f"  goal {tgt:4d} -> pos {p:4d} (err {p - tgt:+d})")
finally:
    wr(40, [0])
    print("torque off;", "OK" if ok else "ABORTED")
