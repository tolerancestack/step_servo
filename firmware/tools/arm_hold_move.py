#!/usr/bin/env python3
"""arm_hold_move.py — guarded hold + small-move test on a joint with a heavy load.

Phase 1: torque on, hold the start position for --hold s (incl. the direction
probe on a first enable), sampled ~2 kHz. Phase 2 (only if phase 1 stayed inside
--cut): moves of +-MOVE counts, each sampled the same way. Torque goes OFF from
the host the moment the shaft is more than --cut counts from the current target,
and always at the end. Writes a CSV of (t, target, pos) to --out.
"""
import argparse
import time

import numpy as np
import serial


def pkt(sid, inst, params=b""):
    body = bytes([sid, len(params) + 2, inst]) + bytes(params)
    return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])


ap = argparse.ArgumentParser()
ap.add_argument("port")
ap.add_argument("--id", type=int, default=1)
ap.add_argument("--hold", type=float, default=2.5)
ap.add_argument("--move", type=int, default=114)
ap.add_argument("--leg", type=float, default=1.5, help="seconds per move leg")
ap.add_argument("--speed", type=int, default=200)
ap.add_argument("--cut", type=int, default=60)
ap.add_argument("--probe-cut", type=int, default=130, help="cut during the first 0.65 s (probe)")
ap.add_argument("--out", default="arm_hold_move.csv")
a = ap.parse_args()
s = serial.Serial(a.port, 1000000, timeout=0.05)
I = a.id
RD = pkt(I, 0x02, bytes([56, 2]))


def pos():
    s.write(RD)
    r = s.read(8)
    return (r[5] | r[6] << 8) if len(r) == 8 and r[:3] == b"\xff\xff" + bytes([I]) else None


def write(addr, data):
    s.write(pkt(I, 0x03, bytes([addr]) + bytes(data)))
    s.read(6)


def goal(p):
    write(42, [p & 0xFF, p >> 8])


rows, t0 = [], time.perf_counter()


def wrapd(d):
    return (d + 2048) % 4096 - 2048          # shortest signed distance on the 0..4095 circle


def run(target, dur, tag, cut_early=None, early_s=0.0, start=None):
    """Sample until dur elapses; returns (ok, max |pos-target| in the last 30%).
    cut_early (if given) applies for the first early_s seconds instead of --cut."""
    ts = time.perf_counter()
    late = 0
    while time.perf_counter() - ts < dur:
        p = pos()
        if p is None:
            continue
        t = time.perf_counter() - t0
        rows.append((t, target, p))
        e = wrapd(p - target)
        lim = cut_early if (cut_early and time.perf_counter() - ts < early_s) else a.cut
        if start is not None:                 # moving: allowed band = the path start..target +- cut
            lo, hi = sorted((wrapd(start - target), 0))
            out = e < lo - lim or e > hi + lim
        else:
            out = abs(e) > lim
        if out:
            write(40, [0])
            print("CUT in %s at %.3f s (%.3f s into the phase, limit %d): shaft %d, target %d (%+d)"
                  % (tag, t, time.perf_counter() - ts, lim, p, target, e))
            return False, abs(e)
        if time.perf_counter() - ts > 0.7 * dur:
            late = max(late, abs(e))
    return True, late


# wait until the arm is still: position unchanged (+-2) for 0.5 s, max 10 s
last, still_since, tw = pos(), time.perf_counter(), time.perf_counter()
while time.perf_counter() - still_since < 0.5:
    p = pos()
    if p is None:
        continue
    if abs(wrapd(p - last)) > 2:
        last, still_since = p, time.perf_counter()
    if time.perf_counter() - tw > 10:
        raise SystemExit("arm never came to rest (last %d)" % p)
p0 = pos()
rows.clear()
t0 = time.perf_counter()
print("start", p0, "(still for 0.5 s)")
if not (a.move + 50 <= p0 <= 4095 - a.move - 50):
    raise SystemExit("start %d too close to the 0/4095 seam or angle limits for +-%d moves" % (p0, a.move))
write(46, [a.speed & 0xFF, a.speed >> 8])
goal(p0)
write(40, [1])
ok, late = run(p0, a.hold, "hold", cut_early=a.probe_cut, early_s=0.65)
if ok:
    seg = [r for r in rows if r[0] > 0.8]                  # after probe + settle
    exc = max(abs(wrapd(p - p0)) for _, _, p in seg) if seg else 0
    print("hold OK: max excursion after probe %d counts, last-30%% error %d" % (exc, late))
    prev = p0
    for tgt in (p0 + a.move, p0, p0 - a.move, p0):
        goal(tgt)
        ok, late = run(tgt, a.leg, "move->%d" % tgt, start=prev)
        prev = tgt
        if not ok:
            break
        print("  goal %4d: settled within %d counts (last 30%% of the leg)" % (tgt, late))
write(40, [0])
np.savetxt(a.out, np.array(rows), delimiter=",", header="t_s,target,pos", fmt="%.5f")
print("torque off; %d samples -> %s" % (len(rows), a.out))
