#!/usr/bin/env python3
"""enable_check.py — M3/M4 gate: enable ONE joint N times, measure enable snap and hold drift.
  python enable_check.py PORT ID [--n 3] [--hold 5] [--tl 500] [--max-move 60]
Each cycle: goal=present, torque on, sample position ~200 Hz for --hold s, torque off.
snap = max |pos - start| in the first 1 s; drift = |final - start|; span = max-min after 1 s.
Aborts (torque off) if |pos - start| > --max-move. Torque is always cut on exit.
"""
import argparse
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
    return (d[0] | d[1] << 8) & 0x7FFF if d and len(d) >= 2 else None


def sd(a, b):  # signed wrapped diff in counts
    return (a - b + 2048) % 4096 - 2048


ap = argparse.ArgumentParser()
ap.add_argument("port")
ap.add_argument("id", type=int)
ap.add_argument("--n", type=int, default=3)
ap.add_argument("--hold", type=float, default=5.0)
ap.add_argument("--tl", type=int, default=500)
ap.add_argument("--max-move", type=int, default=60)
a = ap.parse_args()
s = serial.Serial(a.port, 1_000_000, timeout=0.005)


def off():
    for _ in range(3):
        xfer(s, a.id, 0x03, bytes([40, 0]))


rows = []
try:
    xfer(s, a.id, 0x03, bytes([48, a.tl & 0xFF, a.tl >> 8]))
    for k in range(a.n):
        p0 = present(s, a.id)
        if p0 is None:
            raise SystemExit("no reply")
        xfer(s, a.id, 0x03, bytes([42, p0 & 0xFF, p0 >> 8]))
        t0 = time.time()
        xfer(s, a.id, 0x03, bytes([40, 1]))
        trace, aborted = [], False
        while time.time() - t0 < a.hold:
            p = present(s, a.id)
            if p is None:
                continue
            t = time.time() - t0
            trace.append((t, sd(p, p0)))
            if abs(sd(p, p0)) > a.max_move:
                aborted = True
                break
        off()
        early = [d for t, d in trace if t < 1.0] or [0]
        late = [d for t, d in trace if t >= 1.0] or [0]
        snap = max(abs(d) for d in early)
        span = max(late) - min(late)
        drift = trace[-1][1] if trace else 0
        rows.append((snap, span, drift, aborted))
        print(f"enable {k+1}: snap {snap:3d}  hold span {span:3d}  final drift {drift:+4d}  samples {len(trace)}"
              + ("  ABORTED" if aborted else ""))
        if aborted:
            break
        time.sleep(1.0)
finally:
    off()
print("torque off.")
