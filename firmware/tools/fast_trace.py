#!/usr/bin/env python3
"""fast_trace.py — record Present_Position at ~1 kHz over the STS USB port.

sts_cli.py waits out a 20 ms read timeout per reply (~40 Hz), which aliases any
ringing above ~20 Hz. This reads exactly the reply length instead.

  python fast_trace.py PORT --id 1 --enable --hold 0.6 --out trace.csv
    --enable   torque on at t=0 (triggers the direction probe on a first enable),
               torque OFF at --hold seconds, before the closed loop takes over.
"""
import argparse
import time

import numpy as np
import serial


def pkt(sid, inst, params=b""):
    body = bytes([sid, len(params) + 2, inst]) + bytes(params)
    return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("--id", type=int, default=1)
    ap.add_argument("--enable", action="store_true")
    ap.add_argument("--hold", type=float, default=0.6)
    ap.add_argument("--speed", type=int, default=200)
    ap.add_argument("--out", default="trace.csv")
    ap.add_argument("--cut", type=int, default=0, help="torque off if |pos - start| exceeds this")
    a = ap.parse_args()
    s = serial.Serial(a.port, 1000000, timeout=0.05)
    I = a.id
    read_pos = pkt(I, 0x02, bytes([56, 2]))           # READ Present_Position, reply = 8 bytes

    def pos():
        s.write(read_pos)
        r = s.read(8)
        if len(r) != 8 or r[:3] != b"\xff\xff" + bytes([I]):
            return None
        return r[5] | r[6] << 8

    def write(addr, data):
        s.write(pkt(I, 0x03, bytes([addr]) + bytes(data)))
        s.read(6)

    p0 = pos()
    rows = []
    if a.enable:
        write(46, [a.speed & 0xFF, a.speed >> 8])     # Goal_Speed
        write(42, [p0 & 0xFF, p0 >> 8])               # hold here
        write(40, [1])                                # torque on
    t0 = time.perf_counter()
    while True:
        t = time.perf_counter() - t0
        if t > a.hold:
            break
        p = pos()
        if p is not None:
            rows.append((t, p - p0))
            if a.enable and a.cut and abs(p - p0) > a.cut:
                write(40, [0])                        # safety cut: torque off now
                print("CUT at %.3f s: %+d counts from start" % (t, p - p0))
                a.enable = False
                a.hold = t + 0.3                      # keep recording the coast-down
    if a.enable:
        write(40, [0])                                # torque off before the loop runs
    arr = np.array(rows)
    np.savetxt(a.out, arr, delimiter=",", header="t_s,pos_minus_start", fmt="%.5f")
    dt = np.diff(arr[:, 0])
    print("%d samples, %.0f Hz mean, worst gap %.1f ms -> %s"
          % (len(arr), 1 / dt.mean(), dt.max() * 1e3, a.out))
    # dominant ringing frequency during the probe's hold window (first 150 ms)
    hold = arr[arr[:, 0] < 0.15]
    if len(hold) > 32:
        t_u = np.linspace(hold[0, 0], hold[-1, 0], 512)
        y = np.interp(t_u, hold[:, 0], hold[:, 1])
        y = y - y.mean()
        f = np.fft.rfftfreq(len(y), t_u[1] - t_u[0])
        spec = np.abs(np.fft.rfft(y * np.hanning(len(y))))
        k = 1 + np.argmax(spec[1:])
        print("hold window: swing %+d..%+d counts, dominant %.1f Hz (resolution ~%.0f Hz)"
              % (hold[:, 1].min(), hold[:, 1].max(), f[k], 1 / (hold[-1, 0] - hold[0, 0])))


if __name__ == "__main__":
    main()
