"""Open-loop moves via Test_Mode 4 (SPIN): field rotates at a set speed, no position loop.
Each segment: revs at rev_s (sign = direction). Encoder is only logged.
  python open_spin.py PORT --seq 3 -3 -3 3 3 --rev-s 0.75 --tl 1000"""
import argparse, time, sys
from sts_cli import Bus, sm_encode

ap = argparse.ArgumentParser()
ap.add_argument("port"); ap.add_argument("--id", type=int, default=1)
ap.add_argument("--seq", type=float, nargs="+", default=[3, -3, -3, 3, 3], help="motor revs per segment (|x| <= 3.9)")
ap.add_argument("--rev-s", type=float, default=0.75); ap.add_argument("--tl", type=int, default=1000)
a = ap.parse_args(); b = Bus(a.port, 1_000_000); I = a.id


def raw(): return b.u16(I, 75)


class Unwrap:
    def __init__(s): s.last = raw(); s.turns = 0
    def __call__(s):
        r = raw(); d = r - s.last
        if d > 8192: s.turns -= 1
        elif d < -8192: s.turns += 1
        s.last = r; return s.turns + r / 16384


def off(msg):
    b.write(I, 77, [0]); b.write(I, 40, [0]); print("TORQUE OFF:", msg); sys.exit(1)


try:
    b.w16(I, 48, a.tl); b.w16(I, 42, b.u16(I, 56))           # hold where it is
    b.write(I, 40, [1]); time.sleep(0.8)
    if b.read(I, 40, 1)[0] != 1: off("torque did not stay on")
    print(f"test state {b.read(I, 95, 1)[0]}, fault {b.read(I, 94, 1)[0]}")
    u = Unwrap(); start = u()
    for revs in a.seq:
        if abs(revs) > 3.9: off("segment too long for the travel abort")
        sp = int(round(100 * a.rev_s * (1 if revs > 0 else -1)))
        b.w16(I, 84, sm_encode(sp, 15) if sp < 0 else sp)       # i16 field speed, 0.01 rev/s
        b.w16(I, 106, 65535)                                   # runaway abort: encoder counts from entry
        b.write(I, 105, [5])                                   # overspeed abort, rev/s
        b.w16(I, 108, int(abs(revs) / a.rev_s * 1000))          # duration ms
        e0 = u(); b.write(I, 77, [4]); t0 = time.time()
        while time.time() - t0 < abs(revs) / a.rev_s + 2.0:
            st = b.read(I, 95, 1)[0]; e = u()
            if st == 0 and time.time() - t0 > 0.3: break
            time.sleep(0.05)
        e1 = u()
        print(f"segment {revs:+.1f} revs: encoder moved {e1 - e0:+.2f} revs  (state {b.read(I, 95, 1)[0]}, "
              f"test fault {b.read(I, 94, 1)[0]}, torque {b.read(I, 40, 1)[0]})", flush=True)
        if b.read(I, 40, 1)[0] != 1: off("dropped to limp")
        time.sleep(0.4)
    print(f"total encoder {u() - start:+.2f} revs")
    b.write(I, 40, [0]); print("done, torque off")
except KeyboardInterrupt:
    off("Ctrl-C")
except Exception as ex:
    off(repr(ex))
