"""Map a measured stroke onto 0..4095: set Gear_Ratio so one 'joint rev' = --revs-full motor revs, offset so the
carriage's CURRENT position (at the + end) reads --here, and soft limits --lo..--hi. Torque stays off.
  python set_stroke.py PORT --ratio 8.0 --here 3942 --lo 213 --hi 3882"""
import argparse, time
from sts_cli import Bus, sm_decode, sm_encode
ap = argparse.ArgumentParser()
ap.add_argument("port"); ap.add_argument("--id", type=int, default=1)
ap.add_argument("--ratio", type=float, required=True); ap.add_argument("--here", type=int, required=True)
ap.add_argument("--lo", type=int, required=True); ap.add_argument("--hi", type=int, required=True)
a = ap.parse_args(); b = Bus(a.port, 1_000_000); I = a.id
b.write(I, 40, [0]); b.write(I, 55, [0])
b.w16(I, 37, int(round(a.ratio * 100))); time.sleep(0.2)
old = sm_decode(b.u16(I, 31), 11); p = b.u16(I, 56)
new = old + (p - a.here); new = (new + 2048) % 4096 - 2048
b.w16(I, 31, sm_encode(new, 11)); time.sleep(0.1)
b.w16(I, 9, a.lo); b.w16(I, 11, a.hi)
b.write(I, 55, [1]); time.sleep(0.1)
print(f"ratio {b.u16(I, 37) / 100}:1, offset {old} -> {new}, present {b.u16(I, 56)} (want {a.here}), "
      f"limits {b.u16(I, 9)}..{b.u16(I, 11)}, turn_state {b.read(I, 67, 1)[0]}, dir {b.read(I, 39, 1)[0]}")
