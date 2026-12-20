"""Find a linear axis' usable speed: full-stroke moves at increasing Goal_Speed, fixed moderate accel.
Reports commanded vs achieved cruise speed (mm/s) and move time; stops at the first move that times out.
  python speed_sweep.py PORT [--accel 40] [--speeds 800 1100 1500 2000 2600 3300] [--mm-per-rev 40]"""
import argparse, sys, time
import numpy as np
from sts_cli import Bus

ap = argparse.ArgumentParser()
ap.add_argument("port"); ap.add_argument("--id", type=int, default=1)
ap.add_argument("--accel", type=int, default=40, help="x100 counts/s^2")
ap.add_argument("--speeds", type=int, nargs="+", default=[800, 1100, 1500, 2000, 2600, 3300])
ap.add_argument("--mm-per-rev", type=float, default=40.0); ap.add_argument("--tl", type=int, default=1000)
a = ap.parse_args(); b = Bus(a.port, 1_000_000); I = a.id
LO, HI = b.u16(I, 9), b.u16(I, 11); MM = a.mm_per_rev * b.u16(I, 37) / 100 / 4096
A, B = LO + 80, HI - 80


def off(msg):
    b.write(I, 40, [0]); print("TORQUE OFF:", msg); sys.exit(1)


def move(tgt, timeout):
    b.w16(I, 42, tgt); t0 = time.time(); T, P = [], []
    while time.time() - t0 < timeout:
        p = b.u16(I, 56); T.append(time.time() - t0); P.append(p)
        if b.read(I, 40, 1)[0] == 0: off("firmware dropped torque")
        if abs(p - tgt) <= 3: return np.array(T), np.array(P) * MM, True
        time.sleep(0.005)
    return np.array(T), np.array(P) * MM, False


try:
    b.w16(I, 48, a.tl); b.write(I, 73, [0]); b.w16(I, 46, 600); b.write(I, 41, [a.accel])
    b.w16(I, 42, b.u16(I, 56)); b.write(I, 40, [1]); time.sleep(0.6)
    move(A, 12)
    print(f"accel {a.accel * 100} counts/s^2 = {a.accel * 100 * MM:.0f} mm/s^2; stroke {(B - A) * MM:.0f} mm")
    for sp in a.speeds:
        b.w16(I, 46, sp); ok_all = True
        for tgt in (B, A):
            T, P, ok = move(tgt, timeout=(B - A) / sp * 2.5 + 2)
            v = np.abs(np.gradient(P, T)) if len(T) > 5 else np.array([0])
            vc = np.percentile(v, 90)
            print(f"  speed {sp:5d} ({sp * MM:5.0f} mm/s cmd): {'ok ' if ok else 'TIMEOUT'} {T[-1]:5.2f} s, cruise ~{vc:5.0f} mm/s", flush=True)
            ok_all &= ok
            if not ok: break
            time.sleep(0.3)
        if not ok_all:
            break
    b.write(I, 40, [0]); print("done, torque off")
except KeyboardInterrupt:
    off("Ctrl-C")
except Exception as ex:
    off(repr(ex))
