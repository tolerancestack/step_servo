"""Linear-actuator commissioning: configure a step_servo for a belt/screw axis and find both ends of stroke.

  python find_stroke.py PORT [--id 1] [--ratio 100] [--tl 300] [--speed 10] [--step config|jog|ends|all]

config: torque off, unlock EEPROM, Gear_Ratio = --ratio (temporary multi-turn scale), limits 0..4095,
        direction = probe on next enable, Homing_Offset so the CURRENT position reads 2048, relock.
jog:    torque on (direction probe runs), +20 counts and back, report.
ends:   creep toward each end at --speed counts/s; when the position stops advancing for 0.6 s with the goal
        still ahead -> end stop: hold there, back off, torque off. Reports both ends.
Any surprise (wrong direction, runaway, fault) -> torque off.
"""
import argparse, sys, time
from sts_cli import Bus, sm_decode, sm_encode

R_MINA, R_MAXA, R_OFF, R_GEAR, R_DIR = 9, 11, 31, 37, 39
R_TORQUE, R_ACCEL, R_GOAL, R_SPEED, R_TL, R_LOCK = 40, 41, 42, 46, 48, 55
R_POS, R_STATUS, R_TURN = 56, 65, 67

ap = argparse.ArgumentParser()
ap.add_argument("port")
ap.add_argument("--id", type=int, default=1)
ap.add_argument("--ratio", type=float, default=100.0)
ap.add_argument("--tl", type=int, default=300, help="Torque_Limit (1000 = 1.0 A)")
ap.add_argument("--speed", type=int, default=10, help="creep speed, counts/s")
ap.add_argument("--step", default="all", choices=["config", "jog", "ends", "all"])
ap.add_argument("--max-travel", type=int, default=1900, help="never command more than this many counts from 2048")
a = ap.parse_args()
b = Bus(a.port, 1_000_000); I = a.id


def pos():
    return b.u16(I, R_POS)


def torque(on):
    b.write(I, R_TORQUE, [1 if on else 0])


def status_byte():
    return b.read(I, R_STATUS, 1)[0]


def safe_off(msg):
    try:
        torque(False)
    finally:
        print("TORQUE OFF:", msg); sys.exit(1)


def config():
    torque(False)
    b.write(I, R_LOCK, [0])
    b.w16(I, R_GEAR, int(round(a.ratio * 100)))
    b.w16(I, R_MINA, 0); b.w16(I, R_MAXA, 4095)
    b.write(I, R_DIR, [0])                                   # unknown -> probe on next enable
    time.sleep(0.1)
    old = sm_decode(b.u16(I, R_OFF), 11); p = pos()
    new = old + (p - 2048)
    new = (new + 2048) % 4096 - 2048
    new = max(-2047, min(2047, new))
    b.w16(I, R_OFF, sm_encode(new, 11))
    time.sleep(0.1)
    b.write(I, R_LOCK, [1])
    print(f"config: ratio {a.ratio}:1, limits 0..4095, dir=probe, offset {old} -> {new}, present {pos()} (want 2048), "
          f"turn_state {b.read(I, R_TURN, 1)[0]}")


def setup_motion():
    b.w16(I, R_TL, a.tl); b.write(I, R_ACCEL, [1]); b.w16(I, R_SPEED, a.speed)


def jog():
    setup_motion()
    p0 = pos(); b.w16(I, R_GOAL, p0)
    torque(True); time.sleep(0.8)                           # direction probe runs here
    d = b.read(I, 39, 1)[0]; p1 = pos()
    print(f"enabled: dir={d} (1 fwd / 2 rev), position {p0} -> {p1}")
    if abs(p1 - p0) > 5: safe_off("moved on enable")
    for tgt in (p1 + 20, p1):
        b.w16(I, R_GOAL, tgt); t0 = time.time()
        while time.time() - t0 < 6:
            p = pos()
            if abs(p - p1) > 40: safe_off(f"runaway: {p}")
            if abs(p - tgt) <= 1: break
            time.sleep(0.05)
        print(f"  goal {tgt}: reached {pos()} in {time.time() - t0:.1f} s")
    torque(False)


def creep(direction):
    setup_motion()
    p0 = pos(); b.w16(I, R_GOAL, p0); torque(True); time.sleep(0.5)
    tgt = 2048 + direction * a.max_travel
    b.w16(I, R_GOAL, tgt)
    hist = []; t0 = time.time(); last_print = 0
    while True:
        p = pos(); t = time.time() - t0; hist.append((t, p))
        if (p - p0) * direction < -10: safe_off(f"moving the wrong way ({p0} -> {p})")
        if status_byte() & 0x20 or b.read(I, R_TORQUE, 1)[0] == 0:
            end = p; print("  firmware stall/limp at", p); break
        old = [h for h in hist if h[0] <= t - 0.6]
        if old and t > 1.5 and (p - old[-1][1]) * direction < 1:
            end = p; print(f"  stopped advancing at {p} (t {t:.1f} s)"); break
        if abs(p - tgt) <= 2:
            end = p; print("  reached max-travel without an end stop:", p); break
        if t - last_print > 2:
            print(f"  t {t:4.1f} s  pos {p}"); last_print = t
        time.sleep(0.05)
    b.w16(I, R_GOAL, pos() - direction * 5); time.sleep(1.0)  # back off 5 counts, relieve the stop
    torque(False)
    return end


try:
    if a.step in ("config", "all"): config()
    if a.step in ("jog", "all"): jog()
    if a.step in ("ends", "all"):
        e_hi = creep(+1); time.sleep(0.5)
        print(f"END +: {e_hi}"); 
        e_lo = creep(-1)
        print(f"END -: {e_lo}")
        print(f"stroke {e_hi - e_lo} counts = {(e_hi - e_lo) / 4096 * a.ratio:.2f} motor revs (at ratio {a.ratio}:1)")
except KeyboardInterrupt:
    safe_off("Ctrl-C")
except Exception as e:
    safe_off(repr(e))
