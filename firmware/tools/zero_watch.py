#!/usr/bin/env python3
"""zero_watch.py — rule the firmware/host chain in or out as the cause of a joint-zero shift.

The MT6701 raw angle depends only on the magnet's orientation. Everything after it
(unwrap, Homing_Offset, wrap4096, the host calibration file) is software. This tool
checks, on every sample:

  1. Present_Position == wrap4096(round(raw/4) - Homing_Offset)   (+-1 count rounding)
  2. the board's Homing_Offset == the calibration JSON's offset (if --cal given)

Present and Raw_Angle come from ONE READ (regs 56..76), so they are the same tick's
snapshot even while the shaft moves. Needs firmware with vendor reg 75 Raw_Angle.

If the invariant never breaks while a joint's zero still drifts, the cause is physical
(magnet on its shaft, or the link on its shaft). If it breaks, the violating sample is
logged with full context.

  python zero_watch.py PORT --ids 1 2 [--cal ../../scara/scara_calibration.json]
                       [--hz 50] [--secs 0] [--log zero_watch.csv] [--baud 1000000]

USB STS port on a Mac: use --baud 115200. Ctrl-C to stop; prints a summary.
Other scripts can import check(bus, sid) to run the same check inside their own loop.
"""
import argparse
import csv
import json
import sys
import time

from sts_cli import Bus, sm_decode

R_OFFSET, R_POS, R_TORQUE, R_RAW = 31, 56, 40, 75
JOINT_IDS = {"shoulder": 1, "elbow": 2}


def expected_present(raw, offset):
    return (int(round(raw / 4.0)) - offset) % 4096


def circ_diff(a, b, mod=4096):
    d = (a - b) % mod
    return d - mod if d > mod // 2 else d


def check(bus, sid):
    """One sample. Returns a dict; 'ok' is False if the firmware invariant broke."""
    off = sm_decode(bus.u16(sid, R_OFFSET), 11)
    torque = bus.read(sid, R_TORQUE, 1)[0]
    d = bus.read(sid, R_POS, R_RAW + 2 - R_POS)          # 56..76 in one snapshot
    present = sm_decode(d[0] | d[1] << 8, 15)
    status = d[65 - R_POS]
    raw = d[R_RAW - R_POS] | d[R_RAW + 1 - R_POS] << 8
    err = circ_diff(present, expected_present(raw, off))
    return dict(t=time.time(), id=sid, raw=raw, present=present, offset=off,
                torque=torque, status=status, err=err, ok=abs(err) <= 1 and raw < 16384)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("--ids", type=int, nargs="+", default=[1])
    ap.add_argument("--cal", help="scara_calibration.json to compare Homing_Offset against")
    ap.add_argument("--hz", type=float, default=50.0)
    ap.add_argument("--secs", type=float, default=0.0, help="0 = until Ctrl-C")
    ap.add_argument("--log", default="zero_watch.csv")
    ap.add_argument("--baud", type=int, default=1000000)
    a = ap.parse_args()

    cal_off = {}
    if a.cal:
        with open(a.cal) as f:
            c = json.load(f)["homing_offset"]
        cal_off = {JOINT_IDS[j]: v for j, v in c.items() if j in JOINT_IDS}

    bus = Bus(a.port, a.baud)
    n = bad = cal_bad = comm = 0
    worst = {sid: 0 for sid in a.ids}
    t_end = time.time() + a.secs if a.secs > 0 else None
    with open(a.log, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["t", "id", "raw", "present", "offset", "torque",
                                          "status", "err", "ok", "cal_offset"])
        w.writeheader()
        try:
            while t_end is None or time.time() < t_end:
                t0 = time.time()
                for sid in a.ids:
                    try:
                        r = check(bus, sid)
                    except IOError as e:
                        comm += 1
                        print(f"\n[comm] ID {sid}: {e}")
                        continue
                    r["cal_offset"] = cal_off.get(sid, "")
                    n += 1
                    if abs(r["err"]) > abs(worst[sid]):
                        worst[sid] = r["err"]
                    if not r["ok"]:
                        bad += 1
                        print(f"\n!! INVARIANT BROKEN ID {sid}: present={r['present']} raw={r['raw']} "
                              f"offset={r['offset']} expected={expected_present(r['raw'], r['offset'])} "
                              f"err={r['err']} torque={r['torque']} status=0x{r['status']:02X}")
                    if sid in cal_off and r["offset"] != cal_off[sid]:
                        cal_bad += 1
                        print(f"\n!! OFFSET MISMATCH ID {sid}: board {r['offset']} != cal file {cal_off[sid]}")
                    w.writerow(r)
                    sys.stdout.write(f"\rID {sid} raw={r['raw']:5d} present={r['present']:4d} "
                                     f"off={r['offset']:+5d} err={r['err']:+d}   n={n} broken={bad}   ")
                sys.stdout.flush()
                time.sleep(max(0.0, 1.0 / a.hz - (time.time() - t0)))
        except KeyboardInterrupt:
            pass
    print(f"\n\nsamples {n}, invariant broken {bad}, offset-vs-cal mismatches {cal_bad}, comm errors {comm}")
    print("worst err per ID:", worst, f"-> log {a.log}")
    sys.exit(1 if bad or cal_bad else 0)


if __name__ == "__main__":
    main()
