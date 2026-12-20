#!/usr/bin/env python3
"""torque_t1.py — T1: alignment + torque-vs-delta on the BARE motor.

Two independent ways to measure T(delta) = Tmax * sin(2*pi*delta/1024):
  static  rotor held by a lever on a scale (Taylor holds it). Each delta is applied for
          --hold-ms; you read the scale. Torque = force * lever length.
  accel   rotor free, short (~6 ms) torque pulse per delta, encoder captured at up to ~80 kHz;
          torque = J * angular acceleration (J from --j-gcm2; the SHAPE and phase are what
          matter, the absolute value depends on J).
Run both if you can: they cross-check each other. Analysis: torque_analyze.py t1 DIR.

  python torque_t1.py --port PORT --rig bare --method static --lever-mm 50 [--tare-g 0]
  python torque_t1.py --port PORT --rig bare --method accel
Each applied delta is announced and needs Enter (static) / the single YES (accel); the rotor
can move when you ease off the lever: keep a hand on it and the power switch in reach.
"""
import argparse
import csv
import os
import random
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from torque_lib import (Rig, R, Abort, FAULTS, LIMP_FAULTS, OK_END, add_common, main_guard, out_dir, meta_for,
                        write_capture_csv, write_bare_marker, TT_RUN)
import torque_align as ta


def ensure_aligned(rig, allow_run=True):
    if rig.r8(R["ALIGN_STATUS"]) in (2, 4):
        return
    if not allow_run:
        raise Abort("board not aligned. Align with the rotor FREE first (torque_align.py --rig bare ...), THEN put the lever on.")
    print("\nNo alignment on the board: running ALIGN first.")
    rig.start_watch()
    snap = ta.do_align(rig)
    if snap["align_status"] != 2:
        raise Abort("alignment failed: %s" % snap["fault_name"])
    rig.ensure_torque()


def recover(rig, st):
    """After a limp fault the STS side needs an explicit torque re-enable (and a settle)."""
    if rig.r8(R["TORQUE_ENABLE"]) == 0:
        rig.rearm_off()
        rig.w8(R["TORQUE_ENABLE"], 1)
        time.sleep(1.6)
    rig.start_watch()


def static(rig, args, d):
    deltas = [int(x) for x in args.deltas.split(",")]
    order = []
    for rep in range(args.reps):
        seq = deltas if rep % 2 == 0 else list(reversed(deltas))
        order += [(rep, "up" if rep % 2 == 0 else "down", x) for x in seq]
    rows = []
    rig.w16(R["DMAX"], 256)
    rig.w16(R["DUR"], args.hold_ms)
    rig.w16(R["TRAVEL"], args.abort_counts)
    rig.w8(R["VABORT"], 3)
    rig.w8(R["BURST"], 1)
    for k, (rep, dirn, delta) in enumerate(order):
        rig.w16(R["DELTA"], delta)
        print("\n[%d/%d] rep %d (%s)  delta = %+d ustep (%+.1f deg electrical), holds %d ms at %.2f A"
              % (k + 1, len(order), rep, dirn, delta, delta * 360.0 / 1024, args.hold_ms, args.tl / 1000.0))
        if not (args.sim_autoconfirm and rig.sim):
            ans = input("  Lever steady on the scale, hand ready. Enter = APPLY, q = stop: ")
            if ans.strip().lower() == "q":
                break
        rig.ensure_torque()
        rig.start_watch()
        p0 = rig.position_counts()
        st = rig.run_mode(2, timeout_s=args.hold_ms / 1000.0 + 5.0, limit=args.abort_counts)
        travel = rig.position_counts() - p0
        fault = rig.r8(R["FAULT"])
        msb = rig.r16(R["MSERR"])
        g = ""
        if not args.no_scale and not (args.sim_autoconfirm and rig.sim):
            g = input("  scale reading in grams (sign = same direction as +delta; blank = skip): ").strip()
        rows.append(dict(rep=rep, order=dirn, delta=delta, scale_g=g, travel_counts=travel, fault=fault,
                         ms_err=msb, lever_mm=args.lever_mm, tare_g=args.tare_g, tl=args.tl))
        print("  end: %s, travel %d counts, MSCNT err %d" % (FAULTS.get(fault, fault), travel, msb))
        if fault in LIMP_FAULTS:
            print("  (limp fault: re-enabling torque)")
            recover(rig, st)
    path = os.path.join(d, "static.csv")
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()) if rows else ["delta"])
        w.writeheader()
        w.writerows(rows)
    print("\nwrote %s" % path)
    return len(rows)


def accel(rig, args, d):
    deltas = [int(x) for x in args.accel_deltas.split(",")]
    runs = [x for _ in range(args.reps) for x in deltas]
    random.Random(1).shuffle(runs)
    rig.w16(R["TORQUE_LIMIT"], args.accel_tl)
    time.sleep(0.3)
    rig.w16(R["DMAX"], 256)
    rig.w16(R["STEP_MS"], 3)
    rig.w16(R["DUR"], 3 + args.pulse_ms)
    rig.w16(R["TRAVEL"], 2500)
    rig.w8(R["VABORT"], 8)
    rig.w8(R["BURST"], 24)
    n = 0
    for k, delta in enumerate(runs):
        rig.wait_still()
        rig.start_watch()
        rig.w16(R["DELTA"], delta)
        rig.w8(R["CAP_CTL"], 0)
        rig.w8(R["CAP_CTL"], 2)             # arm + trigger at the first RUN tick
        print("[%d/%d] free-rotor pulse delta %+d for %d ms at %.2f A ..." % (k + 1, len(runs), delta, args.pulse_ms, args.accel_tl / 1000.0), end=" ", flush=True)
        st = rig.run_mode(2, timeout_s=5.0, limit=6000)
        fault = rig.r8(R["FAULT"])
        cap = rig.read_capture() if fault in OK_END else None
        print(FAULTS.get(fault, fault), "| %s" % ("%d samples" % cap["n"] if cap else "NO CAPTURE (run did not happen or aborted)"))
        if cap:
            write_capture_csv(os.path.join(d, "accel_d%+04d_%02d.csv" % (delta, k)),
                              meta_for(rig, "t1-accel", delta=delta, pulse_ms=args.pulse_ms, step_ms=3, j_gcm2=args.j_gcm2,
                                       tl=args.accel_tl, fault=fault), cap)
            n += 1
        if fault in LIMP_FAULTS or rig.r8(R["TORQUE_ENABLE"]) == 0:
            recover(rig, st)
        time.sleep(0.4)
    return n


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common(ap, "t1")
    ap.add_argument("--method", choices=["static", "accel", "both"], default="static")
    ap.add_argument("--deltas", default="-256,-192,-128,-96,-64,-32,0,32,64,96,128,192,256", help="static deltas (ustep)")
    ap.add_argument("--reps", type=int, default=2, help="repeats (static alternates up/down order)")
    ap.add_argument("--hold-ms", type=int, default=3000, help="static: hold time per delta (firmware cap 5000)")
    ap.add_argument("--lever-mm", type=float, default=0.0, help="static: lever arm from shaft axis to the scale contact")
    ap.add_argument("--tare-g", type=float, default=0.0, help="static: scale reading with the lever resting, grams")
    ap.add_argument("--no-scale", action="store_true", help="static: do not ask for scale readings (log encoder only)")
    ap.add_argument("--accel-deltas", default="-256,-128,-64,-32,32,64,128,256")
    ap.add_argument("--accel-tl", type=int, default=150, help="Torque_Limit for the free-rotor pulses (default 150 = 0.15 A)")
    ap.add_argument("--pulse-ms", type=int, default=3, help="free-rotor pulse length (3 ms at 0.15 A ~ <= 3 rev/s at delta 256)")
    ap.add_argument("--j-gcm2", type=float, default=54.0, help="rotor inertia, g*cm^2 (17HS15-1704S datasheet value, UNVERIFIED)")
    args = ap.parse_args()
    if args.rig != "bare":
        raise Abort("T1 is a BARE-motor test (the first torque tests never run on the arm)")
    if args.method in ("static", "both") and args.lever_mm <= 0 and not args.no_scale and not args.sim_autoconfirm:
        raise Abort("static method needs --lever-mm (or --no-scale to log the encoder only)")
    rig = Rig(args)
    try:
        d = out_dir(args, "t1")
        rig.announce_and_confirm("T1 torque-vs-delta, BARE motor, method %s" % args.method, [
            "Torque ON at %.2f A RMS%s; the rotor is %s." % (args.tl / 1000.0, " (free pulses at %.2f A)" % (args.accel_tl / 1000.0) if args.method != "static" else "",
                                                     "held by YOUR lever on the scale" if args.method == "static" else "free: short (%d ms) torque pulses spin it to <= ~3 rev/s, then the firmware brakes it" % args.pulse_ms),
            "Sweeps delta over +-256 ustep (+-90 deg electrical); the rotor can jump when you ease off the lever.",
            "Firmware aborts on > %d counts travel / overspeed and drops torque; host also watches. Ctrl-C or power switch aborts." % args.abort_counts,
            "Output: %s" % d,
        ])
        rig.prepare()
        ensure_aligned(rig, allow_run=(args.method != "static"))
        n = 0
        if args.method in ("static", "both"):
            n += static(rig, args, d)
        if args.method in ("accel", "both"):
            n += accel(rig, args, d)
        write_bare_marker(rig, dict(method=args.method, runs=n, dir=d))
        print("\nT1 done: %d runs. Next: python torque_analyze.py t1 %s" % (n, d))
        return 0
    finally:
        rig.torque_off_all()


if __name__ == "__main__":
    sys.exit(main_guard(main))
