#!/usr/bin/env python3
"""torque_t2.py — T2: torque latency (command -> motion onset), BARE motor.

The firmware holds delta = 0 for --pre-ms after RUN starts, then steps to +-delta on its own
clock (Test_Step_ms), so the host's USB jitter is not in the measurement. The capture ring
(trigger = the delta step) keeps pre-trigger history; with --burst 24 the encoder is sampled
at ~80 kHz while the loop idles. Free rotor: --delta 16 at 0.3 A accelerates the bare motor to
a few rev/s in 20 ms, then the firmware brakes it. Analysis: torque_analyze.py t2 DIR.

  python torque_t2.py --port PORT --rig bare [--delta 16] [--repeats 10] [--burst 24]
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from torque_lib import (Rig, R, Abort, FAULTS, LIMP_FAULTS, OK_END, add_common, main_guard, out_dir, meta_for, write_capture_csv)
import torque_t1 as t1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common(ap, "t2")
    ap.add_argument("--delta", type=int, default=16, help="step size, ustep (alternates sign)")
    ap.add_argument("--repeats", type=int, default=10)
    ap.add_argument("--pre-ms", type=int, default=10, help="time at delta 0 before the step")
    ap.add_argument("--post-ms", type=int, default=20, help="time after the step")
    ap.add_argument("--burst", type=int, default=24, help="encoder reads per tick (1 = plain 2 kHz, up to 24)")
    ap.add_argument("--fast", type=int, default=1, help="1 = bunch STEP pulses (lowest latency), 0 = spread over the tick")
    args = ap.parse_args()
    if args.rig != "bare":
        raise Abort("T2 runs on the BARE motor (free rotor accelerates quickly)")
    if abs(args.delta) > 64 or abs(args.delta) < 12:
        raise Abort("--delta must be 12..64 ustep (below 12 the firmware's step trigger does not fire; above 64 a bare rotor spins too fast)")
    rig = Rig(args)
    try:
        d = out_dir(args, "t2")
        rig.announce_and_confirm("T2 torque latency, BARE motor, %d steps of +-%d ustep" % (args.repeats, args.delta), [
            "Torque ON at %.2f A RMS. Free rotor: each step spins it up for %d ms (a few rev/s, <= ~700 counts)," % (args.tl / 1000.0, args.post_ms),
            "then the firmware brakes it. %d repeats, %s, bunched STEP = %d." % (args.repeats, "alternating +/-", args.fast),
            "Keep fingers and cables clear of the shaft. Ctrl-C or the power switch aborts.",
            "Output: %s" % d,
        ])
        rig.prepare()
        t1.ensure_aligned(rig)
        rig.w16(R["DMAX"], 128)
        rig.w16(R["DUR"], args.pre_ms + args.post_ms)
        rig.w16(R["STEP_MS"], args.pre_ms)
        rig.w16(R["TRAVEL"], 2500)
        rig.w8(R["VABORT"], 8)
        rig.w8(R["BURST"], args.burst)
        rig.w8(R["FAST"], args.fast)
        got = 0
        for k in range(args.repeats):
            delta = args.delta if k % 2 == 0 else -args.delta
            rig.wait_still()
            rig.start_watch()
            rig.w16(R["DELTA"], delta)
            rig.w8(R["CAP_CTL"], 0)
            rig.w8(R["CAP_CTL"], 1)
            print("[%d/%d] step 0 -> %+d ustep ..." % (k + 1, args.repeats, delta), end=" ", flush=True)
            rig.run_mode(2, timeout_s=5.0, limit=6000)
            fault = rig.r8(R["FAULT"])
            cap = rig.read_capture() if fault in OK_END else None
            print(FAULTS.get(fault, fault), "| %s" % ("%d samples, trigger at %d" % (cap["n"], cap["trig"]) if cap else "NO CAPTURE (run did not happen or aborted)"))
            if cap:
                write_capture_csv(os.path.join(d, "step_%02d.csv" % k),
                                  meta_for(rig, "t2", delta=delta, burst=args.burst, fast=args.fast, pre_ms=args.pre_ms, post_ms=args.post_ms,
                                           fault=fault), cap)
                got += 1
            if fault in LIMP_FAULTS or rig.r8(R["TORQUE_ENABLE"]) == 0:
                t1.recover(rig, None)
            time.sleep(0.5)
        print("\nT2 done: %d captures. Next: python torque_analyze.py t2 %s" % (got, d))
        return 0
    finally:
        rig.torque_off_all()


if __name__ == "__main__":
    sys.exit(main_guard(main))
