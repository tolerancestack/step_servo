#!/usr/bin/env python3
"""torque_t5.py — T5 SCAFFOLD ONLY (position -> velocity -> torque cascade). Not bench-proven.

Firmware mode 5: v_ref = clamp(Kp * (target - pos)), delta = (B/4) * (v_ref - omega-hat) / 16384.
Steps the target by +-N counts from the entry position and logs the capture. Run it only after T4
passes. Defaults are timid.   python torque_t5.py --port PORT --rig arm --b 800 --kp 300 --step 200
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from torque_lib import (Rig, R, Abort, FAULTS, LIMP_FAULTS, add_common, main_guard, out_dir, meta_for, write_capture_csv,
                        require_bare_ok)
import torque_t1 as t1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common(ap, "t5")
    ap.add_argument("--b", type=int, default=400, help="velocity-loop gain (Test_B units)")
    ap.add_argument("--kp", type=int, default=200, help="position gain, 0.01 1/s (200 = 2.0 1/s)")
    ap.add_argument("--vmax", type=int, default=4000, help="velocity limit, counts/s")
    ap.add_argument("--step", type=int, default=200, help="target step, counts")
    ap.add_argument("--dmax", type=int, default=128)
    ap.add_argument("--dur-ms", type=int, default=3000)
    args = ap.parse_args()
    rig = Rig(args)
    try:
        if args.rig == "arm":
            require_bare_ok(rig)
        d = out_dir(args, "t5")
        rig.announce_and_confirm("T5 cascade SCAFFOLD (%s): target steps of +-%d counts" % (args.rig, args.step), [
            "Torque ON at %.2f A RMS; the position->velocity->torque loop drives the %s to +%d then -%d counts." % (args.tl / 1000.0, args.rig, args.step, args.step),
            "Unproven code path: keep hands clear, power switch in reach.",
            "Output: %s" % d,
        ])
        rig.prepare()
        t1.ensure_aligned(rig)
        rig.w16(R["B"], args.b)
        rig.w16(R["CASC_KP"], args.kp)
        rig.w16(R["CASC_VMAX"], args.vmax)
        rig.w16(R["DMAX"], args.dmax)
        rig.w16(R["DUR"], args.dur_ms)
        rig.w16(R["TRAVEL"], max(3 * abs(args.step), 600))
        rig.w8(R["VABORT"], 4)
        rig.w8(R["VELMODE"], 1)
        rig.w8(R["BURST"], 24)
        rig.w8(R["CAP_DECIM"], 1)
        for k, tgt in enumerate((args.step, -args.step)):
            rig.ensure_torque()
            rig.start_watch()
            rig.w16(R["CASC_TARGET"], tgt)
            rig.w8(R["CAP_CTL"], 0)
            rig.w8(R["CAP_CTL"], 2)
            print("step %d -> target %+d counts ..." % (k, tgt), end=" ", flush=True)
            rig.run_mode(5, timeout_s=args.dur_ms / 1000.0 + 6, limit=max(3 * abs(args.step), 600))
            fault = rig.r8(R["FAULT"])
            cap = rig.read_capture()
            print(FAULTS.get(fault, fault), "|", ("%d samples" % cap["n"]) if cap else "NO CAPTURE")
            if cap:
                write_capture_csv(os.path.join(d, "casc_%d.csv" % k), meta_for(rig, "t5", target=tgt, b=args.b, kp=args.kp, fault=fault), cap)
            if fault in LIMP_FAULTS:
                t1.recover(rig, None)
        print("\nT5 done (scaffold). Next: python torque_analyze.py t5 %s" % d)
        return 0
    finally:
        rig.torque_off_all()


if __name__ == "__main__":
    sys.exit(main_guard(main))
