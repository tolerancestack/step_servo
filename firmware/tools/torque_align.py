#!/usr/bin/env python3
"""torque_align.py — find (or restore) the encoder <-> TMC2209 MSCNT electrical alignment.

  python torque_align.py --port PORT --rig bare            # align, report, save JSON
  python torque_align.py --port PORT --rig bare --verify   # align twice, compare Align_Off
  python torque_align.py --port PORT --rig bare --restore media/bringup/torque_align_1.json

Moves the field by 0 -> +64 -> +128 -> +192 ustep -> back (<= 60 deg electrical, ~ +-0.4 deg of
shaft) in five hold points; MSCNT is read at each. Needs torque ON (this script enables it, at
--tl, after the announcement). On the arm the rotor settles slowly: align on the BARE motor and
restore the numbers (the offset depends on the magnet, not on the load).
"""
import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from torque_lib import (Rig, R, Abort, FAULTS, LIMP_FAULTS, add_common, main_guard, out_dir, OUT_DIR, SIM_DIR)


def circ(a, b):
    d = (a - b) % 1024
    return d - 1024 if d > 512 else d


def do_align(rig, tag=""):
    rig.w8(R["ALIGN_STATUS"], 0)
    st = rig.run_mode(1, timeout_s=12.0, limit=rig.args.abort_counts)
    snap = rig.snapshot()
    snap["fault_name"] = FAULTS.get(snap["fault"], str(snap["fault"]))
    print("  align%s: status %d (2 = done)  sign %d (1 = MSCNT rises with encoder)  off %d  spread %d ustep  fault: %s"
          % (tag, snap["align_status"], snap["align_sign"], snap["align_off"], snap["ms_err"], snap["fault_name"]))
    return snap


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common(ap, "align")
    ap.add_argument("--verify", action="store_true", help="align twice and compare")
    ap.add_argument("--restore", metavar="JSON", help="write a saved alignment back (no motion) and exit")
    args = ap.parse_args()
    rig = Rig(args)
    try:
        if args.restore:
            d = json.load(open(args.restore))
            rig.w16(R["ALIGN_OFF"], d["align_off"])
            rig.w8(R["ALIGN_SIGN"], d["align_sign"])
            rig.w8(R["ALIGN_STATUS"], 4)
            print("restored Align_Off %d Align_Sign %d (status 4 = host-provided)" % (d["align_off"], d["align_sign"]))
            return 0
        md = rig.r8(R["MOTOR_DIR"])
        rig.announce_and_confirm("ALIGN (%s)" % args.rig, [
            "Torque turns ON at %d (%.2f A RMS) and the rotor is held by the field." % (args.tl, args.tl / 1000.0),
            "The field steps +64, +128, +192 ustep and back (<= 60 deg electrical = <= 1.2 deg of shaft).",
            "Takes about 2-3 s%s." % (" (+0.6 s direction probe first: Motor_Direction is unset)" if md == 0 else ""),
            "Rig: %s. Keep hands off the shaft. Abort: Ctrl-C or power switch." % args.rig,
        ])
        rig.prepare()
        rig.start_watch()
        a = do_align(rig)
        res = [a]
        if args.verify and a["align_status"] == 2:
            rig.ensure_torque()
            rig.start_watch()
            b = do_align(rig, " #2")
            res.append(b)
            if b["align_status"] == 2:
                print("  verify: Align_Off differs by %d ustep between the two runs (want <= 12)" % abs(circ(a["align_off"], b["align_off"])))
        ok = all(r["align_status"] == 2 for r in res)
        d = out_dir(args, "align")
        json.dump(dict(res[-1], rig=args.rig, id=args.id, time=time.strftime("%Y-%m-%d %H:%M:%S"), tl=args.tl, sim=int(rig.sim)),
                  open(os.path.join(d, "align.json"), "w"), indent=1)
        if ok:
            base = SIM_DIR if rig.sim else OUT_DIR
            os.makedirs(base, exist_ok=True)
            pth = os.path.join(base, "torque_align_%d.json" % args.id)
            json.dump(dict(res[-1], rig=args.rig, id=args.id, sim=int(rig.sim)), open(pth, "w"), indent=1)
            print("saved -> %s" % pth)
        else:
            print("ALIGN FAILED. Typical causes: ALIGN_DIR = wrong stored direction or rotor blocked;"
                  " ALIGN_STEP = MSCNT not advancing (driver UART/step wiring); NOISY = rotor not still.")
        return 0 if ok else 1
    finally:
        rig.torque_off_all()


if __name__ == "__main__":
    sys.exit(main_guard(main))
