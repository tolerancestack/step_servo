#!/usr/bin/env python3
"""torque_t3.py — T3: velocity estimation noise, BARE motor.

For each estimator config the firmware records omega-hat plus the raw encoder frames:
  at REST      SPIN mode with speed 0: the field is held, the rotor sits on it
  at SPEED     SPIN mode at --speeds rev/s (open-loop field rotation = a known constant speed)
Configs (Test_VelMode / Test_Win / Test_Burst):
  A 0/1/1  one-tick difference at 2 kHz          B 0/4/1  4-tick window (the old damper's choice)
  C 1/4/1  4-tick regression, 1 read/tick         D 1/4/24 4-tick regression, 24 reads/tick (~80 kHz)
  E 1/8/24 8-tick regression                      F 2/4/24 observer (alpha-beta; tune L1/L2/G below)
The analysis also recomputes every estimator offline from the raw samples, so one capture
serves all. Analysis: torque_analyze.py t3 DIR.

  python torque_t3.py --port PORT --rig bare [--speeds 1,3] [--configs A,B,C,D,E,F]
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from torque_lib import (Rig, R, Abort, FAULTS, LIMP_FAULTS, OK_END, add_common, main_guard, out_dir, meta_for, write_capture_csv, TT_RUN)
import torque_t1 as t1

CONFIGS = {"A": (0, 1, 1), "B": (0, 4, 1), "C": (1, 4, 1), "D": (1, 4, 24), "E": (1, 8, 24), "F": (2, 4, 24)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common(ap, "t3")
    ap.add_argument("--speeds", default="1,3", help="constant speeds to test, rev/s (0 = rest is always run)")
    ap.add_argument("--configs", default="A,B,C,D,E,F")
    ap.add_argument("--obs-l1", type=int, default=64)
    ap.add_argument("--obs-l2", type=int, default=20)
    ap.add_argument("--obs-g", type=int, default=0, help="observer accel gain, 0.25 rev/s^2 per unit (0 = pure alpha-beta)")
    args = ap.parse_args()
    if args.rig != "bare":
        raise Abort("T3 runs on the BARE motor")
    speeds = [0.0] + [float(x) for x in args.speeds.split(",") if x]
    if max(speeds) > 5.0:
        raise Abort("speeds above 5 rev/s are not supported by this test (field-rate ramp is 5 rev/s^2)")
    cfgs = [c for c in args.configs.split(",") if c]
    rig = Rig(args)
    try:
        d = out_dir(args, "t3")
        rig.announce_and_confirm("T3 velocity estimation, BARE motor, speeds %s rev/s" % ["%g" % s for s in speeds], [
            "Torque ON at %.2f A RMS. The field holds (rest) or rotates open-loop at the listed speeds;" % (args.tl / 1000.0),
            "the bare rotor follows. Each run lasts ~%.1f-%.1f s; %d configs x %d speeds." % (1.5, 2.5, len(cfgs), len(speeds)),
            "Total rotation per run up to ~%d turns. Keep clear of the shaft. Ctrl-C or the power switch aborts." % int(max(speeds) * 2.5 + 1),
            "Output: %s" % d,
        ])
        rig.prepare()
        t1.ensure_aligned(rig)
        rig.w16(R["DMAX"], 256)
        rig.w8(R["OBS_L1"], args.obs_l1)
        rig.w8(R["OBS_L2"], args.obs_l2)
        rig.w16(R["OBS_G"], args.obs_g)
        rig.w8(R["VABORT"], 8)
        rig.w16(R["TRAVEL"], 30000)
        for sp in speeds:
            for c in cfgs:
                vm, win, burst = CONFIGS[c]
                ramp_s = sp / 5.0
                dur_ms = int((ramp_s + 1.2) * 1000)
                rig.wait_still()
                rig.start_watch()
                rig.w8(R["VELMODE"], vm)
                rig.w8(R["WIN"], win)
                rig.w8(R["BURST"], burst)
                rig.w16(R["SPIN"], int(round(sp * 100)))
                rig.w16(R["DUR"], dur_ms)
                rig.w8(R["CAP_CTL"], 0)
                rig.w8(R["CAP_CTL"], 1)
                print("config %s (vel %d win %d burst %d) at %.1f rev/s ..." % (c, vm, win, burst, sp), end=" ", flush=True)
                trig_sent = [False]

                def on_poll(st, t):
                    if st["state"] == TT_RUN and not trig_sent[0] and t > ramp_s + 0.35:
                        rig.w8(R["CAP_CTL"], 2)          # capture once the speed is steady
                        trig_sent[0] = True

                rig.run_mode(4, timeout_s=dur_ms / 1000.0 + 6.0, on_poll=on_poll, limit=10 ** 9)
                fault = rig.r8(R["FAULT"])
                cap = rig.read_capture() if fault in OK_END else None
                print(FAULTS.get(fault, fault), "|", ("%d samples" % cap["n"]) if cap else "NO CAPTURE (run did not happen or aborted)")
                if cap:
                    write_capture_csv(os.path.join(d, "vel_%s_s%g.csv" % (c, sp)),
                                      meta_for(rig, "t3", config=c, velmode=vm, win=win, burst=burst, speed=sp, fault=fault,
                                               obs_l1=args.obs_l1, obs_l2=args.obs_l2, obs_g=args.obs_g), cap)
                if fault in LIMP_FAULTS or rig.r8(R["TORQUE_ENABLE"]) == 0:
                    t1.recover(rig, None)
                time.sleep(0.4)
        print("\nT3 done. Next: python torque_analyze.py t3 %s" % d)
        return 0
    finally:
        rig.torque_off_all()


if __name__ == "__main__":
    sys.exit(main_guard(main))
