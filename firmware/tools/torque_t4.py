#!/usr/bin/env python3
"""torque_t4.py — T4 GO/NO-GO: shoulder on the arm, pure torque-mode damping, hand flick.

Firmware mode 3: field = rotor - (B/4) * omega-hat  (ustep, omega in rev/s). NO position loop
and no hold: the arm is free except for the damping torque, so after a flick the velocity
should decay as exp(-t/tau) with tau = J/c. Analysis converts that to the damping ratio the
same damping would give the OPEN-LOOP 5.6 Hz resonance and brackets the gain margin from the
B at which it goes unstable (torque_analyze.py t4 DIR; pass bar is the single constant block
at the top of torque_analyze.py).

Sweep B upward and STOP at the first sign of chatter or a limp fault (the script does too).
Per B: --flicks flicks. The script announces each B and waits for you; then you flick the
shoulder by hand when told. The capture starts on the first |omega| > --thr rev/s.

  python torque_t4.py --port PORT --rig arm --bs 0,100,200,400,800,1600,3200 [--elbow-id 2]
Travel: a flick moves the arm, so the host abort here defaults to 2500 counts (55 deg) and the
firmware limit to 2000 (44 deg): start each flick near mid-range, well away from the clamps.
Preconditions: a bare-motor T1 run is on record (torque_t1.py --rig bare), board aligned
(torque_align.py), elbow arranged how you want it (limp / holding) and written in the log.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from torque_lib import (Rig, R, Abort, FAULTS, LIMP_FAULTS, OK_END, add_common, main_guard, out_dir, meta_for, write_capture_csv,
                        require_bare_ok, TT_RUN, CAP_DONE, CAP_TRIG)
import torque_t1 as t1
from sts_cli import sm_decode


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common(ap, "t4")
    ap.add_argument("--bs", default="0,500,1000,2000,4000,8000,16000",
                    help="Test_B values to sweep (delta = -(B/4)*omega[rev/s] ustep). Expect zeta_eq ~ B*w_n/409600, i.e. ~3500 for 0.3 at 5.6 Hz")
    ap.add_argument("--flicks", type=int, default=3)
    ap.add_argument("--dmax", type=int, default=192, help="|delta| clamp, ustep (default 192 = 67.5 deg electrical, 92%% of peak torque)")
    ap.add_argument("--vabort", type=int, default=4, help="overspeed abort, rev/s")
    ap.add_argument("--travel", type=int, default=2000, help="firmware runaway limit, counts from entry (2000 = 44 deg)")
    ap.add_argument("--thr", type=float, default=0.05, help="capture trigger, rev/s")
    ap.add_argument("--window-s", type=float, default=20.0, help="how long to wait for a flick")
    ap.add_argument("--velmode", type=int, default=1, help="0 diff, 1 regression (default), 2 observer")
    ap.add_argument("--win", type=int, default=4)
    ap.add_argument("--burst", type=int, default=24, help="encoder reads per tick for the estimator (capture is decimated to 1/tick: 1.5 s)")
    ap.add_argument("--ks", type=int, default=0, help="optional virtual spring (ustep per 100 counts); 0 = pure damping")
    ap.add_argument("--skip-bare-check", action="store_true", help="NOT recommended")
    ap.add_argument("--note", default="", help="free text for the log: elbow state, arm pose, etc.")
    ap.add_argument("--elbow-unreachable", action="store_true",
                    help="acknowledge that this port cannot reach the elbow (board USB port): the elbow must be LIMP or unpowered")
    ap.set_defaults(abort_counts=2500)          # a flick IS travel: host limit just above the firmware's 2000
    args = ap.parse_args()
    if args.abort_counts <= args.travel:
        raise Abort("--abort-counts (%d) must be above --travel (%d) so the firmware limit acts first" % (args.abort_counts, args.travel))
    if args.rig != "arm":
        raise Abort("T4 is the arm test; use --rig arm (bare-motor work is T1-T3)")
    if not args.elbow_id and not args.elbow_unreachable:
        raise Abort("T4 on the arm: pass --elbow-id 2 (bus adapter, so every exit cuts BOTH joints) or --elbow-unreachable"
                    " (USB port; you confirm the elbow is limp/unpowered)")
    rig = Rig(args)
    try:
        if not args.skip_bare_check:
            require_bare_ok(rig)
        d = out_dir(args, "t4")
        bs = [int(x) for x in args.bs.split(",")]
        rig.announce_and_confirm("T4 damping on the ARM, B sweep %s" % bs, [
            "Shoulder torque ON at %.2f A RMS, pure damping torque, NO position hold: the arm is free to coast/drift." % (args.tl / 1000.0),
            "You flick the shoulder by hand per prompt; elbow id %s (%s)." % (args.elbow_id or "-", args.note or "state not noted"),
            "Aborts: > %d counts host-side, firmware travel %d, overspeed %d rev/s, any limp fault -> torque off both joints." % (args.abort_counts, args.travel, args.vabort),
            "Stop the sweep yourself at the first chatter/buzz: Ctrl-C or the power switch.",
            "Output: %s" % d,
        ])
        rig.prepare()
        if rig.r8(R["ALIGN_STATUS"]) not in (2, 4):
            raise Abort("shoulder is not aligned: run torque_align.py (bare) and --restore it, or align now")
        rig.w16(R["DMAX"], args.dmax)
        rig.w16(R["TRAVEL"], args.travel)
        rig.w8(R["VABORT"], args.vabort)
        rig.w8(R["VELMODE"], args.velmode)
        rig.w8(R["WIN"], args.win)
        rig.w8(R["BURST"], args.burst)
        rig.w8(R["CAP_DECIM"], 1)
        rig.w16(R["CAP_THR"], int(round(args.thr * 1000)))
        rig.w16(R["KS"], args.ks)
        rig.w16(R["DELTA"], 0)
        rig.w8(R["FAST"], 1)
        summary = []
        for B in bs:
            for fl in range(args.flicks):
                if not (args.sim_autoconfirm and rig.sim):
                    ans = input("\nB = %d, flick %d/%d. Hands ready. Enter = start damping and wait for your flick, q = end sweep: " % (B, fl + 1, args.flicks))
                    if ans.strip().lower() == "q":
                        raise Abort("sweep ended by operator")
                rig.wait_still()
                rig.start_watch()
                rig.w16(R["B"], B)
                rig.w16(R["DUR"], int((args.window_s + 3) * 1000))
                rig.w8(R["CAP_CTL"], 0)
                rig.w8(R["CAP_CTL"], 3)
                rig.w8(R["MODE"], 3)
                print("  damping ON (B=%d). FLICK THE SHOULDER NOW (within %.0f s)." % (B, args.window_s))
                t0 = time.time()
                done = False
                while time.time() - t0 < args.window_s + 3:
                    time.sleep(0.02)
                    rig.check_abort()
                    st = rig.snapshot()
                    if st["state"] == 0 and st["mode"] == 0:
                        break                                          # firmware ended it (fault / timer)
                    cs = rig.r8(R["CAP_STATE"])
                    if cs == CAP_DONE:
                        done = True
                        break
                # let the damping stop the arm before ending (an exit while still moving fast ends in a
                # HANDOVER_SPEED limp, which is safe but not an instability)
                t_wait = time.time()
                while time.time() - t_wait < 4.0 and rig.r8(R["MODE"]) != 0:
                    rig.check_abort()
                    if abs(sm_decode(rig.r16(58), 15)) < 30:
                        break
                    time.sleep(0.02)
                rig.w8(R["MODE"], 0)
                t_end = time.time()
                while time.time() - t_end < 3.0:
                    st = rig.snapshot()
                    if st["state"] == 0 and st["mode"] == 0:
                        break
                    time.sleep(0.02)
                fault = rig.r8(R["FAULT"])
                cap = rig.read_capture() if fault in OK_END or fault in LIMP_FAULTS else None
                print("  end: %s | %s" % (FAULTS.get(fault, fault), ("%d samples" % cap["n"]) if cap else "NO CAPTURE (no flick seen)"))
                if cap:
                    write_capture_csv(os.path.join(d, "damp_B%04d_f%d.csv" % (B, fl)),
                                      meta_for(rig, "t4", B=B, flick=fl, dmax=args.dmax, velmode=args.velmode, win=args.win, burst=args.burst,
                                               ks=args.ks, fault=fault, note=args.note), cap)
                summary.append((B, fl, fault, bool(cap)))
                if fault == 8:
                    print("  (ended limp because the arm was still moving at the exit: not an instability; re-enabling)")
                    t1.recover(rig, None)
                elif fault in LIMP_FAULTS:
                    print("  LIMP FAULT at B=%d: stopping the sweep (this IS the stability data point)." % B)
                    t1.recover(rig, None)
                    raise Abort("limp fault %s at B=%d" % (FAULTS.get(fault), B))
                time.sleep(0.5)
        print("\nT4 done. Next: python torque_analyze.py t4 %s" % d)
        return 0
    finally:
        rig.torque_off_all()


if __name__ == "__main__":
    sys.exit(main_guard(main))
