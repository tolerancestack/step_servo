#!/usr/bin/env python3
"""ident.py - identify the field-angle -> rotor plant of ONE step_servo joint (firmware Test_Mode 6).

  python scara/ident.py --port PORT --rig arm --tls 500,1000          # real run, announces + needs YES
  python scara/ident.py --replay media/.../capture_tl1000.csv         # re-fit a saved capture, no serial port

What it does per Torque_Limit: torque on, wait until the shaft is still, make sure the
electrical alignment is known (restore from JSON or run ALIGN), program the chirp registers
(Id_Amp/F0/F1/Decim/Win 227-231), run Test_Mode 6 (the firmware holds the field at its entry
angle and adds a +-AMP ustep log chirp; the STS position loop is off meanwhile), download the
decimated capture, fit  G(s) = K0 wn^2/(s^2 + 2 zeta wn s + wn^2) exp(-s Td)  (scara/ident_fit.py),
print, and save CSV / JSON / Bode PNG. The summary file scara/ident_latest_id<ID>.json is what
scara/tune.py reads: kp_limit_per_s = 2 zeta wn is the stability-limit estimate for kp.

Safety (same rules as the torque tools): the run is ANNOUNCED and needs a typed YES (the only
bypass is --sim-autoconfirm on a pty, i.e. build/sim_pty); torque is cut on any exit by
torque_lib.Rig; the host aborts on > --abort-counts (default 120) of travel from the chirp start,
and the firmware has its own Id_Win window and Test_Travel. FOREARM OFF, ELBOW LIMP when the
shoulder is identified.

The orchestration core run_ident_session() only needs a tiny register-IO object (see
RigIO below), so scara/tune.py can run it over its own serial Bus.
"""
import argparse
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "firmware", "tools"))
from torque_lib import (R, REC, FAULTS, CAP_DONE, TT_IDLE, Abort, add_common, main_guard,  # noqa: E402
                        write_capture_csv, read_capture_csv, is_pty, OUT_DIR, SIM_DIR)
import ident_fit as F  # noqa: E402

RUNS_DIR = os.path.join(HERE, "ident_runs")
MAX_RECORDS = 3000                  # firmware buffer is 3072; stay clear of the edge
TICK_HZ = 2000.0
SCHEMA = 1


# ------------------------------------------------------------------ orchestration core
def _sm15(v):
    return -(v & 0x7FFF) if v & 0x8000 else v


def _still(io, max_s=6.0, thr_j=30, need=8):
    """Torque on and |Present_Speed| < thr_j for `need` polls (the firmware refuses a test entry
    while the STS loop is settling). Same semantics as Rig.wait_still."""
    t0 = time.time()
    ok = 0
    while time.time() - t0 < max_s:
        if io.r8(R["TORQUE_ENABLE"]) == 0:
            getattr(io, "rearm_off", lambda: None)()
            io.w8(R["TORQUE_ENABLE"], 1)
            io.sleep(1.6)
            ok = 0
            continue
        ok = ok + 1 if abs(_sm15(io.r16(58))) < thr_j else 0
        if ok >= need:
            return
        io.sleep(0.03)
    raise Abort("shaft did not come to rest within %.0f s (speed reg 58 still > %d)" % (max_s, thr_j))


def _run_mode(io, mode, timeout_s, limit, should_abort, poll_s=0.004):
    """Write Test_Mode and poll until the firmware is idle again, with the host runaway watch.
    Returns (fault, state)."""
    pos0 = io.position_counts()
    io.w8(R["MODE"], mode)
    t0 = time.time()
    while True:
        io.sleep(poll_s)
        d = io.read_block(R["FAULT"], 2)
        fault, state = d[0], d[1]
        if should_abort and should_abort():
            io.torque_off()
            raise Abort("aborted by the operator - torque off")
        moved = abs(io.position_counts() - pos0)
        if moved > limit:
            io.torque_off()
            raise Abort("RUNAWAY: moved %d counts (> %d) - torque cut" % (moved, limit))
        if state == TT_IDLE and io.r8(R["MODE"]) == 0:
            return fault, state
        if time.time() - t0 > timeout_s:
            io.torque_off()
            raise Abort("timeout waiting for the test to finish (state %d, fault %d) - torque off" % (state, fault))


def _ensure_alignment(io, params, limit, should_abort, log):
    status = io.r8(R["ALIGN_STATUS"])
    if status in (2, 4):
        log("  alignment already known (status %d, Align_Off %d)" % (status, io.r16(R["ALIGN_OFF"]) & 1023))
        return
    pth = params.get("align_json")
    if pth and os.path.exists(pth):
        d = json.load(open(pth))
        io.w16(R["ALIGN_OFF"], d["align_off"])
        io.w8(R["ALIGN_SIGN"], d["align_sign"])
        io.w8(R["ALIGN_STATUS"], 4)
        log("  alignment restored from %s (Align_Off %d, sign %d)" % (pth, d["align_off"], d["align_sign"]))
        return
    log("  no stored alignment: running ALIGN (field steps +-192 ustep, <= 1.2 deg of shaft)")
    io.w8(R["ALIGN_STATUS"], 0)
    fault, _ = _run_mode(io, 1, 12.0, limit, should_abort)
    st, off, sign = io.r8(R["ALIGN_STATUS"]), io.r16(R["ALIGN_OFF"]) & 1023, io.r8(R["ALIGN_SIGN"])
    log("  align: status %d  sign %d  off %d  fault %s" % (st, sign, off, FAULTS.get(fault, fault)))
    if st != 2:
        io.torque_off()
        raise Abort("ALIGN failed (status %d, fault %s)" % (st, FAULTS.get(fault, fault)))
    if pth:
        os.makedirs(os.path.dirname(pth), exist_ok=True)
        json.dump(dict(align_status=st, align_sign=sign, align_off=off, id=params.get("id"),
                       rig=params.get("rig"), time=time.strftime("%Y-%m-%d %H:%M:%S")), open(pth, "w"), indent=1)


def _read_capture(io):
    import numpy as np
    if io.r8(R["CAP_STATE"]) != CAP_DONE:
        return None
    n = io.r16(R["CAP_COUNT"])
    recs = []
    for i in range(0, n, 8):
        io.w16(R["CAP_IDX"], i)
        want = min(8, n - i)
        d = bytes(io.read_block(R["CAP_WIN"], 12 * want))
        for j in range(want):
            recs.append(REC.unpack_from(d, 12 * j))
    a = np.array(recs, dtype=np.int64).reshape(-1, 5)
    return dict(trig=io.r16(R["CAP_TRIG"]), n=n, t_us=a[:, 0], enc=a[:, 1], delta=a[:, 2], omega=a[:, 3], flags=a[:, 4])


def program_ident(io, p):
    """Write the chirp registers; returns the values actually used."""
    amp = int(min(max(round(p["amp"]), 1), 48))
    dur = float(min(max(p["dur_s"], 1.0), 12.0))
    f0 = float(p["f0_hz"])
    f1 = float(p["f1_hz"])
    f0_reg = int(min(max(round(f0 * 10), 1), 255))
    f1_reg = int(min(max(round(f1), 2), 200))
    if f1_reg <= f0_reg / 10.0:
        raise Abort("f1 (%d Hz) must be above f0 (%.1f Hz)" % (f1_reg, f0_reg / 10.0))
    dec_min = int(math.ceil(dur * TICK_HZ / MAX_RECORDS))
    decim = dec_min if not p.get("decim") else max(int(p["decim"]), dec_min)
    decim = min(decim, 16)
    win = int(min(max(p.get("win", 90), 1), 255))
    io.w8(R["ID_AMP"], amp)
    io.w8(R["ID_F0"], f0_reg)
    io.w8(R["ID_F1"], f1_reg)
    io.w8(R["ID_DECIM"], decim)
    io.w8(R["ID_WIN"], win)
    io.w16(R["DUR"], int(round(dur * 1000)))
    io.w8(R["VABORT"], 10)
    io.w8(R["CAP_CTL"], 0)
    io.w8(R["CAP_CTL"], 2)
    return dict(amp=amp, f0_hz=f0_reg / 10.0, f1_hz=float(f1_reg), dur_s=dur, decim=decim, win=win)


def run_ident_session(io, params, confirm=None, should_abort=None, log=print):
    """Identify the plant at each Torque_Limit in params['tl_list'].

    io: r8/r16/w8/w16/read_block(addr, n)/sleep(s)/position_counts()/torque_off() [+ rearm_off()].
    params: tl_list, amp, f0_hz, f1_hz, dur_s, decim (None = auto), win, id, rig, out_dir,
            align_json, abort_counts (default 120), port, latest_path (optional).
    Returns the summary dict (schema 1) that is also written to latest_path when given."""
    p = dict(abort_counts=120, win=90)
    p.update(params)
    limit = int(p["abort_counts"])
    os.makedirs(p["out_dir"], exist_ok=True)
    if confirm:
        confirm()
    runs, kp_lim = {}, {}
    try:
        for n, tl in enumerate(p["tl_list"]):
            log("\n== Torque_Limit %d (%.2f A RMS) ==" % (tl, tl / 1000.0))
            io.w16(R["TORQUE_LIMIT"], int(tl))
            for k in (R["MODE"], R["CAP_CTL"], R["CAP_DECIM"]):
                io.w8(k, 0)
            if io.r8(R["TORQUE_ENABLE"]) == 0:
                getattr(io, "rearm_off", lambda: None)()
                io.w8(R["TORQUE_ENABLE"], 1)
                io.sleep(1.6)
            _still(io)
            _ensure_alignment(io, p, limit, should_abort, log)
            _still(io)
            used = program_ident(io, p)
            log("  chirp %.1f-%.0f Hz, +-%d ustep (%.1f counts = %.2f deg mech), %.1f s, decim %d"
                % (used["f0_hz"], used["f1_hz"], used["amp"], used["amp"] / 3.125, used["amp"] / 3.125 * 360 / 16384.0,
                   used["dur_s"], used["decim"]))
            io.w8(R["TORQUE_ENABLE"], 1)
            fault, _ = _run_mode(io, 6, used["dur_s"] + 8.0, limit, should_abort)
            cs = io.r8(R["CAP_STATE"])
            if fault != 20 or cs != CAP_DONE:
                io.torque_off()
                raise Abort("ident run did not complete: Test_Fault %d = %s, Cap_State %d" % (fault, FAULTS.get(fault, fault), cs))
            cap = _read_capture(io)
            if cap is None:
                raise Abort("capture not available after the run")
            tag = "tl%d" % tl
            csv_path = os.path.join(p["out_dir"], "capture_%s.csv" % tag)
            meta = dict(test="ident", time=time.strftime("%Y-%m-%d %H:%M:%S"), id=p.get("id"), rig=p.get("rig"), tl=tl,
                        port=p.get("port"), amp=used["amp"], f0_hz=used["f0_hz"], f1_hz=used["f1_hz"],
                        dur_s=used["dur_s"], decim=used["decim"])
            write_capture_csv(csv_path, meta, cap)
            res, f, H = F.analyze(cap, used["f0_hz"], used["f1_hz"])
            png_path = os.path.join(p["out_dir"], "bode_%s.png" % tag)
            F.bode_plot(f, H, res, png_path)
            res.update(amp_ustep=used["amp"], capture_csv=csv_path, plot_png=png_path)
            json.dump(res, open(os.path.join(p["out_dir"], "fit_%s.json" % tag), "w"), indent=1)
            runs[str(tl)] = res
            kp_lim[str(tl)] = 2.0 * res["zeta"] * res["wn_rad_s"]
            log("  fit: %.2f Hz  zeta %.3f  delay %.2f ms  K0 %.2f  rms %.2f" % (res["f_hz"], res["zeta"], res["delay_s"] * 1e3, res["dc_gain"], res["fit_rms_rel"]))
            for w in res["warnings"]:
                log("  WARNING: " + w)
            if n + 1 < len(p["tl_list"]):
                _still(io, max_s=10.0)
    finally:
        io.torque_off()
    return summarize(p, runs, kp_lim, log)


def summarize(p, runs, kp_lim, log=print):
    k_ok = None
    tls = sorted(int(t) for t in runs)
    if len(tls) >= 2:
        a, b = runs[str(tls[0])], runs[str(tls[-1])]
        scale = (b["wn_rad_s"] / a["wn_rad_s"]) ** 2
        tl_ratio = tls[-1] / float(tls[0])
        k_ok = bool(0.7 <= scale / tl_ratio <= 1.3)
        log("\nwn^2 scales x%.2f for TL x%.2f (expect ~1.0)%s" % (scale, tl_ratio, "" if k_ok else "   <- NOT linear in torque limit"))
    out = dict(schema=SCHEMA, id=p.get("id"), time=time.strftime("%Y-%m-%d %H:%M:%S"), rig=p.get("rig"), port=p.get("port"),
               runs={t: {k: r[k] for k in ("wn_rad_s", "f_hz", "zeta", "delay_s", "dc_gain", "fit_rms_rel", "amp_ustep",
                                           "warnings", "capture_csv", "plot_png")} for t, r in runs.items()},
               k_scaling_ok=k_ok, kp_limit_per_s=kp_lim)
    if p.get("latest_path"):
        json.dump(out, open(p["latest_path"], "w"), indent=1)
        log("wrote %s" % p["latest_path"])
    return out


def print_table(out, log=print):
    log("\n%6s %8s %8s %7s %9s %6s %8s %12s" % ("TL", "f_hz", "wn", "zeta", "delay_ms", "K0", "fit_rms", "kp_lim(1/s)"))
    for t in sorted(out["runs"], key=int):
        r = out["runs"][t]
        log("%6s %8.2f %8.1f %7.3f %9.2f %6.2f %8.3f %12.1f" % (t, r["f_hz"], r["wn_rad_s"], r["zeta"], r["delay_s"] * 1e3,
                                                              r["dc_gain"], r["fit_rms_rel"], out["kp_limit_per_s"][t]))
        for w in r["warnings"]:
            log("       ! " + w)


# ------------------------------------------------------------------ Rig-backed register IO
class RigIO:
    """Adapter over torque_lib.Rig (guaranteed torque-off, shoulder board `rig.sid`)."""

    def __init__(self, rig):
        self.rig = rig

    def r8(self, a):
        return self.rig.r8(a)

    def r16(self, a):
        return self.rig.r16(a)

    def w8(self, a, v):
        self.rig.w8(a, v)

    def w16(self, a, v):
        self.rig.w16(a, v)

    def read_block(self, a, n):
        return self.rig._retry(lambda: self.rig.bus.read(self.rig.sid, a, n))

    def sleep(self, s):
        time.sleep(s)

    def position_counts(self):
        return self.rig.position_counts()

    def torque_off(self):
        self.rig.torque_off_all()

    def rearm_off(self):
        self.rig.rearm_off()


# ------------------------------------------------------------------ replay
def replay(path, args):
    meta, cap = read_capture_csv(path)
    f0 = args.f0 if args.f0 is not None else float(meta.get("f0_hz", 1.0))
    f1 = args.f1 if args.f1 is not None else float(meta.get("f1_hz", 30.0))
    res, f, H = F.analyze(cap, f0, f1)
    stem = os.path.splitext(os.path.abspath(path))[0]
    outd = args.out or os.path.dirname(stem)
    os.makedirs(outd, exist_ok=True)
    base = os.path.join(outd, os.path.basename(stem))
    F.bode_plot(f, H, res, base + "_fit.png")
    json.dump(res, open(base + "_fit.json", "w"), indent=1)
    print("replay %s: %.2f Hz  wn %.1f rad/s  zeta %.3f  delay %.2f ms  K0 %.2f  rms %.3f" % (
        path, res["f_hz"], res["wn_rad_s"], res["zeta"], res["delay_s"] * 1e3, res["dc_gain"], res["fit_rms_rel"]))
    for w in res["warnings"]:
        print("  WARNING: " + w)
    print("wrote %s_fit.json / _fit.png" % base)
    return 0


# ------------------------------------------------------------------ CLI
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common(ap, "ident")
    ap.set_defaults(abort_counts=120)
    ap.add_argument("--tls", default=None, help="comma list of Torque_Limit values to identify at, e.g. 500,1000 (default: --tl)")
    ap.add_argument("--amp", type=float, default=10, help="chirp amplitude, ustep (1..48; default 10 = 3.2 counts = 0.2 deg mech)")
    ap.add_argument("--f0", type=float, default=None, help="chirp start Hz (default 1.0)")
    ap.add_argument("--f1", type=float, default=None, help="chirp end Hz (default 30)")
    ap.add_argument("--dur", type=float, default=6.0, help="chirp duration, s (1..12; default 6)")
    ap.add_argument("--decim", type=int, default=0, help="capture decimation in 0.5 ms ticks (default auto: fills <= 3000 records)")
    ap.add_argument("--win", type=int, default=90, help="firmware abort window, encoder counts from the hold (default 90)")
    ap.add_argument("--align-json", default=None, help="saved alignment to restore (default <media/bringup>/torque_align_<id>.json)")
    ap.add_argument("--note", default="", help="free text stored in the summary")
    ap.add_argument("--replay", metavar="CSV", help="fit a saved capture CSV; no serial port is opened")
    if "--replay" in sys.argv:                      # replay needs neither a port nor a rig
        for a in ap._actions:
            if a.dest in ("port", "rig"):
                a.required = False
    args = ap.parse_args()
    if args.replay:
        return replay(args.replay, args)
    from torque_lib import Rig                      # only the CLI builds a Rig (opens the port)
    f0 = 1.0 if args.f0 is None else args.f0
    f1 = 30.0 if args.f1 is None else args.f1
    tl_list = [int(x) for x in args.tls.split(",")] if args.tls else [args.tl]
    base = SIM_DIR if is_pty(args.port) else OUT_DIR
    align_json = args.align_json or os.path.join(base, "torque_align_%d.json" % args.id)
    out_dir = args.out or os.path.join(RUNS_DIR, "%s_id%d" % (time.strftime("%Y%m%d_%H%M%S"), args.id))
    rig = Rig(args)
    io = RigIO(rig)
    params = dict(tl_list=tl_list, amp=args.amp, f0_hz=f0, f1_hz=f1, dur_s=args.dur, decim=args.decim or None, win=args.win,
                  id=args.id, rig=args.rig, port=args.port, out_dir=out_dir, align_json=align_json,
                  abort_counts=args.abort_counts, note=args.note,
                  latest_path=os.path.join(HERE, "ident_latest_id%d.json" % args.id))

    def confirm():
        rig.announce_and_confirm("PLANT IDENTIFICATION, joint ID %d (%s)" % (args.id, args.rig), [
            "FOREARM OFF, elbow motor limp/unpowered. Keep hands off the arm.",
            "Torque comes ON at Torque_Limit %s (%s A RMS) and the rotor is held by the field."
            % (",".join(str(t) for t in tl_list), ",".join("%.2f" % (t / 1000.0) for t in tl_list)),
            "Field chirp +-%g ustep (= %.2f deg mech) sweeping %.1f-%.0f Hz for %.1f s, once per Torque_Limit."
            % (args.amp, args.amp / 3.125 * 360 / 16384.0, f0, f1, args.dur),
            "The arm will buzz/shake at its resonance (a few degrees at most). Abort: Ctrl-C or the power switch.",
            "Aborts by itself on > %d encoder counts of travel (firmware window %d). Expected hold afterwards: STS loop, torque on, then OFF at exit."
            % (args.abort_counts, args.win),
        ])

    try:
        out = run_ident_session(io, params, confirm=confirm, log=print)
        print_table(out)
        print("run folder: %s" % out_dir)
        return 0
    finally:
        rig.torque_off_all()


if __name__ == "__main__":
    sys.exit(main_guard(main))
