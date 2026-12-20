#!/usr/bin/env python3
"""torque_lib.py — shared plumbing for the torque-feasibility bench tools
(torque_align.py, torque_t1..t5.py; analysis in torque_analyze.py).

SAFETY RULES BUILT IN (every test script goes through these):
  * every motion test is ANNOUNCED (what moves, how far/fast, current) and needs the
    operator to type YES (Taylor present and watching). The only bypass is
    --sim-autoconfirm, accepted ONLY when --port is a pseudo-terminal (build/sim_pty).
  * torque is turned off on ANY exit (finally blocks + SIGINT/SIGTERM + atexit): Test_Mode := 0,
    Torque_Enable := 0 on the shoulder and, when --elbow-id is given, on the elbow.
  * host-side runaway watch: any unexpected travel beyond --abort-counts encoder counts
    (default 300) cuts torque on both joints. The firmware has its own Test_Travel limit.
  * the first torque test is on the BARE motor: scripts demand --rig bare|arm; T4 (arm)
    refuses to run until a bare-motor T1 run has been recorded (marker file).
  * conservative defaults (Torque_Limit 300 = 0.3 A RMS bare, short durations).
Nothing here opens a serial port until a rig object is constructed with --port.
"""
import argparse
import atexit
import csv
import json
import os
import re
import signal
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sts_cli import Bus, sm_decode, R_POS, R_TORQUE, R_LOCK, R_MOTOR_DIR  # noqa: E402

try:
    import numpy as np
except ImportError:  # the capture reader needs numpy; plain register access does not
    np = None

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.dirname(HERE)
ROOT = os.path.dirname(FW)
OUT_DIR = os.path.join(ROOT, "media", "bringup")
MARKER = os.path.join(OUT_DIR, "torque_bare_ok.json")
SIM_DIR = os.path.join(OUT_DIR, "sim_check")        # everything produced against build/sim_pty goes here, never beside real data
SIM_MARKER = os.path.join(SIM_DIR, "torque_bare_ok.json")

# ---- registers (core/control_table.h) -------------------------------------------------
R = dict(
    MODE=77, DELTA=78, B=80, DMAX=82, SPIN=84, VELMODE=86, WIN=87, BURST=88, FAST=89,
    ALIGN_STATUS=90, ALIGN_SIGN=91, ALIGN_OFF=92, FAULT=94, STATE=95, MSCNT=96, MSERR=98,
    OBS_G=100, OBS_L1=102, OBS_L2=103, LP=104, VABORT=105, TRAVEL=106, DUR=108, CAP_THR=110,
    CASC_KP=112, CASC_VMAX=114, CASC_TARGET=116, CAP_CTL=118, CAP_STATE=119, CAP_COUNT=120,
    CAP_TRIG=122, CAP_IDX=124, KS=126, CAP_WIN=128, STEP_MS=224, CAP_DECIM=226,
    TORQUE_LIMIT=48, TORQUE_ENABLE=40, GOAL=42, PRESENT=56, MOTOR_DIR=39,
    ID_AMP=227, ID_F0=228, ID_F1=229, ID_DECIM=230, ID_WIN=231,
    KP_RANGE=232, DAMP_DB=233, FIELD_DAMP=74, P_COEF=21,
)
MODE_NAMES = {0: "off", 1: "align", 2: "torque", 3: "damp", 4: "spin", 5: "cascade", 6: "ident"}
STATE_NAMES = {0: "idle", 1: "aligning", 2: "entering", 3: "running", 4: "exiting"}
TT_IDLE, TT_ALIGN, TT_ENTER, TT_RUN, TT_EXIT = range(5)
CAP_IDLE, CAP_ARMED, CAP_TRIG, CAP_DONE = range(4)
FAULTS = {
    0: "none", 1: "REFUSED (preconditions not met)", 2: "NOT_ALIGNED", 3: "RUN_LOST (torque dropped)",
    4: "ENCODER", 5: "MSCNT_DRIFT (limp)", 6: "RUNAWAY travel (limp)", 7: "OVERSPEED (limp)",
    8: "HANDOVER_SPEED (limp)", 9: "BAD_MODE", 10: "MSCNT_TIMEOUT", 11: "ALIGN_STEP", 12: "ALIGN_RETURN",
    13: "ALIGN_DIR (rotor did not follow)", 14: "ALIGN_NOISY", 15: "LOST_SYNC",
    20: "done (timer)", 21: "done (host)", 22: "align done",
}
LIMP_FAULTS = {5, 6, 7, 8}
OK_END = {20, 21, 22}               # codes a run that really happened ends with
REC = struct.Struct("<IHhhH")          # t_us, enc, delta, omega(0.001 rev/s), flags  (12 bytes)
COUNTS_PER_REV = 16384.0
USTEP_PER_COUNT = 3.125


class Abort(Exception):
    pass


def is_pty(port):
    return bool(re.match(r"^/dev/(ttys\d+|pts/\d+)$", port or ""))


def add_common(ap, test_name):
    ap.add_argument("--port", required=True,
                    help="serial port (NO default on purpose). Board USB STS port, bus adapter, or build/sim_pty's /dev/ttysNNN")
    ap.add_argument("--baud", type=int, default=115200, help="115200 on a board's USB STS port; 1000000 on the bus adapter")
    ap.add_argument("--id", type=int, default=1, help="shoulder board ID (default 1)")
    ap.add_argument("--elbow-id", type=int, default=0,
                    help="elbow ID to ALSO torque off on exit (needs the bus adapter; 0 = not reachable/none)")
    ap.add_argument("--rig", choices=["bare", "arm"], required=True, help="bare motor or the shoulder on the arm")
    ap.add_argument("--tl", type=int, default=300, help="Torque_Limit, 1000 = 1.0 A RMS (default 300 = 0.3 A)")
    ap.add_argument("--abort-counts", type=int, default=300,
                    help="host-side abort: unexpected travel from the start, encoder counts (16384/rev)")
    ap.add_argument("--out", default=None, help="output directory (default media/bringup/torque_%s_<stamp>)" % test_name)
    ap.add_argument("--sim-autoconfirm", action="store_true",
                    help="skip the YES prompts. ONLY honoured when --port is a pty (sim_pty); refused on real ports")
    return ap


def stamp():
    return time.strftime("%Y%m%d_%H%M%S")


class Rig:
    """The shoulder board (and optionally the elbow) with guaranteed torque-off."""

    def __init__(self, args):
        self.args = args
        self.sid = args.id
        self.elbow = args.elbow_id
        self.sim = is_pty(args.port)
        if args.sim_autoconfirm and not self.sim:
            raise Abort("--sim-autoconfirm is only allowed on a pty (build/sim_pty); refusing on %s" % args.port)
        self.bus = Bus(args.port, args.baud)
        self.pos0 = None
        self._last = None
        self._unw = 0
        self._off_done = False
        atexit.register(self.torque_off_all)
        for sg in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sg, self._on_signal)

    # ---- low level -------------------------------------------------------------------
    def _retry(self, fn, tries=4):
        last = None
        for _ in range(tries):
            try:
                return fn()
            except IOError as e:
                last = e
                time.sleep(0.01)
        raise last

    def r8(self, a):
        return self._retry(lambda: self.bus.read(self.sid, a, 1))[0]

    def r16(self, a):
        d = self._retry(lambda: self.bus.read(self.sid, a, 2))
        return d[0] | d[1] << 8

    def s16(self, a):
        v = self.r16(a)
        return v - 65536 if v >= 32768 else v

    def w8(self, a, v):
        self._retry(lambda: self.bus.write(self.sid, a, [int(v) & 0xFF]))

    def w16(self, a, v):
        v = int(v) & 0xFFFF
        self._retry(lambda: self.bus.write(self.sid, a, [v & 0xFF, v >> 8]))

    # ---- position / state ------------------------------------------------------------
    def position_counts(self):
        """Unwrapped encoder counts (16384/rev) from Present_Position (4096/rev)."""
        j = sm_decode(self.r16(R["PRESENT"]), 15)
        if self._last is None:
            self._last, self._unw = j, j
        else:
            d = j - self._last
            if d > 2048:
                d -= 4096
            if d < -2048:
                d += 4096
            self._unw += d
            self._last = j
        return self._unw * 4

    def state(self):
        d = self._retry(lambda: self.bus.read(self.sid, R["FAULT"], 2))
        return dict(fault=d[0], state=d[1])

    def snapshot(self):
        return dict(
            mode=self.r8(R["MODE"]), state=self.r8(R["STATE"]), fault=self.r8(R["FAULT"]),
            torque=self.r8(R["TORQUE_ENABLE"]), align_status=self.r8(R["ALIGN_STATUS"]),
            align_sign=self.r8(R["ALIGN_SIGN"]), align_off=self.r16(R["ALIGN_OFF"]) & 1023,
            ms_err=self.r16(R["MSERR"]), tl=self.r16(R["TORQUE_LIMIT"]), motor_dir=self.r8(R["MOTOR_DIR"]),
        )

    # ---- torque off, always ----------------------------------------------------------
    def torque_off_all(self):
        if self._off_done:
            return
        for sid, tm in ((self.sid, True), (self.elbow, False)):
            if not sid:
                continue
            for attempt in range(4):
                try:
                    if tm:
                        self.bus.write(sid, R["MODE"], [0])
                    self.bus.write(sid, R["TORQUE_ENABLE"], [0])
                    break
                except Exception:
                    time.sleep(0.02)
            else:
                print("!! could not confirm torque OFF on ID %d - REMOVE POWER" % sid, file=sys.stderr)
        self._off_done = True

    def _on_signal(self, signum, frame):
        raise KeyboardInterrupt()

    def rearm_off(self):
        self._off_done = False

    # ---- host-side runaway watch -----------------------------------------------------
    def start_watch(self):
        self.pos0 = self.position_counts()

    def check_abort(self, limit=None):
        limit = self.args.abort_counts if limit is None else limit
        if self.pos0 is None:
            return
        d = abs(self.position_counts() - self.pos0)
        if d > limit:
            self.torque_off_all()
            raise Abort("RUNAWAY: moved %d counts (> %d) - torque cut on both joints" % (d, limit))

    # ---- operator interaction --------------------------------------------------------
    def announce_and_confirm(self, title, lines):
        w = 78
        print("\n" + "=" * w)
        print(" MOTION TEST: " + title)
        for ln in lines:
            print("   " + ln)
        print("=" * w)
        if self.args.sim_autoconfirm and self.sim:
            print(" [sim pty] auto-confirmed")
            return
        ans = input(" Is Taylor PRESENT and WATCHING with a hand on the power switch? Type YES to run: ")
        if ans.strip() != "YES":
            raise Abort("not confirmed")

    # ---- common sequences ------------------------------------------------------------
    def prepare(self, tl=None, settle_s=1.6):
        """Explicit host action: set a conservative Torque_Limit and enable torque."""
        self.w16(R["TORQUE_LIMIT"], self.args.tl if tl is None else tl)
        for k in (R["MODE"], R["CAP_CTL"], R["CAP_DECIM"]):
            self.w8(k, 0)
        self.w8(R["TORQUE_ENABLE"], 1)
        time.sleep(settle_s)
        st = self.snapshot()
        if not st["torque"]:
            raise Abort("torque did not stay on after enable (fault?) %s" % st)

    def ensure_torque(self, settle_s=1.6):
        if self.r8(R["TORQUE_ENABLE"]) == 0:
            self.w8(R["TORQUE_ENABLE"], 1)
            time.sleep(settle_s)

    def wait_still(self, max_s=6.0, thr_j=30, need=8):
        """Wait until the shaft is still (|Present_Speed| < thr_j units/s for `need` polls) and torque is on:
        the firmware refuses a test entry while the STS loop is still settling."""
        t0 = time.time()
        ok = 0
        while time.time() - t0 < max_s:
            if self.r8(R["TORQUE_ENABLE"]) == 0:
                self.rearm_off()
                self.w8(R["TORQUE_ENABLE"], 1)
                time.sleep(1.6)
                ok = 0
                continue
            v = abs(sm_decode(self.r16(58), 15))
            ok = ok + 1 if v < thr_j else 0
            if ok >= need:
                return
            time.sleep(0.03)
        raise Abort("shaft did not come to rest within %.0f s (speed reg 58 still > %d)" % (max_s, thr_j))

    def run_mode(self, mode, timeout_s, poll_s=0.004, watch=True, on_poll=None, limit=None):
        """Write Test_Mode and poll until the firmware is idle again. Returns the end state."""
        self.w8(R["MODE"], mode)
        t0 = time.time()
        seen_run = False
        while True:
            time.sleep(poll_s)
            st = self.state()
            if st["state"] == TT_RUN:
                seen_run = True
            if on_poll:
                on_poll(st, time.time() - t0)
            if watch:
                self.check_abort(limit)
            mode_now = self.r8(R["MODE"])
            if st["state"] == TT_IDLE and mode_now == 0:
                st["seen_run"] = seen_run
                return st
            if time.time() - t0 > timeout_s:
                self.torque_off_all()
                raise Abort("timeout waiting for the test to finish (state %s) - torque off" % st)

    # ---- capture ---------------------------------------------------------------------
    def read_capture(self):
        if np is None:
            raise Abort("numpy is required to read captures")
        cs = self.r8(R["CAP_STATE"])
        if cs != CAP_DONE:
            return None
        n = self.r16(R["CAP_COUNT"])
        trig = self.r16(R["CAP_TRIG"])
        recs = []
        for i in range(0, n, 8):
            self.w16(R["CAP_IDX"], i)
            want = min(8, n - i)
            d = self._retry(lambda: self.bus.read(self.sid, R["CAP_WIN"], 12 * want))
            for j in range(want):
                recs.append(REC.unpack_from(bytes(d), 12 * j))
        a = np.array(recs, dtype=np.int64).reshape(-1, 5)
        return dict(trig=trig, n=n, t_us=a[:, 0], enc=a[:, 1], delta=a[:, 2], omega=a[:, 3], flags=a[:, 4])


def write_capture_csv(path, meta, cap):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="") as f:
        for k, v in meta.items():
            f.write("# %s: %s\n" % (k, v))
        f.write("# trig_index: %d\n" % cap["trig"])
        w = csv.writer(f)
        w.writerow(["i", "t_us", "enc", "delta", "omega_mrev_s", "flags"])
        for i in range(len(cap["enc"])):
            w.writerow([i, int(cap["t_us"][i]), int(cap["enc"][i]), int(cap["delta"][i]), int(cap["omega"][i]), int(cap["flags"][i])])


def read_capture_csv(path):
    meta, rows = {}, []
    with open(path) as f:
        for ln in f:
            if ln.startswith("#"):
                k, _, v = ln[1:].partition(":")
                meta[k.strip()] = v.strip()
            elif not ln.startswith("i,"):
                rows.append([int(x) for x in ln.strip().split(",")])
    a = np.array(rows, dtype=np.int64)
    return meta, dict(trig=int(meta.get("trig_index", 0)), t_us=a[:, 1], enc=a[:, 2], delta=a[:, 3], omega=a[:, 4], flags=a[:, 5])


def out_dir(args, name):
    base = SIM_DIR if is_pty(args.port) else OUT_DIR
    d = args.out or os.path.join(base, "torque_%s_%s" % (name, stamp()))
    os.makedirs(d, exist_ok=True)
    return d


def meta_for(rig, test, **kw):
    m = dict(test=test, time=time.strftime("%Y-%m-%d %H:%M:%S"), port=rig.args.port, id=rig.sid, rig=rig.args.rig,
             tl=rig.args.tl, sim=int(rig.sim))
    m.update(kw)
    return m


def require_bare_ok(rig):
    """T4 only after a bare-motor T1 run exists on THIS kind of port (never a sim marker for hardware)."""
    marker = SIM_MARKER if rig.sim else MARKER
    if not os.path.exists(marker):
        raise Abort("no bare-motor T1 record (%s). Run torque_t1.py --rig bare first." % marker)
    return json.load(open(marker))


def write_bare_marker(rig, info):
    marker = SIM_MARKER if rig.sim else MARKER
    os.makedirs(os.path.dirname(marker), exist_ok=True)
    info = dict(info, sim=int(rig.sim), time=time.strftime("%Y-%m-%d %H:%M:%S"), port=rig.args.port)
    json.dump(info, open(marker, "w"), indent=1)


def main_guard(fn):
    """Run a script body; exit codes: 0 ok, 2 aborted. Torque-off is guaranteed by Rig's atexit/finally."""
    try:
        return fn()
    except Abort as e:
        print("\nABORTED: %s" % e, file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("\nINTERRUPTED - torque off", file=sys.stderr)
        return 2
