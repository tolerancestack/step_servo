#!/usr/bin/env python3
"""tune.py — single-joint tuning workbench + auto-tune (find ANY stable setting).
  python tune.py PORT [--id 1] [--center 0]

Every test:
  * writes the TEST PROFILE (speed, accel from the test panel) first — never runs at
    whatever the board happens to hold (Speed/Accel are RAM and reset to 0 = fast on reboot)
  * starts with a HOLD (torque on at the current angle) so an unstable setting is caught
    standing still, before any move
  * then the move: Step = c-A -> c+A -> c-A (planner), Sine/Triangle = streamed goals
Aborts (torque off; the arm COASTS, so keep the profile slow):
  HARD (auto-tune stops):  leaves c +- (A + 5 deg) | speed > 1.5 x profile + 100 c/s |
                           board drops torque | stall/slip status bit
  SOFT (auto-tune goes on): oscillation = >= 6 speed reversals (|v| > 100 c/s) within 1 s |
                           streamed following error > --abort-deg
Auto-tune: P x Damp grid, lowest P first, small amplitude. Never applies a result.
  With an ident file (scara/ident.py -> ident_latest_id<ID>.json, or the "Ident (chirp)" button)
  the P grid is BOUNDED per Damp: P_max = 0.5 * 2*zeta_eff*wn / (0.0625 * 2**shift), where
  zeta_eff = zeta0 + kdamp*wn/2, kdamp = 0.0002 s * Damp, capped at zeta 0.7 (past ~0.7 the damper's
  estimator delay, not the plant, is the limit, so more Damp only pumps). KpRange [232] is set so
  the largest bound fits P <= 254 (kp = 0.0625 * 2**shift * P) and restored when auto-tune ends.
  Without an ident file the legacy grid runs and the GUI says it is UNBOUNDED.
Ident (chirp) button: field-angle chirp on THIS bus (forearm off, elbow limp), fits wn/zeta/delay,
  writes ident_latest_id<ID>.json. Esc aborts it (torque off).
Score gains an in_band part (time to enter +-3 counts and stay); summary shows "band X.XXs", OK <= 0.5 s on a
  +-20 deg step.
Runs saved to tune_runs/ (CSV + results.jsonl). Keys: arrows jog, space torque, Esc abort.

Register map (labels show the register number in [ ] — those are ADDRESSES, not values):
  P gain [21] kp = 0.0625*2**KpRange*P /s   I hold [23] rest-only integrator   Damp [74] field damper
  P range [232] 0/1/2 = x1/x2/x4 on kp   Damp DB [233] damper deadband, 5 J/s per unit (default 12 = 60 J/s)
  Torque [48] 0..1000 = 0..100 % of 1.0 A     D [22] is dormant in this firmware (not shown)
  Speed [46] counts/s (0 = firmware max!)    Accel [41] x100 counts/s^2 (0 = firmware default)
"""
import argparse
import collections
import csv
import json
import math
import queue
import sys
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg  # noqa: E402
from matplotlib.figure import Figure  # noqa: E402
import numpy as np  # noqa: E402
import serial  # noqa: E402
from tkinter import messagebox  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import tune_model as TM  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("port")
ap.add_argument("--id", type=int, default=1)
ap.add_argument("--sign", type=int, default=1)
ap.add_argument("--center", type=float, default=0.0, help="test centre, deg from straight")
ap.add_argument("--abort-deg", type=float, default=20.0)
a = ap.parse_args()
SID = a.id
CPD = 4096 / 360.0
RUNS = HERE / "tune_runs"
RUNS.mkdir(exist_ok=True)
TOL = 3                     # settle band, counts (+-0.26 deg)
C0 = 2048 + a.center * CPD * a.sign
HARD = ("band", "runaway", "torque", "stall")


# ---------------------------------------------------------------- bus
def pkt(sid, inst, p=b""):
    body = bytes([sid, len(p) + 2, inst]) + bytes(p)
    return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])


class Bus:
    def __init__(self, port):
        self.s = serial.Serial(port, 1_000_000, timeout=0.003)

    def xfer(self, inst, p=b""):
        s = self.s
        s.reset_input_buffer()
        s.write(pkt(SID, inst, p))
        s.flush()
        buf, t0 = b"", time.time()
        while time.time() - t0 < 0.02:
            buf += s.read(64)
            i = buf.find(b"\xff\xff")
            if i >= 0 and len(buf) >= i + 4 and len(buf) >= i + 4 + buf[i + 3]:
                return buf[i + 5:i + 3 + buf[i + 3]]
        return None

    def read(self, addr, n):
        return self.xfer(0x02, bytes([addr, n]))

    def write(self, addr, data):
        return self.xfer(0x03, bytes([addr]) + bytes(data))


def u16(v):
    return [v & 0xFF, (v >> 8) & 0xFF]


def sm16(raw, bit=15):
    return -(raw & ((1 << bit) - 1)) if raw & (1 << bit) else raw


# key: (addr, size, eeprom, lo, hi, step, label)
REGS = {
    "P": (21, 1, True, 1, 254, 4, "P gain [21]"),
    "I": (23, 1, True, 0, 254, 1, "I hold [23]"),
    "Damp": (74, 1, False, 0, 254, 10, "Damp [74]"),
    "Torque": (48, 2, False, 50, 1000, 50, "Torque [48]"),
    "Speed": (46, 2, False, 50, 3000, 100, "speed c/s [46]"),
    "Accel": (41, 1, False, 1, 254, 2, "accel x100 [41]"),
    "KpRange": (232, 1, False, 0, 2, 1, "P range [232]"),
    "DampDB": (233, 1, False, 0, 254, 1, "Damp DB [233]"),
}
GRID_KEYS = ("P", "I", "Damp", "Torque")
PROFILE_KEYS = ("Speed", "Accel")

bus = Bus(a.port)
cmdq = queue.Queue()
live = collections.deque(maxlen=3000)
st = {"goal": None, "pres": None, "speed": 0, "torque": False, "status": 0, "hz": 0.0,
      "msg": "", "run": None, "spd_lim": 600}
st["kp_shift"] = 0           # KpRange the board currently runs (stays 0 on old firmware)
stop = threading.Event()
T0 = time.time()


def deg(c):
    return (c - 2048) / CPD * a.sign


def write_reg_now(k, v):
    addr, size, ee, lo, hi, _s, _l = REGS[k]
    v = int(max(lo, min(hi, v)))
    if ee:
        bus.write(55, [0])
    bus.write(addr, u16(v) if size == 2 else [v])
    return v


def read_reg(k):
    addr, size = REGS[k][:2]
    d = bus.read(addr, size)
    return (d[0] | (d[1] << 8 if size == 2 else 0)) if d else None


def torque_off_now():
    for _ in range(2):
        bus.write(40, [0])
    st["torque"] = False


# ---------------------------------------------------------------- tests
class Run:
    def __init__(self, name, gen_fn, gains, params):
        self.name, self.gains, self.params = name, dict(gains), dict(params)
        self.samples, self.marks = [], []
        self.gen = gen_fn(self)
        self.done, self.abort, self.abort_kind = False, "", ""
        self.metrics = {}
        self.stamp = time.strftime("%H%M%S")
        self.streaming = False
        self.last_pres = None
        self.restore = {}
        A = params["amp"] * CPD
        self.A = A
        self.band = (C0 - A - 5 * CPD, C0 + A + 5 * CPD)

    def wait(self, secs):
        t_end = None
        while True:
            t = yield None
            if t_end is None:
                t_end = t + secs
            if t >= t_end:
                return

    def move(self, target, dwell, mark=None):
        t = yield int(round(target))
        if mark:
            self.marks.append((t, mark, self.last_pres, int(round(target))))
        yield from self.wait(dwell)


def hold_then(run, first_target, hold_s=1.5):
    t = yield None
    run.marks.append((t, "hold", run.last_pres, run.last_pres))
    yield from run.wait(hold_s)
    yield from run.move(first_target, 2.0)


def gen_step(dwell):
    def g(run):
        A = run.A
        yield from hold_then(run, C0 - A)
        yield from run.move(C0 + A, dwell, "step+")
        yield from run.move(C0 - A, dwell, "step-")
    return g


def gen_stream(kind, freq, speed_dps, cycles):
    def g(run):
        A = run.A
        yield from hold_then(run, C0 if kind == "sine" else C0 - A)
        t = yield None
        ts = t
        run.marks.append((t, kind, run.last_pres, None))
        run.streaming = True
        if kind == "sine":
            dur = cycles / freq
        else:
            leg = 2 * A / (speed_dps * CPD)
            dur = cycles * 2 * leg
        while True:
            t = yield None
            u = t - ts
            if u > dur:
                break
            if kind == "sine":
                goal = C0 + A * math.sin(2 * math.pi * freq * u)
            else:
                ph = (u / leg) % 2.0
                goal = C0 - A + 2 * A * (ph if ph < 1 else 2 - ph)
            yield int(round(goal))
        run.marks.append((t, "end", run.last_pres, None))
        run.streaming = False
        yield from run.wait(1.5)
    return g


def start_run(run, gains, profile):
    """Torque off -> write gains + profile -> torque on holding present -> run."""
    def f():
        torque_off_now()
        time.sleep(0.05)
        for k, v in list(gains.items()) + list(profile.items()):
            if v is not None:
                write_reg_now(k, v)
        st["spd_lim"] = profile["Speed"]
        d = bus.read(56, 2)
        if not d:
            run.abort, run.abort_kind, run.done = "no reply from servo", "torque", True
            return
        p = (d[0] | d[1] << 8) & 0x7FFF
        if not run.band[0] <= p <= run.band[1]:
            run.abort = (f"start {deg(p):+.1f} deg is outside the test band "
                         f"{deg(run.band[0]):+.0f}..{deg(run.band[1]):+.0f}: jog near centre first")
            run.abort_kind, run.done = "band", True
            return
        bus.write(42, u16(p))
        st["goal"] = p
        bus.write(40, [1])
        st["torque"] = True
        run.last_pres = p
        run.rev = collections.deque()
        run.last_sgn = 0
        st["run"] = run
    cmdq.put(f)


def abort_run(why, kind):
    r = st["run"]
    torque_off_now()
    if r:
        r.abort, r.abort_kind, r.done = why, kind, True
        st["run"] = None
    st["msg"] = "ABORT: " + why


# ---------------------------------------------------------------- worker
def worker():
    n, tn, tq_t = 0, time.time(), 0.0
    while not stop.is_set():
        try:
            while True:
                cmdq.get_nowait()()
        except queue.Empty:
            pass
        d = bus.read(56, 4)
        t = time.time() - T0
        if d and len(d) >= 4:
            p = (d[0] | d[1] << 8) & 0x7FFF
            sp = sm16(d[2] | d[3] << 8)
            st["pres"], st["speed"] = p, sp
            if st["goal"] is None:
                st["goal"] = p
            live.append((t, st["goal"], p, sp))
            n += 1
            r = st["run"]
            if r and not r.done:
                r.last_pres = p
                try:
                    g = r.gen.send(t) if r.samples else next(r.gen)
                except StopIteration:
                    r.done = True
                    st["run"] = None
                    g = None
                if g is not None and g != st["goal"]:
                    st["goal"] = g
                    bus.write(42, u16(g))
                r.samples.append((t, st["goal"], p, sp))
                # oscillation detector: speed reversals with |v| > 100 c/s in the last 1 s
                sg = 1 if sp > 100 else (-1 if sp < -100 else 0)
                if sg and sg != r.last_sgn:
                    if r.last_sgn:
                        r.rev.append(t)
                    r.last_sgn = sg
                while r.rev and r.rev[0] < t - 1.0:
                    r.rev.popleft()
                err = p - st["goal"]
                if not r.band[0] <= p <= r.band[1]:
                    abort_run(f"left the test band at {deg(p):+.1f} deg", "band")
                elif abs(sp) > 1.5 * st["spd_lim"] + 100:
                    abort_run(f"speed runaway {sp:+d} c/s (profile {st['spd_lim']})", "runaway")
                elif len(r.rev) >= 6:
                    abort_run(f"oscillation ({len(r.rev)} reversals in 1 s)", "osc")
                elif r.streaming and abs(err) > a.abort_deg * CPD:
                    abort_run(f"following error {err / CPD:+.1f} deg", "follow")
        if time.time() - tq_t > 0.2:
            tq_t = time.time()
            d40, d65 = bus.read(40, 1), bus.read(65, 1)
            if d40 is not None:
                was = st["torque"]
                st["torque"] = bool(d40[0])
                if was and not st["torque"] and st["run"]:
                    abort_run("board dropped torque", "torque")
            if d65 is not None:
                st["status"] = d65[0]
                if d65[0] & 0x20 and st["run"]:
                    abort_run("slip/stall status 0x20", "stall")
        if time.time() - tn > 1.0:
            st["hz"] = n / (time.time() - tn)
            n, tn = 0, time.time()
    torque_off_now()


# ---------------------------------------------------------------- metrics
def hyst_crossings(e):
    sg, cur = np.zeros(len(e)), 0
    for j, ev in enumerate(e):
        if ev > TOL:
            cur = 1
        elif ev < -TOL:
            cur = -1
        sg[j] = cur
    return np.where((np.diff(sg) != 0) & (sg[1:] != 0) & (sg[:-1] != 0))[0]


def hold_metrics(S, marks):
    hm = [m for m in marks if m[1] == "hold"]
    if not hm:
        return {}
    t0 = hm[0][0]
    sel = (S[:, 0] >= t0 + 0.2) & (S[:, 0] < t0 + 1.45)       # hold phase only (1.5 s)
    if sel.sum() < 5:
        return {}
    p = S[sel, 2]
    return dict(span=int(p.max() - p.min()), snap=int(np.max(np.abs(S[S[:, 0] >= t0, 2][:100] - hm[0][2]))))


def step_metrics(S, marks):
    t, g, p = S[:, 0], S[:, 1], S[:, 2]
    out = []
    mk = [m for m in marks if m[1].startswith("step")]
    for i, (tm, kind, start, target) in enumerate(mk):
        t_end = mk[i + 1][0] if i + 1 < len(mk) else t[-1]
        sel = (t >= tm) & (t < t_end)
        if sel.sum() < 10:
            continue
        tt, pp = t[sel] - tm, p[sel]
        span = target - start
        if abs(span) < 1:
            continue
        sgn = 1 if span > 0 else -1
        frac = (pp - start) / span
        r10 = tt[np.argmax(frac >= 0.1)] if (frac >= 0.1).any() else np.nan
        r90 = tt[np.argmax(frac >= 0.9)] if (frac >= 0.9).any() else np.nan
        over = max(0.0, float(np.max((pp - target) * sgn)))
        e = pp - target
        outside = np.where(np.abs(e) > TOL)[0]
        if not len(outside):
            settle = 0.0
        elif outside[-1] < len(tt) - 1:
            settle = float(tt[outside[-1] + 1])
        else:
            settle = float("nan")
        cross = hyst_crossings(e)
        ring = float("nan")
        if len(cross) >= 3:
            ring = 0.5 * (len(cross) - 1) / (tt[cross[-1]] - tt[cross[0]] + 1e-9)
        tail = tt > tt[-1] - 0.5
        t_band = TM.time_in_band(tt, e, TOL)
        out.append(dict(kind=kind, rise=float(r90 - r10), over_deg=over / CPD,
                        t_band=t_band, band_frac=TM.band_fraction(tt, e, TOL),
                        over_pct=100 * over / abs(span), settle=settle, ring_hz=ring,
                        crossings=int(len(cross)), final=float(np.mean(e[tail]))))
    return out


def stream_metrics(S, marks):
    t, g, p = S[:, 0], S[:, 1], S[:, 2]
    beg = [m for m in marks if m[1] in ("sine", "tri")]
    end = [m for m in marks if m[1] == "end"]
    if not beg or not end:
        return {}
    t0, t1 = beg[0][0], end[0][0]
    sel = (t > t0 + 0.125 * (t1 - t0)) & (t < t1)
    if sel.sum() < 20:
        return {}
    e = (p - g)[sel] / CPD
    best, best_rms = 0.0, float("inf")
    for dl in np.arange(0, 0.25, 0.002):
        gi = np.interp(t[sel] - dl, t, g)
        r = float(np.sqrt(np.mean(((p[sel] - gi) / CPD) ** 2)))
        if r < best_rms:
            best, best_rms = dl, r
    return dict(rms=float(np.sqrt(np.mean(e ** 2))), peak=float(np.max(np.abs(e))),
                lag_ms=1000 * best, rms_after_lag=best_rms)


def score(m):
    """Lower = better. Overshoot + ringing weigh most, then settle, rise, final error, tracking."""
    if m.get("abort"):
        return float("inf")
    parts = {}
    h = m.get("hold")
    if h:
        parts["hold"] = 0.2 * h["span"]
    s_ = m.get("steps", [])
    if s_:
        parts["overshoot"] = 3.0 * max(x["over_deg"] for x in s_)
        parts["ringing"] = 0.5 * max(x["crossings"] for x in s_)
        parts["settle"] = 2.0 * max((x["settle"] if not math.isnan(x["settle"]) else 5.0) for x in s_)
        parts["rise"] = 1.0 * max((x["rise"] if not math.isnan(x["rise"]) else 3.0) for x in s_)
        parts["final"] = 0.2 * max(abs(x["final"]) for x in s_)
        if any("t_band" in x for x in s_):                   # old results.jsonl lines have no t_band
            cap = float(m.get("dwell", 2.0)) + 1.0
            parts["in_band"] = 4.0 * max(cap if (math.isnan(x["t_band"]) or x["t_band"] > cap) else x["t_band"]
                                         for x in s_ if "t_band" in x)
    if m.get("stream"):
        parts["track"] = m["stream"]["rms"]
    m["score_parts"] = parts
    return sum(parts.values())


def finish_run(run):
    S = np.array(run.samples, dtype=float) if run.samples else np.zeros((0, 4))
    m = {"abort": run.abort, "abort_kind": run.abort_kind, "dwell": run.params.get("dwell s", 2.0),
         "amp_deg": run.params.get("amp")}
    if len(S):
        m["hold"] = hold_metrics(S, run.marks)
        if any(k[1].startswith("step") for k in run.marks):
            m["steps"] = step_metrics(S, run.marks)
        sm = stream_metrics(S, run.marks)
        if sm:
            m["stream"] = sm
    m["score"] = score(m)
    run.metrics = m
    base = f"{run.stamp}_{run.name}_P{run.gains.get('P')}_Dm{run.gains.get('Damp')}_A{run.params['amp']:g}"
    run.file = RUNS / (base + ".csv")
    with open(run.file, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "goal", "present", "speed"])
        w.writerows(run.samples)
    with open(RUNS / "results.jsonl", "a") as f:
        f.write(json.dumps({"file": run.file.name, "name": run.name, "id": SID, "gains": run.gains,
                            "params": run.params, "marks": run.marks, "metrics": m}) + "\n")
    return m


def band_text(x, m):
    """' band 0.31s' (+ ' OK' when <= 0.5 s on a +-20 deg step, the report's success criterion)."""
    if "t_band" not in x:
        return ""
    tb = x["t_band"]
    txt = " band " + ("never" if math.isnan(tb) else f"{tb:.2f}s")
    if not math.isnan(tb) and tb <= 0.5 and (m.get("amp_deg") or 0) >= 19.5:
        txt += " OK"
    return txt


def summary(m):
    if m.get("abort"):
        return f"ABORT [{m.get('abort_kind')}] {m['abort']}"
    s = []
    if m.get("hold"):
        s.append(f"hold span {m['hold']['span']} snap {m['hold']['snap']}")
    for x in m.get("steps", []):
        s.append(f"{x['kind']}: OS {x['over_deg']:.2f}° settle {x['settle']:.2f}s rise {x['rise']:.2f}s "
                 f"cross {x['crossings']} ring {x['ring_hz']:.1f}Hz fin {x['final']:+.0f}" + band_text(x, m))
    if m.get("stream"):
        x = m["stream"]
        s.append(f"track rms {x['rms']:.2f}° pk {x['peak']:.2f}° lag {x['lag_ms']:.0f}ms")
    return "  |  ".join(s)


# ---------------------------------------------------------------- GUI
init = {k: read_reg(k) for k in REGS}
st["kp_shift"] = min(2, init.get("KpRange") or 0)      # None on old firmware -> 0
torque_off_now()
root = tk.Tk()
root.title(f"tune — ID {SID}   centre {a.center:+.0f}°")
lbl = tk.Label(root, font=("Menlo", 13), anchor="w", justify="left")
lbl.pack(fill="x", padx=6, pady=3)
vars_ = {}


def set_reg(k, v, write=True):
    vv = int(max(REGS[k][3], min(REGS[k][4], v)))
    vars_[k].set(str(vv))
    if write:
        cmdq.put(lambda: write_reg_now(k, vv))


def reg_box(parent, k, default, row, col):
    fr = tk.Frame(parent)
    fr.grid(row=row, column=col, padx=4, pady=1, sticky="w")
    tk.Label(fr, text=REGS[k][6], width=14, anchor="e").pack(side="left")
    v = tk.StringVar(value=str(default))
    vars_[k] = v
    e = tk.Entry(fr, textvariable=v, width=6)
    e.pack(side="left")
    live_write = k in GRID_KEYS
    e.bind("<Return>", lambda ev: (set_reg(k, int(v.get()), live_write), root.focus_set()))
    for sym, dd in (("-", -1), ("+", 1)):
        tk.Button(fr, text=sym, width=1, takefocus=0,
                  command=lambda dd=dd: set_reg(k, int(v.get()) + dd * REGS[k][5], live_write)).pack(side="left")


gf = tk.LabelFrame(root, text="gains (live: written immediately)")
gf.pack(fill="x", padx=6)
for i, k in enumerate(GRID_KEYS):
    dflt = init.get(k)
    if k == "Torque" and not dflt:
        dflt = 1000
    reg_box(gf, k, dflt if dflt is not None else 0, 0, i)
tk.Label(gf, text="(numbers in [ ] are register ADDRESSES, not values)", fg="#888").grid(
    row=1, column=0, columnspan=4, sticky="w", padx=6)
plant_lbl = tk.Label(root, font=("Menlo", 11), anchor="w", justify="left", fg="#036")
plant_lbl.pack(fill="x", padx=6)

tf = tk.LabelFrame(root, text="test profile (written before every test)")
tf.pack(fill="x", padx=6, pady=3)
reg_box(tf, "Speed", 600, 0, 0)
reg_box(tf, "Accel", 10, 0, 1)
pv = {}
for j, (k, dv) in enumerate((("amp °", 5), ("dwell s", 2.0), ("sine Hz", 0.25), ("tri °/s", 20),
                            ("cycles", 2))):
    fr = tk.Frame(tf)
    fr.grid(row=0 if j < 2 else 1, column=2 + j if j < 2 else j - 2, padx=4, sticky="w")
    tk.Label(fr, text=k, width=8, anchor="e").pack(side="left")
    pv[k] = tk.StringVar(value=str(dv))
    tk.Entry(fr, textvariable=pv[k], width=6).pack(side="left")

bf = tk.Frame(root)
bf.pack(fill="x", padx=6, pady=2)


def P_(k):
    return float(pv[k].get())


def gains_now():
    return {k: int(vars_[k].get()) for k in GRID_KEYS}


def profile_now():
    return {k: int(max(REGS[k][3], min(REGS[k][4], int(vars_[k].get())))) for k in PROFILE_KEYS}


pending = []

# ------------------------------------------------ identified plant (scara/ident.py -> ident_latest_id<ID>.json)
IDENT = {"data": None, "key": None}
IDENT_PATH = HERE / f"ident_latest_id{SID}.json"


def torque_box():
    try:
        return int(vars_["Torque"].get())
    except ValueError:
        return 1000


def refresh_ident(force=False):
    """Reload the ident file when it (or the Torque box) changed; update the plant label."""
    try:
        mt = IDENT_PATH.stat().st_mtime
    except OSError:
        mt = None
    key = (mt, torque_box())
    if not force and key == IDENT["key"]:
        return
    IDENT["key"] = key
    IDENT["data"] = TM.load_ident(str(IDENT_PATH), SID, key[1]) if mt else None
    plant_lbl.config(text=plant_text())


def plant_text():
    d = IDENT["data"]
    if not d:
        return "plant: no ident file - P grid UNBOUNDED, run Ident (chirp) first"
    sh = st["kp_shift"]
    bounds = " ".join(f"{dm}:{TM.p_bound(d['zeta0'], d['wn'], dm, sh):.0f}" for dm in DAMP_LIST)
    tl = f"TL {d['tl_fit']}" + (f" -> scaled to {torque_box()}" if d["scaled"] else "")
    return (f"plant: f={d['wn'] / (2 * math.pi):.1f} Hz zeta0={d['zeta0']:.3f} delay {d['delay_s'] * 1e3:.1f} ms ({tl}, "
            f"{d['age_s'] / 3600:.1f} h old) | kp limit {2 * d['zeta0'] * d['wn']:.1f}/s | "
            f"P max @Damp (x{2 ** sh}): {bounds}")


def kp_restore(direct=False):
    """Put KpRange back to what it was before auto-tune (idempotent)."""
    if AT.get("shift") is None:
        return
    prev = AT["kp_prev"]
    AT["shift"] = None
    st["kp_shift"] = prev
    if direct:
        write_reg_now("KpRange", prev)
    else:
        cmdq.put(lambda: write_reg_now("KpRange", prev))


def launch(kind, gains=None):
    if st["run"] or pending or st.get("ident"):
        return
    gains = gains or gains_now()
    if not AT.get("on"):
        refresh_ident()
        idn = IDENT["data"]
        if idn and gains["P"] > TM.p_bound(idn["zeta0"], idn["wn"], gains["Damp"], st["kp_shift"]):
            b = TM.p_bound(idn["zeta0"], idn["wn"], gains["Damp"], st["kp_shift"])
            if not messagebox.askokcancel("tune", f"P {gains['P']} is above the identified stability bound "
                                          f"({b:.0f} at Damp {gains['Damp']}) - go anyway?"):
                return
    prof = profile_now()
    params = {k: P_(k) for k in pv}
    params["amp"] = params.pop("amp °")
    params.update(prof)
    params["kp_range"] = st["kp_shift"]
    if kind == "step":
        r = Run("step", gen_step(params["dwell s"]), gains, params)
    elif kind == "hold":
        r = Run("hold", lambda run: hold_then(run, C0, 3.0), gains, params)
    else:
        A = params["amp"] * CPD
        if kind == "sine":
            w = 2 * math.pi * params["sine Hz"]
            v_need, a_need = A * w, A * w * w
            r = Run("sine", gen_stream("sine", params["sine Hz"], 0, params["cycles"]), gains, params)
        else:
            v_need, a_need = params["tri °/s"] * CPD, 0.0
            r = Run("tri", gen_stream("tri", 0, params["tri °/s"], params["cycles"]), gains, params)
        if prof["Speed"] < 1.3 * v_need:
            prof["Speed"] = int(1.3 * v_need) + 1
        if prof["Accel"] * 100 < 1.3 * a_need:
            prof["Accel"] = int(1.3 * a_need / 100) + 1
        params["profile_used"] = dict(prof)
    pending.append(r)
    st["msg"] = f"running {kind}  P {gains['P']} Damp {gains['Damp']}  A ±{params['amp']:g}°  profile {prof}"
    start_run(r, gains, prof)


def reset_faults():
    """Firmware clears a latched fault only on a FRESH torque enable: off -> goal = present -> on."""
    if st["run"]:
        return

    def f():
        torque_off_now()
        time.sleep(0.05)
        d = bus.read(56, 2)
        if not d:
            return
        p = (d[0] | d[1] << 8) & 0x7FFF
        bus.write(42, u16(p))
        st["goal"] = p
        bus.write(40, [1])
        time.sleep(0.15)
        d40, d65 = bus.read(40, 1), bus.read(65, 1)
        st["torque"] = bool(d40 and d40[0])
        st["status"] = d65[0] if d65 else st["status"]
        st["msg"] = (f"reset: torque {'ON (holding)' if st['torque'] else 'OFF'}  status 0x{st['status']:02x}")
    cmdq.put(f)


for txt, k in (("Hold 3 s", "hold"), ("Step ±A", "step"), ("Sine", "sine"), ("Triangle", "tri")):
    tk.Button(bf, text=txt, command=lambda k=k: launch(k), takefocus=0).pack(side="left", padx=2)
btn_auto = tk.Button(bf, text="Auto-tune", command=lambda: autotune_start(), takefocus=0)
btn_auto.pack(side="left", padx=10)
btn_ident = tk.Button(bf, text="Ident (chirp)", command=lambda: ident_start(), takefocus=0)
btn_ident.pack(side="left")
tk.Button(bf, text="ABORT (Esc)", fg="red", takefocus=0, command=lambda: user_abort()).pack(side="left", padx=6)
tk.Button(bf, text="Reset faults", takefocus=0, command=reset_faults).pack(side="left", padx=6)
tk.Button(bf, text="Apply selected", takefocus=0, command=lambda: apply_selected()).pack(side="left")
tk.Button(bf, text="STS defaults", takefocus=0,
          command=lambda: [set_reg(k, v) for k, v in (("P", 32), ("I", 0), ("Damp", 0))]).pack(side="left", padx=6)

cols = ("#", "test", "P", "Damp", "I", "TL", "A°", "spd", "acc", "score", "summary")
tree = ttk.Treeview(root, columns=cols, show="headings", height=8, selectmode="extended")
for c, w in zip(cols, (30, 45, 35, 45, 30, 45, 35, 45, 35, 55, 900)):
    tree.heading(c, text=c)
    tree.column(c, width=w, anchor="w")
tree.pack(fill="x", padx=6)
runs = []

fig = Figure(figsize=(13, 4.8), dpi=90)
ax1 = fig.add_subplot(211)
ax2 = fig.add_subplot(212, sharex=ax1)
canvas = FigureCanvasTkAgg(fig, master=root)
canvas.get_tk_widget().pack(fill="both", expand=True)


def add_row(r):
    runs.append(r)
    g, pp = r.gains, r.params
    prof = pp.get("profile_used", {"Speed": pp.get("Speed"), "Accel": pp.get("Accel")})
    tree.insert("", "end", iid=str(len(runs) - 1), values=(
        len(runs), r.name, g.get("P"), g.get("Damp"), g.get("I"), g.get("Torque"), f"{pp['amp']:g}",
        prof.get("Speed"), prof.get("Accel"), f"{r.metrics['score']:.2f}", summary(r.metrics)))
    tree.selection_set(str(len(runs) - 1))
    tree.see(str(len(runs) - 1))


def apply_selected():
    sel = tree.selection()
    if not sel:
        return
    r = runs[int(sel[-1])]
    g = r.gains
    for k in GRID_KEYS:
        if g.get(k) is not None:
            set_reg(k, g[k])
    kr = r.params.get("kp_range")
    if kr is not None and kr != st["kp_shift"] and init.get("KpRange") is not None:
        st["kp_shift"] = int(kr)          # P is only meaningful together with the KpRange it was run at
        cmdq.put(lambda: write_reg_now("KpRange", kr))
    st["msg"] = f"applied gains of run {int(sel[-1]) + 1}: {g}  KpRange {st['kp_shift']}"


# ------------------------------------------------ auto-tune (GUI-thread state machine)
AT = {"on": False}
P_LIST = [4, 8, 12, 16, 24, 32, 48]
DAMP_LIST = [0, 30, 60, 90]


def unstable(m):
    if m.get("abort"):
        return True
    if m.get("hold", {}).get("span", 0) > 20:
        return True
    return any(x["over_pct"] > 25 or x["crossings"] > 12 for x in m.get("steps", []))


def autotune_start():
    if st["run"] or AT.get("on") or st.get("ident"):
        return
    refresh_ident(True)
    idn = IDENT["data"]
    AT.clear()
    if idn and init.get("KpRange") is not None:
        shift, reachable = TM.choose_shift(idn["zeta0"], idn["wn"], DAMP_LIST)
        lists = {d_: TM.p_candidates(TM.p_bound(idn["zeta0"], idn["wn"], d_, shift)) for d_ in DAMP_LIST}
        note = (f"auto-tune BOUNDED by ident (f {idn['wn'] / (2 * math.pi):.1f} Hz zeta0 {idn['zeta0']:.3f}), "
                f"KpRange x{2 ** shift}" + ("" if reachable else " - bound NOT reachable at x4, capped at P 254"))
        AT.update(shift=shift, kp_prev=st["kp_shift"], bounded=True)
        st["kp_shift"] = shift
        cmdq.put(lambda: write_reg_now("KpRange", shift))      # before the first run's job
    else:
        lists = {d_: list(P_LIST) for d_ in DAMP_LIST}
        why = "no ident file" if not idn else "firmware has no KpRange reg"
        note = f"auto-tune: P grid UNBOUNDED ({why})"
        AT.update(shift=None, bounded=False)
    queue_ = sorted((p_, d_) for d_, ps in lists.items() for p_ in ps)      # lowest P first, as before
    AT.update(on=True, lists=lists, queue=queue_, res={}, base=gains_now())
    st["msg"] = note + " (Esc stops)"
    root.after(200, autotune_next)


def autotune_finish(msg):
    AT["on"] = False
    kp_restore()
    ok = sorted((sc, k, row) for k, (sc, bad, row) in AT.get("res", {}).items() if not bad)
    if ok:
        sc, (bp, bd), row = ok[0]
        lines = "  ".join(f"P{k[0]}/Dm{k[1]}={s:.1f}" for s, k, _ in ok[:5])
        st["msg"] = f"{msg}. stable: {len(ok)}. best P {bp} Damp {bd} (row #{row}). top: {lines}"
    else:
        st["msg"] = f"{msg}. nothing stable."


def autotune_next():
    if not AT.get("on"):
        return
    # stop raising P once a P value had no stable Damp above the highest stable P
    lists = AT["lists"]
    byP = {}
    for (p_, d_), (_sc, bad, _row) in AT["res"].items():
        byP.setdefault(p_, []).append(bad)
    dead = sorted(p_ for p_, b in byP.items()
                  if len(b) == sum(1 for ps in lists.values() if p_ in ps) and all(b))
    ok_any = any(not all(b) for b in byP.values())
    if ok_any and dead and max(dead) > max(p_ for p_, b in byP.items() if not all(b)):
        AT["queue"] = []
    if AT.get("bounded"):
        # per Damp lists differ: once a Damp went unstable above one of its stable P, stop raising it
        for d_ in lists:
            tried = {p_: AT["res"][(p_, dd)][1] for (p_, dd) in AT["res"] if dd == d_}
            if any(not bad for bad in tried.values()) and any(
                    bad and p_ > min(q for q, b in tried.items() if not b) for p_, bad in tried.items()):
                AT["queue"] = [(p_, dd) for (p_, dd) in AT["queue"] if dd != d_]
    if not AT["queue"]:
        autotune_finish("auto-tune DONE")
        return
    pv_, dv_ = AT["queue"].pop(0)
    AT["cur"] = (pv_, dv_)
    g = dict(AT["base"], P=pv_, Damp=dv_, I=0)
    launch("step", gains=g)


def autotune_on_done(r):
    m = r.metrics
    AT["res"][AT["cur"]] = (m["score"], unstable(m), len(runs))
    if r.abort_kind in HARD or r.abort_kind == "user":
        autotune_finish(f"auto-tune STOPPED on {r.abort_kind} abort at P {AT['cur'][0]} Damp {AT['cur'][1]}")
        return
    root.after(1500, autotune_next)        # soft abort / done: arm settles, torque is off


def user_abort():
    """Esc / ABORT button: stop auto-tune (restoring KpRange), abort a test run and an ident run."""
    AT["on"] = False
    kp_restore()
    st["ident_abort"] = True
    cmdq.put(lambda: abort_run("user", "user"))


# ------------------------------------------------ ident (chirp) on tune's own bus
class BusIO:
    """Register-IO adapter for ident.run_ident_session over tune's Bus. Worker thread only."""

    def __init__(self, abort_exc):
        self.Abort = abort_exc
        self._last = None
        self._unw = 0

    def _read(self, addr, n):
        for _ in range(4):
            d = bus.read(addr, n)
            if d is not None and len(d) >= n:
                return d
            time.sleep(0.01)
        raise self.Abort(f"no reply reading reg {addr}")

    def _write(self, addr, data):
        for _ in range(4):
            if bus.write(addr, data) is not None:
                return
            time.sleep(0.01)
        raise self.Abort(f"no reply writing reg {addr}")

    def r8(self, a):
        return self._read(a, 1)[0]

    def r16(self, a):
        d = self._read(a, 2)
        return d[0] | d[1] << 8

    def w8(self, a, v):
        self._write(a, [int(v) & 0xFF])

    def w16(self, a, v):
        self._write(a, u16(int(v) & 0xFFFF))

    def read_block(self, a, n):
        return self._read(a, n)

    def sleep(self, s):
        time.sleep(s)

    def position_counts(self):
        """Unwrapped encoder counts (16384/rev) from Present_Position (4096/rev)."""
        j = self.r16(56) & 0x7FFF
        if self._last is None:
            self._last, self._unw = j, j
        else:
            d = j - self._last
            d -= 4096 if d > 2048 else 0
            d += 4096 if d < -2048 else 0
            self._unw += d
            self._last = j
        return self._unw * 4

    def torque_off(self):
        for _ in range(2):
            bus.write(77, [0])             # Test_Mode off (R["MODE"])
        torque_off_now()


def ident_start():
    if st["run"] or pending or AT.get("on") or st.get("ident"):
        return
    tl = torque_box()
    if not messagebox.askokcancel(
            "Ident (chirp)",
            f"Plant identification on ID {SID}.\n\n"
            f"- FOREARM / elbow must be OFF (limp) and the arm clear\n"
            f"- torque goes ON at Torque {tl}\n"
            f"- the field angle is chirped +-10 ustep, 1..30 Hz, 6 s (the arm will buzz/ring a few degrees)\n"
            f"- aborts: shaft moves > 120 counts, Esc / ABORT, board fault\n\nStart?"):
        return
    stamp = time.strftime("%Y%m%d_%H%M%S")
    params = dict(tl_list=[tl], amp=10, f0_hz=1.0, f1_hz=30.0, dur_s=6.0, decim=None, win=90, id=SID,
                  rig="tune", port=a.port, out_dir=str(HERE / "ident_runs" / f"{stamp}_id{SID}"),
                  align_json=str(HERE.parent / "media" / "bringup" / f"torque_align_{SID}.json"),
                  abort_counts=120, latest_path=str(IDENT_PATH))
    st["ident"], st["ident_abort"] = True, False
    st["msg"] = "ident: starting (Esc aborts)"

    def f():                                   # runs in the worker thread: the only bus user meanwhile
        try:
            import ident as IC                 # lazy: pulls in torque_lib/scipy; no argv parsing at import
            io = BusIO(IC.Abort)

            def log(s):
                st["msg"] = "ident: " + str(s).strip().replace("\n", " ")[:160]
            IC.run_ident_session(io, params, should_abort=lambda: st["ident_abort"], log=log)
            st["msg"] = "ident DONE - plant label updated"
        except Exception as e:                 # Abort and anything else: torque off, report
            st["msg"] = f"IDENT ABORT: {e}"
        finally:
            for _ in range(2):
                bus.write(77, [0])
            torque_off_now()
            st["ident"] = False
            IDENT["key"] = None                # force a reload on the next tick
    cmdq.put(f)


# ------------------------------------------------ plotting
def plot(sel_runs):
    ax1.clear()
    ax2.clear()
    if sel_runs:
        for r in sel_runs:
            if not r.samples:
                continue
            S = np.array(r.samples, dtype=float)
            t = S[:, 0] - (r.marks[0][0] if r.marks else S[0, 0])
            lab = f"#{runs.index(r) + 1} {r.name} P{r.gains.get('P')} Dm{r.gains.get('Damp')}"
            l, = ax1.plot(t, deg(S[:, 2]), lw=1.2, label=lab)
            ax1.plot(t, deg(S[:, 1]), "--", lw=0.8, color=l.get_color())
            ax2.plot(t, (S[:, 2] - S[:, 1]) / CPD, lw=1, color=l.get_color())
        ax1.legend(loc="upper left", fontsize=8)
        ax1.set_title("selected runs: present (solid) / goal (dashed); t = 0 at hold start", fontsize=9)
    else:
        L = np.array(list(live)[-1500:], dtype=float)
        if len(L) > 2:
            t = L[:, 0] - L[-1, 0]
            ax1.plot(t, deg(L[:, 1]), "--", color="orange", lw=1, label="goal")
            ax1.plot(t, deg(L[:, 2]), color="tab:blue", lw=1.2, label="present")
            ax2.plot(t, (L[:, 2] - L[:, 1]) / CPD, color="red", lw=1)
            ax1.legend(loc="upper left", fontsize=8)
        ax1.set_title("live (Cmd-click selected rows to deselect and return here)", fontsize=9)
    ax1.set_ylabel("deg")
    ax2.set_ylabel("error deg")
    ax2.set_xlabel("s")
    ax2.axhline(0, color="#888", lw=0.5)
    for ax in (ax1, ax2):
        ax.grid(alpha=0.3)
    canvas.draw_idle()


tree.bind("<<TreeviewSelect>>", lambda e: plot([runs[int(i)] for i in tree.selection()]))


def tick():
    p, g = st["pres"], st["goal"]
    if p is not None and g is not None:
        r = st["run"]
        lbl.config(text=(f"torque {'ON ' if st['torque'] else 'off'}  goal {deg(g):+7.2f}°  present {deg(p):+7.2f}°"
                         f"  err {p - g:+5d}  speed {st['speed']:+5d}  status 0x{st['status']:02x}"
                         f"  {st['hz']:.0f} Hz  {'RUN ' + r.name if r else ''}\n{st['msg']}"))
    for r in [x for x in pending if x.done]:
        pending.remove(r)
        finish_run(r)
        add_row(r)
        plot([r])
        if r.abort:
            st["msg"] = f"ABORT [{r.abort_kind}]: {r.abort}"
        if AT.get("on"):
            autotune_on_done(r)
    ui["n"] += 1
    if ui["n"] % 10 == 0 and not st.get("ident"):
        refresh_ident()
    busy = "disabled" if (st["run"] or pending or AT.get("on") or st.get("ident")) else "normal"
    btn_auto.config(state=busy)
    btn_ident.config(state=busy)
    if not tree.selection() and int(time.time() * 5) % 2 == 0:
        plot([])
    if not stop.is_set():
        root.after(100, tick)


# ------------------------------------------------ keys
steps_deg = [0.5, 1, 2, 5, 10, 20]
ui = {"si": 2, "sp": 0, "n": 0}


def key(ev):
    k = ev.keysym
    if isinstance(root.focus_get(), tk.Entry) and k != "Escape":
        return
    if k == "Escape":
        user_abort()
    elif k == "space" and time.time() - ui["sp"] > 0.6 and not st["run"]:
        ui["sp"] = time.time()
        if st["torque"]:
            cmdq.put(torque_off_now)
        else:
            reset_faults()
    elif st["run"] or st["goal"] is None or not st["torque"]:
        return
    elif k in ("Left", "Right"):
        d = steps_deg[ui["si"]] * CPD * a.sign * (1 if k == "Left" else -1)
        g = int(round(st["goal"] + d))

        def f(g=g):
            st["goal"] = g
            bus.write(42, u16(g))
        cmdq.put(f)
    elif k == "Up":
        ui["si"] = min(len(steps_deg) - 1, ui["si"] + 1)
        st["msg"] = f"jog step {steps_deg[ui['si']]}°"
    elif k == "Down":
        ui["si"] = max(0, ui["si"] - 1)
        st["msg"] = f"jog step {steps_deg[ui['si']]}°"


root.bind("<Key>", key)
root.bind("<Button-1>", lambda e: root.focus_set() if not isinstance(e.widget, tk.Entry) else None)


def quit_():
    AT["on"] = False
    st["ident_abort"] = True
    stop.set()
    root.after(250, root.destroy)


root.protocol("WM_DELETE_WINDOW", quit_)
threading.Thread(target=worker, daemon=True).start()
refresh_ident(True)
root.after(200, tick)
root.mainloop()
stop.set()
time.sleep(0.3)
torque_off_now()
kp_restore(direct=True)             # worker has stopped: safe to touch the bus here
print("torque off. runs in", RUNS)
