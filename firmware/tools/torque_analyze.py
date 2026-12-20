#!/usr/bin/env python3
"""torque_analyze.py — numbers and plots for the torque-feasibility experiments.

  python torque_analyze.py t1 DIR      # torque vs delta: sine fit, phase error, repeatability
  python torque_analyze.py t2 DIR      # command -> motion onset latency
  python torque_analyze.py t3 DIR      # velocity-estimate noise at rest / at speed, per estimator
  python torque_analyze.py t4 DIR      # damping ratio vs B, stability margin, GO / NO-GO
  python torque_analyze.py t5 DIR      # (scaffold) cascade step response
  python torque_analyze.py selftest    # synthetic data through every analysis (no hardware)
Plots go to media/bringup/ next to the data (PNG); a verdict file torque_<t>_summary.txt is written.
"""
import glob
import json
import math
import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from torque_lib import read_capture_csv, OUT_DIR, LIMP_FAULTS  # noqa: E402

# =====================================================================================
# GO / NO-GO PASS BAR — the SINGLE source of truth (Taylor-approved). TORQUE_FEASIBILITY.md
# repeats these numbers; change them here and there together or not at all.
PASS_BAR = dict(
    zeta_min=0.3,             # minimum damping ratio for GO
    zeta_target=0.5,          # target damping ratio
    gain_margin_db=6.0,       # minimum gain margin of the damping loop
    f_ring_open_hz=5.6,       # open-loop shoulder ring (measured 2026-11-14, session 10)
    zeta_open=0.05,           # open-loop damping ratio at that ring (same measurement)
)
# T1-T3 gates are PROPOSED by the tool author for the doc's results table; NOT Taylor-approved.
T1_GATES = dict(r2_min=0.98, phase_err_ustep_max=16.0, repeat_pct_max=5.0, third_harm_pct_max=10.0)
T2_GATES = dict(latency_ms_max=1.5)
T3_GATES = dict(rest_sigma_rev_s_max=0.01)
# =====================================================================================

G = 9.80665


# ------------------------------------------------------------------ helpers
def load_dir(d, pattern="*.csv"):
    out = []
    for p in sorted(glob.glob(os.path.join(d, pattern))):
        try:
            out.append((p,) + read_capture_csv(p))
        except Exception as e:  # not a capture file
            print("  skip %s (%s)" % (os.path.basename(p), e))
    return out


def time_s(t_us):
    t_us = np.asarray(t_us, dtype=np.int64)
    dt = np.diff(t_us) % (1 << 32)
    t = np.concatenate([[0], np.cumsum(dt)]).astype(np.float64) * 1e-6
    return t


def unwrap_counts(enc):
    e = np.asarray(enc, dtype=np.int64)
    d = np.diff(e)
    d = (d + 8192) % 16384 - 8192
    return np.concatenate([[e[0]], e[0] + np.cumsum(d)]).astype(np.float64)


def sliding_slope(t, y, win_s):
    """Least-squares slope over the trailing window of `win_s` seconds, per sample (prefix sums)."""
    n = len(t)
    t0, y0 = t[0], y[0]
    x = t - t0
    yy = y - y0
    cs = lambda a: np.concatenate([[0.0], np.cumsum(a)])
    Sx, Sy, Sxx, Sxy = cs(x), cs(yy), cs(x * x), cs(x * yy)
    out = np.zeros(n)
    lo = np.searchsorted(x, x - win_s, side="left")
    for i in range(n):
        a, b = lo[i], i + 1
        m = b - a
        if m < 2:
            continue
        sx, sy, sxx, sxy = Sx[b] - Sx[a], Sy[b] - Sy[a], Sxx[b] - Sxx[a], Sxy[b] - Sxy[a]
        den = m * sxx - sx * sx
        if den > 0:
            out[i] = (m * sxy - sx * sy) / den
    return out


def r2(y, f):
    ss = np.sum((y - np.mean(y)) ** 2)
    return 1.0 - np.sum((y - f) ** 2) / ss if ss > 0 else 0.0


def trig_time(cap):
    """Time of the flagged trigger record (last sample of the trigger tick); falls back to trig index."""
    f = np.where((cap["flags"] & 0x8000) != 0)[0]
    return int(f[0]) if len(f) else int(cap["trig"])


def save_fig(fig, d, name):
    """Real runs (data under media/bringup) -> PNG in media/bringup; anything else (sim, /tmp) -> beside the data."""
    real = os.path.abspath(d).startswith(os.path.abspath(OUT_DIR) + os.sep) and os.sep + "sim_check" + os.sep not in os.path.abspath(d)
    base = OUT_DIR if real else os.path.abspath(d)
    os.makedirs(base, exist_ok=True)
    p = os.path.join(base, "%s_%s.png" % (name, os.path.basename(os.path.normpath(d))))
    fig.tight_layout()
    fig.savefig(p, dpi=110)
    plt.close(fig)
    print("plot -> %s" % p)
    return p


def write_summary(d, name, lines):
    p = os.path.join(d, "torque_%s_summary.txt" % name)
    with open(p, "w") as f:
        f.write("\n".join(lines) + "\n")
    print("summary -> %s" % p)


# ------------------------------------------------------------------ T1
def sine_fit(delta, T, harmonics=(1,)):
    phi = 2 * np.pi * np.asarray(delta, float) / 1024.0
    cols = [np.ones_like(phi)]
    for h in harmonics:
        cols += [np.sin(h * phi), np.cos(h * phi)]
    A = np.stack(cols, axis=1)
    coef, *_ = np.linalg.lstsq(A, np.asarray(T, float), rcond=None)
    return coef, A @ coef


def analyze_t1(d, quiet=False):
    lines = []
    P = lines.append
    pts = []   # (delta, torque_Nm, source)
    # --- static (scale)
    sp = os.path.join(d, "static.csv")
    if os.path.exists(sp):
        import csv
        for r in csv.DictReader(open(sp)):
            if r["scale_g"] not in ("", None):
                g = float(r["scale_g"]) - float(r["tare_g"])
                lever = float(r["lever_mm"]) * 1e-3
                pts.append((float(r["delta"]), g * 1e-3 * G * lever, "static", int(r["rep"])))
    # --- accel (free rotor)
    for p, meta, cap in load_dir(d, "accel_d*.csv"):
        t = time_s(cap["t_us"])
        y = unwrap_counts(cap["enc"]) * (2 * np.pi / 16384.0)       # rad
        on = np.where(cap["delta"] != 0)[0]
        if len(on) < 6:
            continue
        ts = t[on[0]]                                                   # first sample under the commanded delta
        sel = np.zeros(len(t), bool)
        sel[on] = True
        sel &= (t >= ts + 0.3e-3)                                       # skip the current-rise / first-step transient
        if sel.sum() < 6:
            continue
        tt, yy = t[sel] - ts, y[sel]
        c = np.polyfit(tt, yy - yy[0], 2)                              # y = c2 t^2 + c1 t + c0
        acc = 2 * c[0]                                                   # rad/s^2
        J = float(meta.get("j_gcm2", 54.0)) * 1e-7                       # kg m^2
        pts.append((float(meta["delta"]), J * acc, "accel", 0))
    if not pts:
        P("T1: no usable data in %s" % d)
        print("\n".join(lines))
        return 1
    res = {}
    for src in ("static", "accel"):
        q = [(a, b, e) for a, b, s, e in pts if s == src]
        if len(q) < 5:
            continue
        dl = np.array([x[0] for x in q]); T = np.array([x[1] for x in q]); rep = np.array([x[2] for x in q])
        coef, fit = sine_fit(dl, T)
        a, b, c0 = coef[1], coef[2], coef[0]
        R = math.hypot(a, b)
        phase_u = math.atan2(b, a) * 1024.0 / (2 * math.pi)           # T = R sin(2*pi*(delta + phase_u)/1024)
        coef3, fit3 = sine_fit(dl, T, harmonics=(1, 3))
        third = math.hypot(coef3[3], coef3[4]) / R * 100.0 if R > 0 else float("nan")
        # repeatability: spread of repeated deltas relative to R
        spread = []
        for u in np.unique(dl):
            m = T[dl == u]
            if len(m) >= 2:
                spread.append(np.std(m, ddof=1))
        rep_pct = (max(spread) / R * 100.0) if spread and R > 0 else float("nan")
        res[src] = dict(R=R, phase_u=phase_u, c0=c0, r2=r2(T, fit), third=third, rep_pct=rep_pct, n=len(T), dl=dl, T=T, fit=fit)
        P("T1 [%s]  n=%d  Tmax = %.4g N*m (%.3g N*cm)   zero-crossing offset = %+.1f ustep (%+.1f deg elec)   offset torque = %.3g N*m"
          % (src, len(T), R, R * 100, phase_u, phase_u * 360 / 1024, c0))
        P("     R^2 of sine fit = %.4f   3rd-harmonic = %.1f%% of fundamental   worst repeat spread = %.1f%% of Tmax"
          % (res[src]["r2"], third, rep_pct))
        ok = [res[src]["r2"] >= T1_GATES["r2_min"], abs(phase_u) <= T1_GATES["phase_err_ustep_max"],
              (not math.isnan(rep_pct)) and rep_pct <= T1_GATES["repeat_pct_max"], third <= T1_GATES["third_harm_pct_max"]]
        P("     gates (PROPOSED, not Taylor-approved): R2>=%.2f %s | |offset|<=%g ustep %s | repeat<=%g%% %s | 3rd harm<=%g%% %s"
          % (T1_GATES["r2_min"], "ok" if ok[0] else "FAIL", T1_GATES["phase_err_ustep_max"], "ok" if ok[1] else "FAIL",
             T1_GATES["repeat_pct_max"], "ok" if ok[2] else ("n/a" if math.isnan(rep_pct) else "FAIL"), T1_GATES["third_harm_pct_max"], "ok" if ok[3] else "FAIL"))
    if "static" in res and "accel" in res:
        P("T1 cross-check: Tmax static/accel = %.2f (1.0 = the J used for the accel method is right)" % (res["static"]["R"] / res["accel"]["R"]))
    fig, ax = plt.subplots(1, 1, figsize=(7, 4.5))
    for src, col in (("static", "tab:blue"), ("accel", "tab:orange")):
        if src in res:
            r = res[src]
            ax.plot(r["dl"], r["T"] * 100, "o", color=col, label="%s data" % src)
            xs = np.linspace(-256, 256, 200)
            ax.plot(xs, (r["c0"] + r["R"] * np.sin(2 * np.pi * (xs + r["phase_u"]) / 1024)) * 100, "-", color=col, label="%s sine fit (R2 %.3f)" % (src, r["r2"]))
    ax.set_xlabel("delta (ustep, 1024 = 1 electrical cycle)"); ax.set_ylabel("torque (N*cm)"); ax.grid(True); ax.legend()
    ax.set_title("T1 torque vs delta")
    save_fig(fig, d, "torque_t1")
    write_summary(d, "t1", lines)
    print("\n".join(lines))
    return 0


# ------------------------------------------------------------------ T2
def analyze_t2(d):
    lines = []
    P = lines.append
    lat_fit, lat_thr = [], []
    fig, ax = plt.subplots(1, 1, figsize=(7, 4.5))
    for p, meta, cap in load_dir(d, "step_*.csv"):
        t = time_s(cap["t_us"])
        y = unwrap_counts(cap["enc"])
        ti = trig_time(cap)
        if ti < 8 or ti > len(t) - 8:
            continue
        pre = y[:ti]
        base, sig = pre.mean(), max(pre.std(), 0.3)
        tt = t - t[ti]
        dev = np.abs(y - base)
        thr = max(5 * sig, 1.5)
        on = None
        for i in range(ti + 1, len(t) - 3):
            if dev[i] > thr and dev[i + 1] >= dev[i] * 0.999 and dev[i + 2] >= dev[i + 1] * 0.999:
                on = i
                break
        if on is None:
            P("  %s: no onset found" % os.path.basename(p))
            continue
        lat_thr.append(tt[on] * 1e3)
        # constant-acceleration model with an unknown start t0: y = base + 0.5*a*max(t - t0, 0)^2,
        # fitted over the pre-trigger baseline plus the first ~40 counts of motion
        from scipy.optimize import least_squares
        sgn = np.sign(np.median(y[on:on + 4] - base)) or 1.0
        end = np.searchsorted(dev[ti:] > 40.0, True) + ti if np.any(dev[ti:] > 40.0) else len(t)
        w = slice(max(0, ti - 200), end)
        tw_, yw = tt[w], (y[w] - base) * sgn

        def resid(q):
            return q[0] + 0.5 * q[1] * np.maximum(tw_ - q[2], 0.0) ** 2 - yw
        a0 = 2 * max(dev[min(end - 1, len(t) - 1)], 5.0) / max(tt[min(end - 1, len(t) - 1)], 1e-4) ** 2
        sol = least_squares(resid, [0.0, a0, tt[on] * 0.5], bounds=([-5, 0, -2e-3], [5, np.inf, tt[min(end - 1, len(t) - 1)]]))
        if sol.success:
            lat_fit.append(sol.x[2] * 1e3)
        ax.plot(tt * 1e3, (y - base) * np.sign(np.median(y[on:on + 4] - base) or 1), lw=0.8)
    if not lat_thr:
        P("T2: no usable steps in %s" % d)
        print("\n".join(lines))
        return 1
    lt, lf = np.array(lat_thr), np.array(lat_fit)
    P("T2 command -> first motion (threshold: > max(5 sigma, 1.5 counts), 3 rising samples): mean %.3f ms, sd %.3f ms, min %.3f, max %.3f (n=%d)"
      % (lt.mean(), lt.std(ddof=1) if len(lt) > 1 else 0, lt.min(), lt.max(), len(lt)))
    if len(lf):
        P("T2 command -> motion start, constant-acceleration fit with free start time: mean %.3f ms, sd %.3f ms (n=%d)"
          % (lf.mean(), lf.std(ddof=1) if len(lf) > 1 else 0, len(lf)))
    P("   time zero = the last encoder sample taken before the loop computed the step (+ up to ~0.2 ms compute) -> STEP burst -> TMC2209 chopper -> rotor.")
    best = (lf.mean() if len(lf) else lt.mean())
    P("   gate (PROPOSED): <= %.1f ms  -> %s" % (T2_GATES["latency_ms_max"], "ok" if best <= T2_GATES["latency_ms_max"] else "FAIL"))
    ax.set_xlabel("ms after the command"); ax.set_ylabel("displacement (counts, motion direction)"); ax.grid(True); ax.set_xlim(-2, 10)
    ax.set_title("T2 step response onset")
    save_fig(fig, d, "torque_t2")
    write_summary(d, "t2", lines)
    print("\n".join(lines))
    return 0


# ------------------------------------------------------------------ T3
def analyze_t3(d, b_list=(400, 1600)):
    lines = []
    P = lines.append
    rows = []
    for p, meta, cap in load_dir(d, "vel_*.csv"):
        t = time_s(cap["t_us"])
        y = unwrap_counts(cap["enc"])
        ti = trig_time(cap)
        sel = np.arange(len(t)) >= ti
        if sel.sum() < 40:
            continue
        ts, ys, om = t[sel], y[sel], cap["omega"][sel] / 1000.0
        coef = np.polyfit(ts, ys, 1)
        truth = coef[0] / 16384.0                              # rev/s over the whole capture
        resid_y = ys - np.polyval(coef, ts)
        row = dict(cfg=meta.get("config", "?"), speed=float(meta.get("speed", 0)), truth=truth, enc_sd=resid_y.std(), n=len(ts))
        row["fw_mean"] = om.mean(); row["fw_sd"] = om.std()
        for name, w in (("w0.5ms", 0.5e-3), ("w2ms", 2e-3), ("w4ms", 4e-3), ("w8ms", 8e-3)):
            v = sliding_slope(ts, ys, w)[20:] / 16384.0
            row[name + "_sd"] = v.std()
        rows.append(row)
    if not rows:
        P("T3: no captures in %s" % d)
        print("\n".join(lines)); return 1
    rows.sort(key=lambda r: (r["speed"], r["cfg"]))
    P("T3 velocity noise (rev/s). 'fw' = the estimate the firmware used; w*ms = offline sliding regression of the raw frames.")
    P("   cfg  speed  true   enc_sd[cnt]   fw_mean   fw_sd     w0.5ms   w2ms    w4ms    w8ms   | field-delta noise at B=%s (ustep, sd)" % "/".join(str(b) for b in b_list))
    for r in rows:
        dn = " / ".join("%.1f" % (b / 4.0 * r["fw_sd"]) for b in b_list)
        P("   %-3s  %4.1f  %5.3f  %8.2f     %7.4f  %7.4f   %7.4f %7.4f %7.4f %7.4f  | %s"
          % (r["cfg"], r["speed"], r["truth"], r["enc_sd"], r["fw_mean"], r["fw_sd"], r["w0.5ms_sd"], r["w2ms_sd"], r["w4ms_sd"], r["w8ms_sd"], dn))
    rest = [r for r in rows if r["speed"] == 0]
    if rest:
        best = min(rest, key=lambda r: r["fw_sd"])
        P("   best at rest: config %s, sd %.4f rev/s (gate PROPOSED <= %.3f -> %s). 1 count in 0.5 ms = 0.122 rev/s; the old 4-tick damper had a 0.03 rev/s quantum."
          % (best["cfg"], best["fw_sd"], T3_GATES["rest_sigma_rev_s_max"], "ok" if best["fw_sd"] <= T3_GATES["rest_sigma_rev_s_max"] else "FAIL"))
    fig, ax = plt.subplots(1, 1, figsize=(8, 4.5))
    cfgs = sorted(set(r["cfg"] for r in rows))
    sps = sorted(set(r["speed"] for r in rows))
    wdt = 0.8 / max(1, len(sps))
    for k, sp in enumerate(sps):
        ax.bar([i + k * wdt for i in range(len(cfgs))], [next((r["fw_sd"] for r in rows if r["cfg"] == c and r["speed"] == sp), 0) for c in cfgs],
               wdt, label="%.1f rev/s" % sp)
    ax.set_xticks([i + 0.4 - wdt / 2 for i in range(len(cfgs))]); ax.set_xticklabels(cfgs)
    ax.set_ylabel("firmware omega-hat sd (rev/s)"); ax.set_yscale("log"); ax.legend(); ax.grid(True, which="both", axis="y")
    ax.set_title("T3 velocity estimator noise by config")
    save_fig(fig, d, "torque_t3")
    write_summary(d, "t3", lines)
    print("\n".join(lines))
    return 0


# ------------------------------------------------------------------ T4
def omega_from_capture(cap):
    t = time_s(cap["t_us"])
    y = unwrap_counts(cap["enc"])
    w = sliding_slope(t, y, 4e-3) / 16384.0           # rev/s, offline: independent of the firmware estimator
    return t, y, w


def fit_decay(t, w, ti, omega_n):
    """Return dict(zeta, kind, tau, f, r2, peak, ok, note) for one flick.
    Ringing (velocity crosses zero with real amplitude) -> log decrement of successive half-cycle peaks.
    Monotone decay -> exp fit of |w|; zeta_eq = 1/(2 tau w_n) at the open-loop ring frequency."""
    sel = np.arange(len(t)) >= ti
    ts, ws = t[sel], w[sel]
    if len(ts) < 30:
        return dict(ok=False, note="capture too short")
    early = ts < ts[0] + 0.25
    kpk = int(np.argmax(np.abs(ws[early]))) if np.any(early) else 0
    pk = abs(ws[kpk])
    if pk < 0.08:
        return dict(ok=False, note="flick too weak (peak %.3f rev/s)" % pk, peak=pk)
    after, tafter = ws[kpk:], ts[kpk:]
    res = dict(peak=pk, ok=True)
    # zero crossings with hysteresis (3% of peak) so noise near zero is not counted
    hyst = 0.03 * pk
    cur = np.sign(after[0])
    cross = []
    for i in range(1, len(after)):
        if after[i] * cur < -hyst:
            cross.append(i)
            cur = -cur
    if len(cross) >= 2:
        edges = [0] + cross + [len(after)]
        peaks, tpk = [], []
        for e0, e1 in zip(edges[:-1], edges[1:]):
            seg = np.abs(after[e0:e1])
            if len(seg):
                j = int(np.argmax(seg))
                peaks.append(seg[j]); tpk.append(tafter[e0 + j])
        use = [i for i, p in enumerate(peaks) if p > 0.04 * pk]
        use = use[:max(2, next((k for k in range(1, len(use)) if use[k] != use[k - 1] + 1), len(use)))]
        if len(use) >= 2:
            pks = np.array([peaks[i] for i in use])
            dh = -np.mean(np.diff(np.log(pks)))                      # log decrement per HALF cycle
            zeta = dh / math.sqrt(math.pi ** 2 + dh ** 2) if dh > 0 else float("nan")
            half = np.mean(np.diff([tpk[i] for i in use]))
            kind = "ringing" if dh > 0 else "growing"
            res.update(kind=kind, zeta=zeta, f=1.0 / (2 * half) if half > 0 else float("nan"), r2=float("nan"),
                       tau=float("nan"), note="log decrement over %d half-cycles" % (len(use) - 1))
            return res
    thr = 0.12 * pk
    end = next((i for i in range(1, len(after)) if abs(after[i]) < thr), len(after))
    seg_t, seg_w = tafter[:end], np.abs(after[:end])
    m = seg_w > 0.02 * pk
    if m.sum() < 8:
        if end < len(after) and end >= 1:
            tau_ub = max(tafter[end] - tafter[0], 1e-4) / math.log(pk / thr)
            res.update(kind="fast-decay", zeta=1.0 / (2.0 * tau_ub * omega_n), tau=tau_ub, r2=float("nan"), f=float("nan"),
                       note="decayed in %d samples: zeta is a LOWER bound" % end)
            return res
        return dict(ok=False, note="decay window too short", peak=pk)
    cf = np.polyfit(seg_t[m], np.log(seg_w[m]), 1)
    if cf[0] >= 0:
        res.update(kind="growing", zeta=float("nan"), tau=float("nan"), r2=0.0, f=float("nan"), note="velocity not decaying")
        return res
    tau = -1.0 / cf[0]
    rr = r2(np.log(seg_w[m]), np.polyval(cf, seg_t[m]))
    res.update(kind="exp-decay", zeta=1.0 / (2.0 * tau * omega_n), tau=tau, r2=rr, f=float("nan"),
               note="tau=%.1f ms; zeta_eq = 1/(2 tau w_n) at the open-loop ring" % (tau * 1e3))
    return res


def chatter(t, w, ti):
    """Sustained oscillation / growth late in a capture. A slow monotone decay is NOT chatter:
    chatter = the late third keeps changing sign with real amplitude, or grows past the early peak."""
    sel = np.arange(len(t)) >= ti
    ts, ws = t[sel], w[sel]
    if len(ts) < 200:
        return False
    n = len(ts)
    late = ws[int(0.66 * n):]
    early_pk = np.abs(ws[:int(0.25 * n)]).max()
    rl = np.sqrt(np.mean(late ** 2))
    sign_changes = int(np.sum(np.abs(np.diff(np.sign(late[np.abs(late) > 0.02]))) > 0))
    return bool((rl > 0.04 and sign_changes >= 8) or np.abs(late).max() > 1.2 * early_pk)


def analyze_t4(d):
    P_ = PASS_BAR
    omega_n = 2 * math.pi * P_["f_ring_open_hz"]
    runs = {}
    traces = {}
    for p, meta, cap in load_dir(d, "damp_B*.csv"):
        B = int(meta.get("B", -1))
        t, y, w = omega_from_capture(cap)
        ti = trig_time(cap)
        r = fit_decay(t, w, ti, omega_n)
        fault = int(meta.get("fault", 0))
        r["limp"] = fault in LIMP_FAULTS and fault != 8      # 8 = still moving at exit: benign
        r["chatter"] = chatter(t, w, ti)
        r["fault"] = fault
        r["file"] = os.path.basename(p)
        r["ks"] = meta.get("ks", 0)
        runs.setdefault(B, []).append(r)
        traces.setdefault(B, (t - t[ti], w))
    lines = []
    P = lines.append
    if not runs:
        P("T4: no captures in %s" % d)
        print("\n".join(lines)); return 1
    Bs = sorted(runs)
    P("T4 damping on the arm. PASS BAR (Taylor-approved): zeta >= %.2f (target %.2f), gain margin >= %.1f dB; open loop: %.1f Hz ring, zeta %.2f."
      % (P_["zeta_min"], P_["zeta_target"], P_["gain_margin_db"], P_["f_ring_open_hz"], P_["zeta_open"]))
    P("   B      flicks  zeta(median)  kind          tau[ms]  peak[rev/s]  unstable?")
    agg = {}
    for B in Bs:
        rs = runs[B]
        zs = [r["zeta"] for r in rs if r.get("ok") and not math.isnan(r.get("zeta", float("nan")))]
        sustained = [r for r in rs if r.get("kind") == "ringing" and not math.isnan(r.get("zeta", float("nan"))) and r["zeta"] < 0.02]
        unst = any(r["limp"] or r["chatter"] or r.get("kind") == "growing" for r in rs) or bool(sustained)
        kinds = ",".join(sorted(set(r.get("kind", "-") for r in rs if r.get("ok"))))
        taus = [r["tau"] * 1e3 for r in rs if r.get("ok") and not math.isnan(r.get("tau", float("nan")))]
        pks = [r.get("peak", 0) for r in rs]
        z = float(np.median(zs)) if zs else float("nan")
        agg[B] = dict(zeta=z, unstable=unst, n=len(rs), valid=len(zs))
        why = []
        if any(r["limp"] for r in rs): why.append("limp fault")
        if any(r["chatter"] for r in rs): why.append("sustained oscillation")
        if any(r.get("kind") == "growing" for r in rs): why.append("not decaying")
        if sustained: why.append("rings with zeta < 0.02 (sustained)")
        P("   %-6d %2d/%d    %-12s  %-12s  %-7s  %-10.2f   %s" % (B, len(zs), len(rs), ("%.3f" % z) if zs else "n/a", kinds or "-",
                                                                  ("%.0f" % np.median(taus)) if taus else "-", np.median(pks) if pks else 0,
                                                                  "YES (%s)" % "; ".join(why) if unst else "no"))
    stable_ok = [B for B in Bs if not agg[B]["unstable"] and not math.isnan(agg[B]["zeta"])]
    unstable = [B for B in Bs if agg[B]["unstable"]]
    passive = agg.get(0, {}).get("zeta", float("nan"))
    ring_ks = any(int(float(r.get("ks", 0) or 0)) for rs in runs.values() for r in rs)
    first_ring = next((B for B in Bs if B > 0 and any(r.get("kind") == "ringing" for r in runs[B])), None)
    ctrl = [B for B in stable_ok if B > 0]                       # B = 0 is no controller: never the pass point
    b_min = next((B for B in ctrl if agg[B]["zeta"] >= P_["zeta_min"]), None)
    b_tgt = next((B for B in ctrl if agg[B]["zeta"] >= P_["zeta_target"]), None)
    b_crit = min(unstable) if unstable else None
    if b_crit is not None and b_min is not None and b_min >= b_crit:
        b_min = None                                   # the only B that damped enough is at/after the instability
    b_max_stable = max([B for B in Bs if B > 0 and not agg[B]["unstable"] and (b_crit is None or B < b_crit)], default=None)
    verdict, why = "NO-GO", []
    gm = None
    if b_min is None:
        why.append("no stable B > 0 reached zeta >= %.2f (best %.3f)" % (P_["zeta_min"], max([agg[B]["zeta"] for B in ctrl if not math.isnan(agg[B]["zeta"])], default=float("nan"))))
        if not stable_ok:
            verdict = "INCONCLUSIVE"
            why.append("no valid flick fits; check capture quality")
    else:
        if b_crit is not None:
            gm = 20 * math.log10(b_crit / b_min)
            gm_note = "gain margin = 20 log10(B_unstable %d / B_pass %d) = %.1f dB" % (b_crit, b_min, gm)
        else:
            gm = 20 * math.log10(b_max_stable / b_min) if b_max_stable else None
            gm_note = ("sweep never went unstable: gain margin is AT LEAST 20 log10(%d/%d) = %.1f dB (a lower bound)" % (b_max_stable, b_min, gm)) if gm is not None else "n/a"
        why.append(gm_note)
        if gm is not None and gm >= P_["gain_margin_db"]:
            verdict = "GO" + (" (target zeta %.2f met at B=%d)" % (P_["zeta_target"], b_tgt) if b_tgt else " (min zeta only; target %.2f not reached)" % P_["zeta_target"])
        else:
            verdict = "NO-GO"
            why.append("gain margin below %.1f dB" % P_["gain_margin_db"])
            if b_crit is None:
                verdict = "INCONCLUSIVE"
                why.append("sweep stopped before instability: extend --bs upward to bracket the margin")
    P("")
    if not math.isnan(passive) and passive >= P_["zeta_min"]:
        P("   ! B=0 (no damping command) already decays with zeta_eq %.2f: friction/back-EMF/loop delay, not the controller."
          " The open-loop ring had zeta %.2f; check the B=0 runs really coast before trusting the B sweep." % (passive, P_["zeta_open"]))
    if first_ring is not None and not ring_ks:
        P("   note: with no spring (Ks = 0) the arm has nothing to ring against; ringing from B=%d up is the damping loop's own"
          " delay-driven oscillation (phase margin shrinking). The 'unstable' B below is where it stops decaying." % first_ring)
    P("   B_pass (zeta >= %.2f): %s | B_target (zeta >= %.2f): %s | first unstable B: %s" % (P_["zeta_min"], b_min, P_["zeta_target"], b_tgt, b_crit))
    for w_ in why:
        P("   - %s" % w_)
    P("   VERDICT: %s" % verdict)
    P("   (zeta for a pure-damping decay is the EQUIVALENT ratio at the open-loop %.1f Hz resonance: 1/(2 tau w_n); a run with a spring uses the log decrement directly.)" % P_["f_ring_open_hz"])
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.8))
    for B in Bs:
        if B in traces:
            tt, ww = traces[B]
            m = (tt >= -0.05) & (tt <= 1.0)
            axs[0].plot(tt[m], ww[m], lw=0.9, label="B=%d" % B)
    axs[0].set_xlabel("s after trigger"); axs[0].set_ylabel("omega (rev/s)"); axs[0].grid(True); axs[0].legend(fontsize=7)
    axs[0].set_title("flick response (first flick per B)")
    xs = [B for B in Bs if not math.isnan(agg[B]["zeta"])]
    axs[1].semilogx([max(B, 1) for B in xs], [agg[B]["zeta"] for B in xs], "o-")
    for B in unstable:
        axs[1].axvline(max(B, 1), color="r", ls=":", lw=1)
    axs[1].axhline(P_["zeta_min"], color="orange", ls="--", label="min %.2f" % P_["zeta_min"])
    axs[1].axhline(P_["zeta_target"], color="g", ls="--", label="target %.2f" % P_["zeta_target"])
    axs[1].axhline(P_["zeta_open"], color="gray", ls=":", label="open loop %.2f" % P_["zeta_open"])
    axs[1].set_xlabel("B (Test_B units)"); axs[1].set_ylabel("damping ratio zeta"); axs[1].grid(True, which="both"); axs[1].legend()
    axs[1].set_title("%s" % verdict)
    save_fig(fig, d, "torque_t4")
    write_summary(d, "t4", lines)
    print("\n".join(lines))
    return 0 if verdict.startswith("GO") else (3 if verdict.startswith("NO") else 4)


# ------------------------------------------------------------------ T5 (scaffold)
def analyze_t5(d):
    lines = []
    for p, meta, cap in load_dir(d, "casc_*.csv"):
        t = time_s(cap["t_us"])
        y = unwrap_counts(cap["enc"])
        y = y - y[0]
        tgt = float(meta.get("target", 0))
        fin = y[-max(5, len(y) // 10):].mean()
        pk = (y.max() if tgt > 0 else y.min())
        os_pct = (abs(pk - tgt) / abs(tgt) * 100.0) if abs(tgt) > 0 and abs(pk) > abs(tgt) else 0.0
        band = 0.02 * abs(tgt)
        idx = np.where(np.abs(y - tgt) > band)[0]
        ts = t[idx[-1]] if len(idx) else 0.0
        lines.append("T5 %s: target %+g counts, final %.1f, overshoot %.1f%%, 2%% settle %.0f ms (SCAFFOLD: no pass bar defined)"
                     % (os.path.basename(p), tgt, fin, os_pct, ts * 1e3))
    if not lines:
        lines.append("T5: no captures in %s" % d)
    write_summary(d, "t5", lines)
    print("\n".join(lines))
    return 0


# ------------------------------------------------------------------ selftest
def selftest():
    import tempfile
    from torque_lib import write_capture_csv
    rng = np.random.default_rng(3)
    ok = True

    def cap_from(y_counts, t, trig, deltas=None):
        enc = (np.round(y_counts).astype(np.int64)) % 16384
        n = len(t)
        flags = np.zeros(n, dtype=np.int64)
        flags[trig] = 0x8000
        return dict(trig=trig, n=n, t_us=(t * 1e6).astype(np.int64), enc=enc, delta=np.zeros(n, dtype=np.int64),
                    omega=np.zeros(n, dtype=np.int64), flags=flags)

    def check(name, cond, info=""):
        nonlocal ok
        print("  %-62s %s %s" % (name, "ok" if cond else "FAIL", info))
        ok = ok and cond

    # --- T4: exp decays with known tau; B=2400 diverges
    d = tempfile.mkdtemp()
    dt = 0.0005
    t = np.arange(0, 1.8, dt)
    trig = 200
    for B, tau in ((0, 2.0), (200, 0.2), (800, 0.045), (1600, 0.03)):
        for fl in range(2):
            w = np.where(t >= t[trig], 0.8 * np.exp(-(t - t[trig]) / tau), 0.0) * 16384
            y = 100 + np.cumsum(w * dt) + rng.normal(0, 0.3, len(t))
            write_capture_csv(os.path.join(d, "damp_B%04d_f%d.csv" % (B, fl)), dict(B=B, fault=0), cap_from(y, t, trig))
    # unstable: growing oscillation at 40 Hz
    w = np.where(t >= t[trig], 0.4 * np.exp((t - t[trig]) * 2.0) * np.sin(2 * np.pi * 40 * (t - t[trig])), 0.0) * 16384
    y = 100 + np.cumsum(w * dt)
    write_capture_csv(os.path.join(d, "damp_B3200_f0.csv"), dict(B=3200, fault=0), cap_from(y, t, trig))
    import io, contextlib
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        rc = analyze_t4(d)
    txt = buf.getvalue()
    wn = 2 * math.pi * PASS_BAR["f_ring_open_hz"]
    for B, tau in ((200, 0.2), (800, 0.045), (1600, 0.03)):
        z = 1.0 / (2 * tau * wn)
        line = [l for l in txt.splitlines() if l.strip().startswith(str(B) + " ")]
        got = float(line[0].split()[2]) if line else float("nan")
        check("T4 zeta_eq at B=%d (true %.3f)" % (B, z), abs(got - z) / z < 0.15, "got %.3f" % got)
    check("T4 flags the growing oscillation as unstable", "YES" in [l for l in txt.splitlines() if l.strip().startswith("3200")][0])
    check("T4 verdict GO with GM from the unstable point", "VERDICT: GO" in txt, [l for l in txt.splitlines() if "VERDICT" in l][0].strip())
    # --- T4 with a spring: damped ring, log decrement must recover zeta
    d = tempfile.mkdtemp()
    dt = 0.0005
    t = np.arange(0, 1.5, dt)
    trig = 100
    for B, z in ((0, 0.05), (400, 0.2), (800, 0.35)):
        wd = 2 * np.pi * 5.6 * math.sqrt(1 - z * z)
        tt = np.maximum(t - t[trig], 0)
        w = np.where(t >= t[trig], 0.8 * np.exp(-z * 2 * np.pi * 5.6 * tt) * np.cos(wd * tt), 0.0) * 16384
        y = 100 + np.cumsum(w * dt) + rng.normal(0, 0.3, len(t))
        write_capture_csv(os.path.join(d, "damp_B%04d_f0.csv" % B), dict(B=B, fault=0, ks=20), cap_from(y, t, trig))
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        analyze_t4(d)
    for B, z in ((0, 0.05), (400, 0.2), (800, 0.35)):
        line = [l for l in buf.getvalue().splitlines() if l.strip().startswith(str(B) + " ")]
        got = float(line[0].split()[2]) if line and line[0].split()[2] != "n/a" else float("nan")
        check("T4 ring: log decrement at B=%d (true zeta %.2f)" % (B, z), abs(got - z) < 0.04 + 0.15 * z, "got %.3f (%s)" % (got, line[0].split()[3] if line else "-"))
    # --- T2: onset at known delay
    d = tempfile.mkdtemp()
    for k in range(6):
        dt = 0.0005 / 24
        t = np.arange(0, 0.03, dt)
        ti = int(0.01 / dt)
        t0 = 0.0008 + rng.normal(0, 0.00005)
        a = 2.0e6
        y = np.where(t > t[ti] + t0, 0.5 * a * (t - t[ti] - t0) ** 2, 0.0) + 5000 + rng.normal(0, 0.2, len(t))
        write_capture_csv(os.path.join(d, "step_%02d.csv" % k), dict(delta=16), cap_from(y, t, ti))
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        analyze_t2(d)
    m = [l for l in buf.getvalue().splitlines() if "free start time" in l]
    got = float(m[0].split("mean ")[1].split(" ms")[0]) if m else float("nan")
    check("T2 fitted latency recovers 0.8 ms", abs(got - 0.8) < 0.1, "got %.3f ms" % got)
    # --- T1: sine with phase offset, accel method
    d = tempfile.mkdtemp()
    k = 0
    J = 54.0e-7
    for dl in (-256, -128, -64, -32, 32, 64, 128, 256) * 2:
        Tm = 0.07 * math.sin(2 * math.pi * (dl + 10) / 1024)
        acc = Tm / J
        dt = 0.0005 / 24
        t = np.arange(0, 0.009, dt)
        ti = int(0.003 / dt)
        y = np.where(t > t[ti], 0.5 * acc * (t - t[ti]) ** 2, 0.0) * 16384 / (2 * math.pi) + 5000
        c = cap_from(y, t, 0)
        c["delta"] = np.where(t > t[ti], dl, 0).astype(np.int64)
        write_capture_csv(os.path.join(d, "accel_d%+04d_%02d.csv" % (dl, k)), dict(delta=dl, j_gcm2=54.0), c)
        k += 1
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        analyze_t1(d)
    m = [l for l in buf.getvalue().splitlines() if l.startswith("T1 [accel]")]
    check("T1 accel method recovers Tmax 0.07 N*m and +10 ustep offset", bool(m) and "0.07" in m[0] and "+10" in m[0].split("offset =")[1][:6], m[0][:100] if m else "")
    # --- T3
    d = tempfile.mkdtemp()
    t = np.arange(0, 0.5, 0.0005)
    for sp in (0.0, 1.0):
        for cfg in ("A", "D"):
            y = 5000 + sp * 16384 * t + rng.normal(0, 0.4, len(t))
            c = cap_from(y, t, 10)
            c["omega"] = np.round(rng.normal(sp, 0.05 if cfg == "A" else 0.01, len(t)) * 1000).astype(np.int64)
            write_capture_csv(os.path.join(d, "vel_%s_s%g.csv" % (cfg, sp)), dict(config=cfg, speed=sp), c)
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        analyze_t3(d)
    check("T3 table produced for 4 captures", buf.getvalue().count("\n   ") >= 4)
    print("selftest %s" % ("PASSED" if ok else "FAILED"))
    return 0 if ok else 1


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    cmd = sys.argv[1]
    if cmd == "selftest":
        return selftest()
    if len(sys.argv) < 3:
        print(__doc__)
        return 1
    d = sys.argv[2]
    return dict(t1=analyze_t1, t2=analyze_t2, t3=analyze_t3, t4=analyze_t4, t5=analyze_t5)[cmd](d)


if __name__ == "__main__":
    sys.exit(main())
