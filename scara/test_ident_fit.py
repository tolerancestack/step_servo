#!/usr/bin/env python3
"""Offline test for ident_fit.py (plain asserts; run: ~/miniforge3/bin/python scara/test_ident_fit.py).

Builds a capture exactly as firmware Test_Mode 6 records it:
  * field offsets di[k] = chirp_offsets(k) (integer ustep, 2 kHz ticks)
  * the plant sees di[k] from the START of tick k (ZOH over the tick) through a pure delay Td_true
    and a 2nd-order low-pass, simulated at 16 kHz (exact ZOH discretisation)
  * a record is taken every DECIM ticks at t = k*dt BEFORE command k acts, so it carries
    delta = di[k-1] (the firmware's prev_di) and the rotor angle at t, quantised to 1 encoder
    count and wrapped to 14 bit, t_us a u32 that wraps mid-capture.
Alignment: ident_fit.prepare() shifts delta back one tick, so the fitted delay is measured from
the instant the command was computed: expected Td_fit = Td_true + TICK/2 (ZOH half tick)."""
import os
import sys

import numpy as np
from scipy import signal

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ident_fit as F  # noqa: E402

DT = 0.0005
FS_FINE = 16000
NF = int(round(DT * FS_FINE))        # fine samples per tick (8)


def make_capture(f_hz, zeta, td, amp=10, decim=4, dur=6.0, f0=1.0, f1=30.0, noise_counts=0.0, seed=1, k0=1.0):
    wn = 2 * np.pi * f_hz
    nticks = int(round(dur / DT))
    di = F.chirp_offsets(nticks, amp, round(f0 * 10) * 0.1, f1, dur)                # ustep
    u_counts = di / 3.125
    u_fine = np.repeat(u_counts, NF)                                                # ZOH from tick start
    nd = int(round(td * FS_FINE))
    u_del = np.concatenate((np.zeros(nd), u_fine))[: len(u_fine)]
    sysd = signal.cont2discrete(([k0 * wn ** 2], [1.0, 2 * zeta * wn, wn ** 2]), 1.0 / FS_FINE, method="zoh")
    y_fine = signal.lfilter(sysd[0].ravel(), sysd[1], u_del)                        # y at fine index j = time j/FS_FINE
    rng = np.random.default_rng(seed)
    ks = np.arange(0, nticks, decim)
    y_s = y_fine[ks * NF] + 20000.0                                                 # rotor at the start of tick k
    if noise_counts > 0:
        y_s = y_s + rng.normal(0.0, noise_counts, len(y_s))
    enc = np.mod(np.round(y_s), 16384).astype(np.int64)
    delta = np.where(ks > 0, di[np.maximum(ks - 1, 0)], 0).astype(np.int64)         # prev_di
    t0 = (1 << 32) - 1_500_000                                                      # u32 wrap inside the capture
    t_us = (t0 + ks * 500) % (1 << 32)
    return dict(t_us=t_us, enc=enc, delta=delta, omega=np.zeros_like(enc), flags=np.zeros_like(enc), trig=0)


def check(cond, msg):
    if not cond:
        print("FAIL: " + msg)
        sys.exit(1)
    print("ok   " + msg)


def test_chirp():
    # hand-computed: amp 10, f0 1.0 Hz, f1 30 Hz, T 6 s, tick 3000 (t = 1.5 s, past the taper)
    f0, f1, T, amp, t = 1.0, 30.0, 6.0, 10.0, 1.5
    lnk = np.log(f1 / f0)
    ph = 2 * np.pi * f0 * T / lnk * (np.exp(lnk * t / T) - 1.0)
    want = int(np.floor(amp * np.sin(ph) + 0.5)) if np.sin(ph) >= 0 else int(np.ceil(amp * np.sin(ph) - 0.5))
    got = int(F.chirp_offsets(np.array([t]), 10, 1.0, 30.0, 6.0)[0])
    check(got == want, "chirp_offsets matches the firmware formula by hand (t=1.5 s: %d == %d)" % (got, want))
    c = F.chirp_offsets(12000, 10, 1.0, 30.0, 6.0)
    check(abs(int(np.max(np.abs(c))) - 10) <= 1, "max |offset| == amp +-1 (%d)" % np.max(np.abs(c)))
    check(c[0] == 0 and abs(c[-1]) <= 1, "taper: starts at 0 and ends at 0")
    check(int(np.max(np.abs(F.chirp_offsets(100, 255, 1.0, 30.0, 6.0)))) <= 48, "amp clamped to 48 like the firmware")


def run_truth(f_hz, zeta, td, noise=0.0, seed=1):
    cap = make_capture(f_hz, zeta, td, noise_counts=noise, seed=seed)
    res, f, H = F.analyze(cap, 1.0, 30.0)
    return res


def main():
    test_chirp()
    truths = [(5.7, 0.05, 0.004), (12.0, 0.08, 0.003), (3.0, 0.15, 0.005)]
    print("\n%-26s | %-26s | err wn / zeta / Td(ms)" % ("truth f / zeta / Td+dt/2", "fit f / zeta / Td"))
    for tr in truths:
        res = run_truth(*tr)
        td_exp = tr[2] + F.TICK_S / 2
        ewn = abs(res["f_hz"] / tr[0] - 1)
        ez = abs(res["zeta"] / tr[1] - 1)
        etd = abs(res["delay_s"] - td_exp)
        print("%5.2f Hz %.3f %5.2f ms    | %5.2f Hz %.3f %5.2f ms    | %.1f%% %.1f%% %.2f  K0 %.2f rms %.3f %s"
              % (tr[0], tr[1], td_exp * 1e3, res["f_hz"], res["zeta"], res["delay_s"] * 1e3,
                 ewn * 100, ez * 100, etd * 1e3, res["dc_gain"], res["fit_rms_rel"], res["warnings"]))
        check(ewn < 0.05, "clean: wn within 5%% for truth %.1f Hz (%.1f%%)" % (tr[0], ewn * 100))
        check(ez < 0.05, "clean: zeta within 5%% for truth zeta %.2f (%.1f%%)" % (tr[1], ez * 100))
        check(etd < 0.0015 and (td_exp < 0.003 or etd / td_exp < 0.05 or etd < 0.0015),
              "clean: Td within 1.5 ms for truth %.1f ms (err %.2f ms)" % (td_exp * 1e3, etd * 1e3))
    print("\nwith 3 counts of white encoder noise (3 seeds):")
    for tr in truths:
        for seed in (1, 2, 3):
            res = run_truth(*tr, noise=3.0, seed=seed)
            ewn = abs(res["f_hz"] / tr[0] - 1)
            ez = abs(res["zeta"] / tr[1] - 1)
            print("  truth %5.2f Hz %.3f seed %d -> fit %5.2f Hz %.3f Td %.2f ms (err %.1f%% / %.1f%%)"
                  % (tr[0], tr[1], seed, res["f_hz"], res["zeta"], res["delay_s"] * 1e3, ewn * 100, ez * 100))
            check(ewn < 0.05, "noisy: wn within 5%% (truth %.1f Hz seed %d)" % (tr[0], seed))
            check(ez < 0.15, "noisy: zeta within 15%% (truth %.1f Hz seed %d)" % (tr[0], seed))
    # warnings: a too-big amplitude on a lightly damped plant must flag nonlinearity
    cap = make_capture(5.7, 0.03, 0.004, amp=24)
    res, _, _ = F.analyze(cap, 1.0, 30.0)
    check(any("nonlinear" in w for w in res["warnings"]), "large excursion raises the nonlinear-torque warning")
    cap = make_capture(5.7, 0.05, 0.004, amp=10, dur=1.0)
    res, _, _ = F.analyze(cap, 1.0, 30.0)
    check(any("shorter than 3 periods" in w for w in res["warnings"]), "1 s capture raises the short-capture warning")
    print("\nALL OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
