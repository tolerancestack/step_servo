#!/usr/bin/env python3
"""ident_fit.py - host-side plant identification from a firmware Test_Mode 6 (IDENT) capture.

The firmware (core/torque_test.c, mode 6) holds the field at its entry angle and adds a
log chirp of +-AMP ustep. Every decimated tick it records {t_us, raw 14-bit encoder, delta}.
delta = the field offset (ustep) that was in force while that sample was taken, i.e. the
offset COMMANDED ONE TICK EARLIER. This module turns that into the empirical field-angle ->
rotor FRF and fits

    G(s) = K0 * wn^2 / (s^2 + 2*zeta*wn*s + wn^2) * exp(-s*Td)

Alignment convention (documented because it moves Td by half a tick): a command di[k] is
computed at tick k and held by the driver until tick k+1 (ZOH, mean delay TICK_S/2). The
record taken at tick k carries di[k-1]. prepare() therefore places each delta at
t_record - TICK_S, so the fitted Td is measured from the instant the command was COMPUTED
and includes the ZOH half-tick (0.25 ms) plus real chopper / PIO / mechanical delay. That is
the delay the host or firmware controller must live with.

Units: rotor in encoder counts (16384/rev), field offset converted to counts
(1024 ustep = 1 electrical cycle = 327.68 counts, so counts = ustep / 3.125). The expected
DC gain K0 is therefore ~1 (the rotor follows the field).

No serial, no tkinter: importable from tests and from tune.py. numpy + scipy (+ matplotlib for
the Bode figure) only.
"""
import numpy as np
from scipy.optimize import least_squares

TICK_S = 0.0005                    # firmware control tick (2 kHz)
USTEP_PER_COUNT = 3.125
COUNTS_PER_ELEC_RAD = 327.68 / (2.0 * np.pi)     # 52.15 counts per electrical radian
MAX_ELEC_RAD = 0.6                 # above this the sin() torque law is visibly compressed
BOUNDS_LO = (0.2, 2 * np.pi * 0.5, 0.005, 0.0)
BOUNDS_HI = (3.0, 2 * np.pi * 60.0, 2.0, 0.020)


# ---------------------------------------------------------------- chirp reference
def chirp_offsets(n_ticks_or_t, amp, f0_hz, f1_hz, dur_s, dt=TICK_S):
    """The firmware's field offset (integer ustep) for tick index k / time t = k*dt.

    n_ticks_or_t: an int N -> ticks 0..N-1; or an array of times in seconds.
    f0_hz is the register value (reg*0.1), amp is clamped to 1..48 like the firmware,
    duration is clamped to [1, 12] s. Same formula as run_step() mode 6 (float64 here,
    float32 there, so a value on a .5 rounding edge can differ by 1 ustep)."""
    if np.isscalar(n_ticks_or_t):
        tsec = np.arange(int(n_ticks_or_t), dtype=np.float64) * dt
    else:
        tsec = np.asarray(n_ticks_or_t, dtype=np.float64)
    amp = float(min(max(amp, 1), 48))
    T = float(min(max(dur_s, 1.0), 12.0))
    k = float(f1_hz) / float(f0_hz)
    ln_k = np.log(k)
    taper = min(0.25, 0.2 * T)
    phase = 2 * np.pi * f0_hz * T / ln_k * (np.exp(ln_k * tsec / T) - 1.0)
    env = np.ones_like(tsec)
    a = tsec < taper
    env[a] = 0.5 * (1.0 - np.cos(np.pi * tsec[a] / taper))
    b = tsec > T - taper
    u = np.clip((T - tsec[b]) / taper, 0.0, None)
    env[b] = np.where(u <= 0.0, 0.0, 0.5 * (1.0 - np.cos(np.pi * u)))
    x = amp * env * np.sin(phase)
    return np.where(x >= 0.0, np.floor(x + 0.5), np.ceil(x - 0.5)).astype(np.int64)


# ---------------------------------------------------------------- capture -> uniform series
def prepare(cap, tick_s=TICK_S):
    """cap: dict with t_us (u32 timestamps), enc (raw 14-bit), delta (ustep).
    Returns dict(fs, t, u, y, y_rel_peak_counts, dur_s): u = field offset (counts) and y = rotor
    (counts), both mean-removed on a uniform grid."""
    t_us = np.asarray(cap["t_us"], dtype=np.int64)
    enc = np.asarray(cap["enc"], dtype=np.float64)
    delta = np.asarray(cap["delta"], dtype=np.float64)
    if len(t_us) < 8:
        raise ValueError("capture too short (%d records)" % len(t_us))
    dts = np.diff(t_us) % (1 << 32)                   # u32 wrap safe
    t = np.concatenate(([0.0], np.cumsum(dts.astype(np.float64)))) * 1e-6
    y_raw = np.unwrap(enc, period=16384.0)             # counts
    u_raw = delta / USTEP_PER_COUNT                     # counts
    ts = float(np.median(np.diff(t)))
    if ts <= 0:
        raise ValueError("non-increasing timestamps")
    fs = 1.0 / ts
    tg = np.arange(0.0, t[-1], ts)
    y = np.interp(tg, t, y_raw)
    u = np.interp(tg, t - tick_s, u_raw, left=0.0)      # field offset was commanded one tick earlier
    peak = float(np.max(np.abs(y_raw - y_raw[0])))
    return dict(fs=fs, t=tg, u=u - np.mean(u), y=y - np.mean(y), peak_excursion_counts=peak, dur_s=float(tg[-1]))


# ---------------------------------------------------------------- empirical FRF
def frf(u, y, fs, f_lo, f_hi):
    """H = FFT(y)/FFT(u) on bins inside [f_lo, f_hi]. Bins where |U| < 5 % of max|U| are rejected.
    Returns (f, H, gamma2): gamma2 is a coherence-like quality figure in 0..1 (cross-spectrum
    averaged over +-2 neighbouring bins; ~1 for a clean deterministic sweep, lower with noise)."""
    n = len(u)
    U = np.fft.rfft(u)
    Y = np.fft.rfft(y)
    f = np.fft.rfftfreq(n, 1.0 / fs)
    k = np.ones(5) / 5.0
    sxy = np.convolve(Y * np.conj(U), k, mode="same")
    sxx = np.convolve(np.abs(U) ** 2, k, mode="same")
    syy = np.convolve(np.abs(Y) ** 2, k, mode="same")
    g2 = np.abs(sxy) ** 2 / np.maximum(sxx * syy, 1e-30)
    umax = np.max(np.abs(U[(f >= f_lo) & (f <= f_hi)])) if np.any((f >= f_lo) & (f <= f_hi)) else 0.0
    sel = (f >= f_lo) & (f <= f_hi) & (np.abs(U) >= 0.05 * umax) & (umax > 0)
    return f[sel], Y[sel] / U[sel], np.clip(g2[sel], 0.0, 1.0)


def model(f, K0, wn, zeta, Td):
    w = 2 * np.pi * np.asarray(f, dtype=np.float64)
    return K0 * wn ** 2 / (wn ** 2 - w ** 2 + 2j * zeta * wn * w) * np.exp(-1j * w * Td)


def fit_plant(f, H, gamma2=None, f_band=None, dur_s=None, peak_excursion_counts=0.0):
    """Fit [K0, wn, zeta, Td] to the FRF. Residual = weighted [ln|Hm/H|, angle(Hm/H)] (both wrap-free
    and relative, so the small high-frequency tail that carries Td counts as much as the resonance).
    Multi-start over wn seeded from the FRF peak. Returns the result dict (see keys below)."""
    f = np.asarray(f, dtype=np.float64)
    H = np.asarray(H, dtype=np.complex128)
    if len(f) < 8:
        raise ValueError("FRF has only %d usable bins" % len(f))
    mag = np.abs(H)
    g2 = np.ones_like(mag) if gamma2 is None else np.asarray(gamma2, dtype=np.float64)
    wgt = np.sqrt(np.clip(g2, 0.0, 1.0)) * np.clip(np.sqrt(mag / np.max(mag)), 0.15, 1.0)

    def resid(p):
        ratio = model(f, *p) / H
        return np.concatenate((wgt * np.log(np.abs(ratio)), wgt * np.angle(ratio)))

    f_peak = f[int(np.argmax(mag))]
    k_seed = float(np.clip(np.median(mag[: max(3, len(mag) // 10)]), BOUNDS_LO[0] * 1.1, BOUNDS_HI[0] * 0.9))
    best = None
    for fm in (1.0, 0.8, 1.25, 0.6, 1.6):
        for z in (0.05, 0.2):
            for td in (0.003, 0.008):
                x0 = [k_seed, 2 * np.pi * np.clip(f_peak * fm, 0.55, 59.0), z, td]
                try:
                    r = least_squares(resid, x0, bounds=(BOUNDS_LO, BOUNDS_HI),
                                      x_scale=[1.0, 2 * np.pi * 5.0, 0.05, 0.003])
                except Exception:
                    continue
                if best is None or r.cost < best.cost:
                    best = r
    K0, wn, zeta, Td = (float(v) for v in best.x)
    Hm = model(f, K0, wn, zeta, Td)
    rms = float(np.sqrt(np.mean(np.abs(Hm - H) ** 2) / np.mean(np.abs(H) ** 2)))
    f_hz = wn / (2 * np.pi)
    exc_rad = float(peak_excursion_counts) / COUNTS_PER_ELEC_RAD
    warns = []
    if exc_rad > MAX_ELEC_RAD:
        warns.append("sine torque law nonlinear - rerun with lower --amp (peak rotor excursion %.0f counts = %.2f rad electrical > %.1f)"
                     % (peak_excursion_counts, exc_rad, MAX_ELEC_RAD))
    lo, hi = (f_band if f_band else (float(f[0]), float(f[-1])))
    if f_hz < lo * 1.1 or f_hz > hi * 0.9:
        warns.append("resonance %.2f Hz is not inside the swept band %.1f-%.1f Hz (or at an edge) - widen --f0/--f1" % (f_hz, lo, hi))
    if rms > 0.25:
        warns.append("poor fit (fit_rms_rel %.2f > 0.25): not a clean 2nd-order + delay plant, or noisy capture" % rms)
    if dur_s is not None and dur_s < 3.0 / max(lo, 1e-6):
        warns.append("capture (%.1f s) is shorter than 3 periods of the lowest swept frequency (%.2f Hz)" % (dur_s, lo))
    if K0 < 0.6 or K0 > 1.6:
        warns.append("DC gain K0 = %.2f is far from 1 (stiction / friction, or the rotor is not following the field)" % K0)
    return dict(wn_rad_s=wn, f_hz=f_hz, zeta=zeta, delay_s=Td, dc_gain=K0, fit_rms_rel=rms,
                peak_excursion_counts=float(peak_excursion_counts), max_electrical_rad=exc_rad, warnings=warns)


def refine_time_domain(u, y, fs, x0):
    """Polish [K0, wn, zeta, Td] by least squares on the TIME-DOMAIN residual y - (G*u + offset).
    The capture ends while the rotor is still ringing, which smears the FFT-ratio FRF (leakage,
    worst for low, lightly damped resonances); simulating the model on a zero-padded FFT grid
    keeps the model response causal and un-truncated, so the fit is not biased by the cut."""
    n = len(u)
    L = 1 << int(np.ceil(np.log2(3 * n)))
    f = np.fft.rfftfreq(L, 1.0 / fs)
    U = np.fft.rfft(u, L)

    def resid(p):
        ys = np.fft.irfft(model(f, *p) * U, L)[:n]
        r = y - ys
        return r - np.mean(r)

    r = least_squares(resid, x0, bounds=(BOUNDS_LO, BOUNDS_HI), x_scale=[1.0, 2 * np.pi * 5.0, 0.05, 0.003])
    rel = float(np.sqrt(np.mean(r.fun ** 2) / np.mean((y - np.mean(y)) ** 2)))
    return [float(v) for v in r.x], rel


def analyze(cap, f_lo, f_hi, tick_s=TICK_S):
    """capture -> (fit dict, f, H). f_lo/f_hi = swept band; the FRF/fit use a slightly trimmed band
    (the raised-cosine taper under-excites the edges; the 5 % |U| rule removes the rest).
    Stage 1 fits the FRF (multi-start, gives the seed); stage 2 polishes in the time domain
    (see refine_time_domain). The returned FRF (f, H) is the measurement shown in the Bode plot."""
    p = prepare(cap, tick_s)
    f, H, g2 = frf(p["u"], p["y"], p["fs"], f_lo, f_hi)
    res = fit_plant(f, H, g2, f_band=(f_lo, f_hi), dur_s=p["dur_s"], peak_excursion_counts=p["peak_excursion_counts"])
    res["frf_fit"] = dict(f_hz=res["f_hz"], zeta=res["zeta"], delay_s=res["delay_s"], dc_gain=res["dc_gain"])
    try:
        x, rel_td = refine_time_domain(p["u"], p["y"], p["fs"], [res["dc_gain"], res["wn_rad_s"], res["zeta"], res["delay_s"]])
        res.update(dc_gain=x[0], wn_rad_s=x[1], f_hz=x[1] / (2 * np.pi), zeta=x[2], delay_s=x[3])
        res["time_domain_rms_rel"] = rel_td
        Hm = model(f, *x)
        res["fit_rms_rel"] = float(np.sqrt(np.mean(np.abs(Hm - H) ** 2) / np.mean(np.abs(H) ** 2)))
        res["warnings"] = [w for w in res["warnings"] if not w.startswith(("resonance", "poor fit", "DC gain"))]
        lo, hi = f_lo, f_hi
        if res["f_hz"] < lo * 1.1 or res["f_hz"] > hi * 0.9:
            res["warnings"].append("resonance %.2f Hz is not inside the swept band %.1f-%.1f Hz (or at an edge) - widen --f0/--f1" % (res["f_hz"], lo, hi))
        if rel_td > 0.25:
            res["warnings"].append("poor fit (time-domain residual %.2f of signal rms > 0.25): not a clean 2nd-order + delay plant, or noisy capture" % rel_td)
        if x[0] < 0.6 or x[0] > 1.6:
            res["warnings"].append("DC gain K0 = %.2f is far from 1 (stiction / friction, or the rotor is not following the field)" % x[0])
    except Exception as e:  # keep the FRF fit if the polish fails
        res["warnings"].append("time-domain refinement failed (%s); FRF fit reported" % e)
    res["n_bins"] = int(len(f))
    res["gamma2_median"] = float(np.median(g2))
    return res, f, H


# ---------------------------------------------------------------- figure
def bode_plot(f, H, fit, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    Hm = model(f, fit["dc_gain"], fit["wn_rad_s"], fit["zeta"], fit["delay_s"])
    fig, ax = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    ax[0].semilogx(f, 20 * np.log10(np.abs(H)), ".", ms=3, label="measured")
    ax[0].semilogx(f, 20 * np.log10(np.abs(Hm)), "-", label="fit")
    ax[0].set_ylabel("|H| dB (rotor counts / field counts)")
    ax[0].grid(True, which="both", alpha=0.3)
    ax[0].legend()
    ax[1].semilogx(f, np.degrees(np.unwrap(np.angle(H))), ".", ms=3)
    ax[1].semilogx(f, np.degrees(np.unwrap(np.angle(Hm))), "-")
    ax[1].set_ylabel("phase deg")
    ax[1].set_xlabel("Hz")
    ax[1].grid(True, which="both", alpha=0.3)
    fig.suptitle("fit: %.2f Hz (wn %.1f rad/s)  zeta %.3f  delay %.2f ms  K0 %.2f"
                 % (fit["f_hz"], fit["wn_rad_s"], fit["zeta"], fit["delay_s"] * 1e3, fit["dc_gain"]))
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
