"""tune_model.py — pure logic behind scara/tune.py (no tkinter, no serial, so it can be unit tested).

Stability bound (research report sections 4.2/4.3/5.5) [INFERRED model, ident-fitted plant]:
  plant   theta'' + 2*zeta0*wn*theta' + wn^2*theta = wn^2 * (field angle)         (from ident.py)
  P gain  kp = KP_SCALE * 2**shift * P  [1/s],  damper  kdamp = DAMP_SCALE * Damp  [s]
  The damper adds damping:  zeta_eff = zeta0 + kdamp*wn/2   (capped at ZETA_CAP: beyond ~0.7 the
  estimator delay, not the plant, limits the damper, so more gain only pumps).
  The position loop's stability limit is kp_max = 2*zeta_eff*wn; autotune stays at MARGIN (0.5,
  gain margin 2) of it:  P_max = MARGIN * 2*zeta_eff*wn / (KP_SCALE * 2**shift).
"""
import json
import math
import os
import time

KP_SCALE = 0.0625       # kp per P register unit at shift 0  [1/s]  (firmware MOTION_KP_SCALE)
DAMP_SCALE = 0.0002     # kdamp per Damp register unit [s]
ZETA_CAP = 0.7
MARGIN = 0.5
P_REG_MAX = 254
LEGACY_P = (4, 8, 12, 16, 24, 32, 48)
TL_SCALE_TOL = 0.10     # scale the fitted wn when the Torque box differs by more than this


def kp_per_unit(shift):
    return KP_SCALE * (2 ** int(shift))


def zeta_eff(zeta0, wn, damp_reg):
    kdamp = DAMP_SCALE * max(0, damp_reg)
    return min(ZETA_CAP, zeta0 + kdamp * wn / 2.0)


def p_bound(zeta0, wn, damp_reg, shift=0):
    """Largest P (register units, float) the identified plant tolerates at this Damp / KpRange."""
    return MARGIN * 2.0 * zeta_eff(zeta0, wn, damp_reg) * wn / kp_per_unit(shift)


def choose_shift(zeta0, wn, damp_regs):
    """Smallest KP_Range shift (0..2) whose largest bound over damp_regs fits in P <= 254.
    Returns (shift, ok); ok False means even shift 2 cannot reach the bound (warning flag)."""
    for s in (0, 1, 2):
        if max(p_bound(zeta0, wn, d, s) for d in damp_regs) <= P_REG_MAX:
            return s, True
    return 2, False


def scale_wn(wn, tl_fit, tl_now):
    """Torque gain K is proportional to current, wn^2 ~ K  =>  wn ~ sqrt(TL) (report 4.1)."""
    return wn * math.sqrt(float(tl_now) / float(tl_fit))


def load_ident(path, sid, tl):
    """Read ident_latest_id<ID>.json. Returns dict(wn, zeta0, delay_s, tl_fit, scaled, age_s, source)
    for the run nearest `tl`, or None when missing / invalid / wrong schema / wrong id. Never raises."""
    try:
        with open(path) as f:
            d = json.load(f)
        if d.get("schema") != 1 or d.get("id") != sid:
            return None
        best = None
        for k, r in d["runs"].items():
            k_tl = int(k)
            if best is None or abs(k_tl - tl) < abs(best[0] - tl):
                best = (k_tl, r)
        if best is None:
            return None
        tl_fit, r = best
        wn, zeta0 = float(r["wn_rad_s"]), float(r["zeta"])
        if not (wn > 0 and zeta0 > 0 and math.isfinite(wn) and math.isfinite(zeta0)):
            return None
        scaled = tl > 0 and tl_fit > 0 and abs(tl - tl_fit) > TL_SCALE_TOL * tl_fit
        if scaled:
            wn = scale_wn(wn, tl_fit, tl)
        return dict(wn=wn, zeta0=zeta0, delay_s=float(r.get("delay_s", 0.0)), tl_fit=tl_fit, scaled=bool(scaled),
                    age_s=max(0.0, time.time() - os.path.getmtime(path)), source=path)
    except Exception:
        return None


def p_candidates(pmax, legacy=LEGACY_P):
    """Sorted unique P values: the legacy list up to pmax plus a geometric fill, never above pmax or 254
    (the register minimum is 1, so a bound below 1 still returns [1])."""
    cap = min(float(pmax), P_REG_MAX)
    vals = {int(p) for p in legacy if p <= cap}
    for f in (0.15, 0.25, 0.4, 0.6, 0.8, 1.0):
        v = int(round(cap * f))
        if 2 <= v <= cap:
            vals.add(v)
    return sorted(vals) if vals else [1]


def time_in_band(t, e, tol, min_stay=0.25):
    """Time (s, relative to t[0]) after which |e| <= tol for every remaining sample and the remaining
    span is >= min_stay. NaN when never (or when it only enters in the last min_stay)."""
    n = len(t)
    if n == 0:
        return float("nan")
    out = [i for i in range(n) if abs(e[i]) > tol]
    if not out:
        return 0.0
    i = out[-1] + 1
    if i >= n or t[-1] - t[i] < min_stay:
        return float("nan")
    return float(t[i] - t[0])


def band_fraction(t, e, tol):
    """Fraction of samples with |e| <= tol."""
    if len(e) == 0:
        return float("nan")
    return sum(1 for v in e if abs(v) <= tol) / float(len(e))
