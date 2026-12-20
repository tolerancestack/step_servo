#!/usr/bin/env python3
"""Plain-assert tests for tune_model.py. Run: ~/miniforge3/bin/python scara/test_tune_model.py"""
import json
import math
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tune_model as M  # noqa: E402

WN, Z0 = 35.8, 0.05


def close(a, b, tol):
    assert abs(a - b) <= tol, (a, b, tol)


def test_bounds():
    close(M.p_bound(Z0, WN, 0), 28.6, 0.1)
    close(2 * Z0 * WN, 3.58, 0.01)                       # kp limit 3.6/s
    close(M.zeta_eff(Z0, WN, 70), 0.30, 0.01)
    close(M.p_bound(Z0, WN, 70), 171, 3)
    assert M.zeta_eff(Z0, WN, 190) == M.ZETA_CAP
    close(M.p_bound(Z0, WN, 190), 401, 2)
    assert M.p_bound(Z0, WN, 190) > 254
    s, ok = M.choose_shift(Z0, WN, [0, 30, 60, 90])
    assert (s, ok) == (0, True), (s, ok)
    s, ok = M.choose_shift(Z0, WN, [0, 190])
    assert (s, ok) == (1, True)
    close(M.p_bound(Z0, WN, 190, 1), 200.5, 1.0)
    assert M.p_bound(Z0, WN, 190, 1) < 254
    s, ok = M.choose_shift(Z0, 400.0, [190])
    assert s == 2 and ok is False
    for d in range(0, 255, 5):
        assert M.zeta_eff(Z0, WN, d) <= M.ZETA_CAP


def test_scale_and_load():
    close(M.scale_wn(100.0, 500, 2000), 200.0, 1e-9)
    with tempfile.TemporaryDirectory() as td:
        p = os.path.join(td, "ident_latest_id1.json")
        doc = dict(schema=1, id=1, runs={
            "500": dict(wn_rad_s=100.0, zeta=0.05, delay_s=0.004, f_hz=15.9),
            "1000": dict(wn_rad_s=141.0, zeta=0.06, delay_s=0.004, f_hz=22.4)})
        json.dump(doc, open(p, "w"))
        r = M.load_ident(p, 1, 1000)
        assert r and r["tl_fit"] == 1000 and not r["scaled"] and close(r["wn"], 141.0, 1e-9) is None
        r = M.load_ident(p, 1, 950)                       # within 10 %: nearest run, no scaling
        assert r["tl_fit"] == 1000 and not r["scaled"]
        r = M.load_ident(p, 1, 250)                       # far from both: scale from 500
        assert r["tl_fit"] == 500 and r["scaled"]
        close(r["wn"], 100.0 * math.sqrt(0.5), 1e-6)
        assert r["age_s"] >= 0
        assert M.load_ident(p, 2, 1000) is None           # id mismatch
        assert M.load_ident(os.path.join(td, "nope.json"), 1, 1000) is None
        bad = os.path.join(td, "bad.json")
        open(bad, "w").write("{not json")
        assert M.load_ident(bad, 1, 1000) is None
        doc["schema"] = 2
        json.dump(doc, open(p, "w"))
        assert M.load_ident(p, 1, 1000) is None
        json.dump(dict(schema=1, id=1, runs={}), open(p, "w"))
        assert M.load_ident(p, 1, 1000) is None
        json.dump(dict(schema=1, id=1, runs={"500": dict(wn_rad_s=-1, zeta=0.05)}), open(p, "w"))
        assert M.load_ident(p, 1, 500) is None


def test_candidates():
    for pmax in (1.5, 10, 28.6, 171, 401, 5000):
        c = M.p_candidates(pmax)
        assert c == sorted(set(c)) and c
        if pmax >= 1:
            assert max(c) <= min(pmax, 254), (pmax, c)
    assert M.p_candidates(0.3) == [1]
    c = M.p_candidates(28.6)
    assert 4 in c and 24 in c and 32 not in c and 29 not in c and 23 in c
    assert max(M.p_candidates(401)) == 254


def test_time_in_band():
    dt = 0.01
    t = [i * dt for i in range(400)]
    e = [-100 * math.exp(-x / 0.3) for x in t]            # first order, tau 0.3 s
    tb = M.time_in_band(t, e, 3)
    close(tb, 0.3 * math.log(100 / 3), 0.02)
    e2 = [-100 * math.exp(-x / 0.3) * math.cos(2 * math.pi * 3 * x) for x in t]   # damped ringing
    tb2 = M.time_in_band(t, e2, 3)
    last_out = max(i for i, v in enumerate(e2) if abs(v) > 3)
    close(tb2, t[last_out + 1], 1e-9)
    # touches the band and leaves again: must not count the early touch
    e3 = [0.0] * 50 + [50.0] * 20 + [1.0] * 330
    close(M.time_in_band(t, e3, 3), t[70], 1e-9)
    assert M.time_in_band(t, [10.0] * 400, 3) != M.time_in_band(t, [10.0] * 400, 3)    # NaN, never settles
    e4 = [10.0] * 380 + [0.0] * 20                       # enters only in the last 0.2 s (< min_stay)
    assert math.isnan(M.time_in_band(t, e4, 3))
    assert M.time_in_band(t, [0.0] * 400, 3) == 0.0
    assert math.isnan(M.time_in_band([], [], 3))


def test_band_fraction():
    assert M.band_fraction([0, 1, 2, 3], [0, 1, 5, 9], 3) == 0.5
    assert M.band_fraction([0, 1], [0, 0], 3) == 1.0
    assert math.isnan(M.band_fraction([], [], 3))


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            print("ok", name)
    print("all tune_model tests passed")
