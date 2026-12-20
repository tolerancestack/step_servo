#!/usr/bin/env python3
"""plot_path.py — plot a teleop_bare.py --log CSV: commanded path vs measured pin (FK of encoders).
  python plot_path.py /tmp/circle.csv [out.png]
Prints tracking error stats (raw, and after removing the best constant time delay).
"""
import csv
import json
import math
import sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from kinematics import ScaraGeometry, counts_to_angle, fk

HERE = Path(__file__).resolve().parent
cal = json.loads((HERE / "scara_calibration.json").read_text())
g = ScaraGeometry(l1=cal["geometry"]["l1"], l2=cal["geometry"]["l2"])
sg = cal["sign"]

rows = [r for r in csv.DictReader(open(sys.argv[1]))]
t = np.array([float(r["t"]) for r in rows])
tx = np.array([float(r["tx"]) for r in rows])
ty = np.array([float(r["ty"]) for r in rows])
m = [r for r in rows if r["pos_sh"] not in ("", "None") and r["pos_el"] not in ("", "None")]
mt = np.array([float(r["t"]) for r in m])
mx, my = [], []
for r in m:
    x, y = fk(g, counts_to_angle(int(r["pos_sh"]), sg["shoulder"]),
              counts_to_angle(int(r["pos_el"]), sg["elbow"]))
    mx.append(x); my.append(y)
mx, my = np.array(mx), np.array(my)


def err_at(delay):
    ix = np.interp(mt - delay, t, tx); iy = np.interp(mt - delay, t, ty)
    return np.hypot(mx - ix, my - iy)


sel = mt > (mt[0] + 5.0)          # skip the approach
e0 = err_at(0.0)[sel]
delays = np.arange(0, 0.4, 0.002)
best = min(delays, key=lambda d: np.median(err_at(d)[sel]))
eb = err_at(best)[sel]
print(f"samples {sel.sum()}  raw err median {np.median(e0):.1f} p95 {np.percentile(e0, 95):.1f} max {e0.max():.1f} mm")
print(f"best delay {best * 1000:.0f} ms -> err median {np.median(eb):.1f} p95 {np.percentile(eb, 95):.1f} max {eb.max():.1f} mm")

out = sys.argv[2] if len(sys.argv) > 2 else str(Path(sys.argv[1]).with_suffix(".png"))
fig, ax = plt.subplots(1, 2, figsize=(12, 5.5))
# camera view: +x up, +y left
ax[0].plot(-ty, tx, "k-", lw=1, label="commanded")
ax[0].plot(-my[sel], mx[sel], "r.-", ms=3, lw=0.6, label="measured (FK)")
ax[0].set_aspect("equal"); ax[0].set_xlabel("-y mm (left <-)"); ax[0].set_ylabel("x mm")
ax[0].legend(); ax[0].set_title("pin path (camera view)")
ax[1].plot(mt[sel], e0, label="raw")
ax[1].plot(mt[sel], eb, label=f"after {best * 1000:.0f} ms shift")
ax[1].set_xlabel("t s"); ax[1].set_ylabel("error mm"); ax[1].legend(); ax[1].set_title("tracking error")
fig.tight_layout(); fig.savefig(out, dpi=110)
print("plot:", out)
