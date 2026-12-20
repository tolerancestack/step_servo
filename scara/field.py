#!/usr/bin/env python3
"""field.py — top-down rendering + reachable-field analysis for the Push-T SCARA.

  python field.py extents_log.csv [more.csv ...]     # writes <first>_field.png, prints rectangles

View convention (matches the overhead camera): +x points UP the image (the
calibration "straight out" direction), +y (CCW seen from above) points LEFT.

Rectangles reported (axis-aligned to the arm's x/y frame):
  swept  - largest rectangle inside the area the pin actually swept (filled)
  elbow+ - largest rectangle reachable with the elbow bent the + way, inside the
           swept area and the observed joint ranges   <- teleop holds one elbow side
  elbow- - same with the elbow bent the - way
"""
from __future__ import annotations

import csv
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

from kinematics import ScaraGeometry, fk

HERE = Path(__file__).resolve().parent
RES = 2.0                       # analysis grid, mm
XLIM, YLIM = (-60.0, 360.0), (-360.0, 360.0)


def load_cal():
    d = json.loads((HERE / "scara_calibration.json").read_text())
    return d["sign"], ScaraGeometry(**d["geometry"])


# ------------------------------------------------------------------ drawing
class View:
    def __init__(self, S: float = 1.15, W: int = 880, H: int = 560):
        self.S, self.W, self.H = S, W, H
        self.ox, self.oy = W // 2, H - 60          # shoulder axis on screen

    def px(self, x: float, y: float) -> tuple[int, int]:
        return int(round(self.ox - y * self.S)), int(round(self.oy - x * self.S))

    def world(self):
        """world (x, y) of every pixel centre."""
        cols, rows = np.meshgrid(np.arange(self.W), np.arange(self.H))
        return (self.oy - rows) / self.S, (self.ox - cols) / self.S


def background(v: View, g: ScaraGeometry) -> np.ndarray:
    img = np.full((v.H, v.W, 3), 28, np.uint8)
    for d in range(-350, 351, 50):                       # 50 mm grid
        c = (48, 48, 48) if d else (80, 80, 80)
        cv2.line(img, v.px(XLIM[0], d), v.px(XLIM[1], d), c, 1)
        if XLIM[0] <= d <= XLIM[1]:
            cv2.line(img, v.px(d, YLIM[0]), v.px(d, YLIM[1]), c, 1)
    for r in (g.r_min, g.r_max):
        cv2.circle(img, v.px(0, 0), int(r * v.S), (70, 70, 110), 1)
    cv2.putText(img, "+x (up field)", (v.ox + 6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (150, 150, 150), 1)
    cv2.putText(img, "+y", (8, v.oy - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (150, 150, 150), 1)
    cv2.putText(img, "50 mm grid", (v.W - 95, v.H - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (120, 120, 120), 1)
    cv2.circle(img, v.px(0, 0), 7, (200, 200, 200), 2)
    return img


def draw_arm(img, v: View, g: ScaraGeometry, q1: float, q2: float):
    e = (g.l1 * math.cos(q1), g.l1 * math.sin(q1))
    p = fk(g, q1, q2)
    cv2.line(img, v.px(0, 0), v.px(*e), (255, 160, 60), 6)          # upper arm (blue)
    cv2.line(img, v.px(*e), v.px(*p), (80, 220, 80), 5)             # forearm (green)
    cv2.circle(img, v.px(*e), 6, (230, 230, 230), -1)
    cv2.circle(img, v.px(*p), 7, (60, 60, 255), -1)                 # pin (red)
    return p


# ------------------------------------------------------------------ analysis
def grid():
    xs = np.arange(XLIM[0], XLIM[1] + RES / 2, RES)
    ys = np.arange(YLIM[0], YLIM[1] + RES / 2, RES)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    return xs, ys, X, Y


def branch_mask(g, X, Y, side, q1lim, q2lim):
    c2 = (X * X + Y * Y - g.l1 ** 2 - g.l2 ** 2) / (2 * g.l1 * g.l2)
    ok = np.abs(c2) <= 1.0
    q2 = side * np.arccos(np.clip(c2, -1, 1))
    q1 = np.arctan2(Y, X) - np.arctan2(g.l2 * np.sin(q2), g.l1 + g.l2 * np.cos(q2))
    q1 = np.arctan2(np.sin(q1), np.cos(q1))
    return ok & (q1 >= q1lim[0]) & (q1 <= q1lim[1]) & (q2 >= q2lim[0]) & (q2 <= q2lim[1])


def trace_mask(pts, xs, ys, line_mm=6.0, close_mm=30.0):
    """Area the pin swept: draw the path thick, close small gaps, fill enclosed holes."""
    m = np.zeros((len(xs), len(ys)), np.uint8)
    ij = np.stack([(pts[:, 1] - ys[0]) / RES, (pts[:, 0] - xs[0]) / RES], axis=1)  # (col=j, row=i)
    seg = [ij[0]]
    for a, b in zip(ij[:-1], ij[1:]):
        if np.hypot(*(b - a)) * RES > 25:            # a gap (missed samples): don't bridge it
            if len(seg) > 1:
                cv2.polylines(m, [np.round(np.array(seg)).astype(np.int32)], False, 1, max(1, int(line_mm / RES)))
            seg = []
        seg.append(b)
    if len(seg) > 1:
        cv2.polylines(m, [np.round(np.array(seg)).astype(np.int32)], False, 1, max(1, int(line_mm / RES)))
    k = int(2 * close_mm / RES) | 1
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
    ff = m.copy()
    cv2.floodFill(ff, np.zeros((m.shape[0] + 2, m.shape[1] + 2), np.uint8), (0, 0), 2)
    m[ff == 0] = 1                                   # enclosed holes -> swept
    return m.astype(bool)


def max_rect(mask):
    """Largest axis-aligned all-True rectangle. Returns (area_cells, i0, i1, j0, j1)."""
    rows, cols = mask.shape
    h = np.zeros(cols, int)
    best = (0, 0, -1, 0, -1)
    for i in range(rows):
        h = np.where(mask[i], h + 1, 0)
        st: list[tuple[int, int]] = []
        for j in range(cols + 1):
            cur = int(h[j]) if j < cols else 0
            start = j
            while st and st[-1][1] >= cur:
                s, hh = st.pop()
                if hh * (j - s) > best[0]:
                    best = (hh * (j - s), i - hh + 1, i, s, j - 1)
                start = s
            st.append((start, cur))
    return best


def rect_mm(r, xs, ys):
    _, i0, i1, j0, j1 = r
    return xs[i0], xs[i1], ys[j0], ys[j1]


def analyse(csv_paths, margin_deg: float = 0.0, use_trace: bool = True):
    sign, g = load_cal()
    rows = []
    for p in csv_paths:
        rows += list(csv.DictReader(open(p)))
    pts = np.array([[float(r["x"]), float(r["y"])] for r in rows])
    q1 = np.radians([float(r["q1_deg"]) for r in rows])
    q2 = np.radians([float(r["q2_deg"]) for r in rows])
    m = math.radians(margin_deg)
    q1lim = (q1.min() + m, q1.max() - m)
    xs, ys, X, Y = grid()
    # use_trace=False: the trace only sets the joint ranges; the field is everything
    # reachable inside them (right when the pin traced the extents, not the area)
    swept = trace_mask(pts, xs, ys) if use_trace else np.ones(X.shape, bool)
    res = {"q1lim": q1lim, "q2obs": (q2.min(), q2.max()), "pts": pts, "xs": xs, "ys": ys,
           "masks": {}, "rects": {}}
    any_reach = np.zeros_like(swept)
    for name, side in (("elbow+", 1), ("elbow-", -1)):
        # this side's elbow range: from the observed samples bent that way
        q2s = q2[q2 * side > 0]
        if len(q2s) < 10:
            continue
        q2lim = (q2s.min() + m, q2s.max() - m) if side > 0 else (q2s.min() + m, q2s.max() - m)
        bm = branch_mask(g, X, Y, side, q1lim, (min(q2lim), max(q2lim)) if side > 0 else (min(q2lim), max(q2lim)))
        any_reach |= bm
        res["masks"][name] = bm & swept
        res["rects"][name] = max_rect(res["masks"][name])
    res["masks"]["swept"] = swept & any_reach
    res["rects"]["swept"] = max_rect(res["masks"]["swept"])
    return g, res


COLORS = {"swept": (255, 255, 255), "elbow+": (255, 170, 60), "elbow-": (90, 220, 90)}


def render(g, res, out_png):
    v = View()
    img = background(v, g)
    wx, wy = v.world()
    xs, ys = res["xs"], res["ys"]
    ii = np.round((wx - xs[0]) / RES).astype(int)
    jj = np.round((wy - ys[0]) / RES).astype(int)
    inside = (ii >= 0) & (ii < len(xs)) & (jj >= 0) & (jj < len(ys))
    ii, jj = np.clip(ii, 0, len(xs) - 1), np.clip(jj, 0, len(ys) - 1)
    tint = {"swept": (60, 60, 60), "elbow+": (90, 50, 20), "elbow-": (30, 70, 30)}
    for name in ("swept", "elbow+", "elbow-"):
        if name in res["masks"]:
            sel = inside & res["masks"][name][ii, jj]
            img[sel] = np.clip(img[sel].astype(int) + tint[name], 0, 255).astype(np.uint8)
    pts = res["pts"]
    pp = np.array([v.px(x, y) for x, y in pts], np.int32)
    cv2.polylines(img, [pp], False, (0, 220, 255), 1)
    y_text = 22
    for name, r in res["rects"].items():
        if r[0] == 0:
            continue
        x0, x1, y0, y1 = rect_mm(r, xs, ys)
        cv2.rectangle(img, v.px(x1, y1), v.px(x0, y0), COLORS[name], 2)
        txt = (f"{name}: {x1 - x0:.0f} x {y1 - y0:.0f} mm  (x {x0:.0f}..{x1:.0f}, y {y0:.0f}..{y1:.0f}, "
               f"centre {0.5 * (x0 + x1):.0f},{0.5 * (y0 + y1):.0f})")
        cv2.putText(img, txt, (10, y_text), cv2.FONT_HERSHEY_SIMPLEX, 0.45, COLORS[name], 1)
        y_text += 18
    cv2.imwrite(str(out_png), img)
    return img


def summary(res):
    xs, ys = res["xs"], res["ys"]
    lines = [f"shoulder observed {math.degrees(res['q1lim'][0]):+.0f}..{math.degrees(res['q1lim'][1]):+.0f} deg, "
             f"elbow observed {math.degrees(res['q2obs'][0]):+.0f}..{math.degrees(res['q2obs'][1]):+.0f} deg"]
    for name, r in res["rects"].items():
        if r[0] == 0:
            lines.append(f"{name}: none")
            continue
        x0, x1, y0, y1 = rect_mm(r, xs, ys)
        lines.append(f"{name:7s} {x1 - x0:4.0f} x {y1 - y0:4.0f} mm   x {x0:4.0f}..{x1:4.0f}   y {y0:4.0f}..{y1:4.0f}   "
                     f"centre ({0.5 * (x0 + x1):.0f}, {0.5 * (y0 + y1):.0f})")
    return "\n".join(lines)


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="*", default=[str(HERE / "extents_log.csv")])
    ap.add_argument("--limits", action="store_true",
                    help="field = everything reachable within the observed joint ranges "
                         "(use when you traced the extents, not the whole area)")
    ap.add_argument("--margin", type=float, default=0.0, help="degrees inside the observed joint ranges")
    a = ap.parse_args()
    paths = a.csv
    g, res = analyse(paths, a.margin, use_trace=not a.limits)
    out = Path(paths[0]).with_name(Path(paths[0]).stem + ("_limits" if a.limits else "") + "_field.png")
    render(g, res, out)
    print(summary(res))
    print("wrote", out)
