#!/usr/bin/env python3
"""analyze_runs.py — score Push-T policy runs from their videos (run_policy.py .avi + .csv).

  python analyze_runs.py media/policy_runs/2026-12-03

The camera is fixed, so the blue target outline is in the same place in every frame.
Target mask = pixels that look blue in enough frames across ALL runs (the union recovers
parts the T covers at any one moment). T mask = very dark pixels. Per frame:
  coverage = |T ∩ target| / |target|
  iou      = |T ∩ target| / (2|target| − |T ∩ target|)   (assumes T area = target area)
Also uses the control log (every --video-every rows per video frame) to report pusher
speed when the T is nearly placed vs not.
"""
import csv
import glob
import os
import sys
import cv2
import numpy as np

W, H = 640, 360
TOP = 60                     # overlay text rows, ignored
EVERY = 3                    # run_policy.py --video-every default


def frames(path):
    c = cv2.VideoCapture(path)
    while True:
        ok, f = c.read()
        if not ok:
            return
        if f.shape[1] != W:
            f = cv2.resize(f, (W, H), interpolation=cv2.INTER_AREA)
        yield f


def blue(hsv):
    return cv2.inRange(hsv, (95, 110, 60), (130, 255, 255)) > 0


def dark(hsv):
    return cv2.inRange(hsv, (0, 0, 0), (180, 255, 55)) > 0


def main(d):
    vids = sorted(glob.glob(os.path.join(d, "scara_policy_*.avi")))
    # pass 1: target mask
    cnt, n = np.zeros((H, W), np.int32), 0
    for v in vids:
        for f in frames(v):
            cnt += blue(cv2.cvtColor(f, cv2.COLOR_BGR2HSV)); n += 1
    tgt = (cnt > 0.03 * n).astype(np.uint8)
    tgt[:TOP] = 0
    tgt = cv2.morphologyEx(tgt, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    k, lab, st, _ = cv2.connectedComponentsWithStats(tgt)
    tgt = (lab == 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))) if k > 1 else tgt.astype(bool)
    A = int(tgt.sum())
    cv2.imwrite(os.path.join(d, "target_mask.png"), tgt.astype(np.uint8) * 255)
    print(f"target mask: {A} px from {n} frames\n")
    print(f"{'run':8s} {'note':38s} {'start':>5s} {'max':>5s} {'final':>5s} {'t>=.8':>6s} {'t>=.9':>6s} "
          f"{'%time>=.9':>9s} {'v near':>7s} {'v far':>6s}")
    rows_out = []
    for v in vids:
        run = os.path.basename(v)[len("scara_policy_20261203_"):-4]
        note_p = v[:-4] + ".txt"
        note = open(note_p).read().strip() if os.path.exists(note_p) else ""
        cov = []
        for f in frames(v):
            g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)[TOP:]
            if cv2.Laplacian(g, cv2.CV_64F).var() < 40:    # camera blocked/blurred: no reading
                cov.append(np.nan); continue
            hsv = cv2.cvtColor(f, cv2.COLOR_BGR2HSV)
            cov.append((dark(hsv) & tgt).sum() / A)
        cov = np.array(cov)
        last = np.nonzero(~np.isnan(cov))[0][-1]
        cov = np.where(np.isnan(cov), np.interp(np.arange(len(cov)), np.nonzero(~np.isnan(cov))[0],
                                                cov[~np.isnan(cov)]), cov)[:last + 1]
        iou = cov * A / (2 * A - cov * A)
        log = list(csv.DictReader(open(v[:-4] + ".csv")))
        t = np.array([float(r["t"]) for r in log]); xy = np.array([[float(r["x"]), float(r["y"])] for r in log])
        sp = np.r_[0, np.hypot(*np.diff(xy, axis=0).T) / np.maximum(np.diff(t), 1e-3)]
        idx = np.arange(len(cov)) * EVERY + EVERY - 1
        ok = idx < len(log)
        tv, vv, cv_ = t[idx[ok]], sp[idx[ok]], cov[ok]
        def first(th):
            w = np.nonzero(cv_ >= th)[0]
            return f"{tv[w[0]]:5.0f}s" if len(w) else "    -"
        near, far = vv[cv_ >= 0.85], vv[cv_ < 0.6]
        print(f"{run:8s} {note[:38]:38s} {cv_[:5].mean():5.2f} {cv_.max():5.2f} {cv_[-5:].mean():5.2f} "
              f"{first(.8):>6s} {first(.9):>6s} {100*(cv_>=.9).mean():8.0f}% "
              f"{np.median(near) if len(near) else float('nan'):6.1f} {np.median(far) if len(far) else float('nan'):6.1f}")
        rows_out.append((run, note, tv, cv_, iou[ok]))
    print("\ncoverage = fraction of the blue target covered by the T; v = median pusher speed mm/s "
          "when coverage >= 0.85 (near) / < 0.6 (far)")
    try:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(11, 5))
        for run, note, tv, c, _ in rows_out:
            ax.plot(tv, c, label=f"{run} {note[:30]}", lw=1.4)
        ax.axhline(0.9, color="k", ls=":", lw=0.8)
        ax.set_xlabel("run time (s)"); ax.set_ylabel("target coverage"); ax.set_ylim(0, 1)
        ax.legend(fontsize=7, ncol=2); ax.grid(alpha=0.3)
        fig.tight_layout(); fig.savefig(os.path.join(d, "coverage.png"), dpi=110)
        print("plot:", os.path.join(d, "coverage.png"))
    except ImportError:
        pass


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else ".")
