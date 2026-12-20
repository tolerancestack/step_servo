#!/usr/bin/env python3
"""analyze_dataset.py — what is in the Push-T demonstrations? (run in the lerobot12 env)

  python analyze_dataset.py [dataset_root] [--exclude-file dataset_excludes.json]

Per episode, from the video (target = pixels blue in >=3 % of frames, T = very dark pixels,
same rules as analyze_runs.py) and the recorded pusher state:
  start: T coverage of the target, T-centroid to target-centroid distance (px), still lead-in (s)
  end:   final coverage, time from first reaching coverage >= 0.9 to the end ("finish tail"),
         pusher speed in that tail, trailing still time (speed < 5 mm/s)
"""
import glob
import json
import os
import sys
import av
import cv2
import numpy as np
import pandas as pd

ROOT = os.path.expanduser("~/.cache/huggingface/lerobot/btpphillip/pusht-scara-150")
TOP = 0
STILL = 5.0       # mm/s
args = [a for a in sys.argv[1:] if not a.startswith("--")]
root = args[0] if args else ROOT
excl_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "dataset_excludes.json")
if "--exclude-file" in sys.argv:
    excl_path = sys.argv[sys.argv.index("--exclude-file") + 1]
excl = set()
if os.path.exists(excl_path):
    j = json.load(open(excl_path))
    v = j.get("btpphillip/pusht-scara-150", j) if isinstance(j, dict) else j
    excl = set(v.get("exclude_episodes", []) if isinstance(v, dict) else v)

ep = pd.concat([pd.read_parquet(f) for f in sorted(glob.glob(root + "/meta/episodes/*/*.parquet"))]).sort_values("episode_index")
data = pd.concat([pd.read_parquet(f) for f in sorted(glob.glob(root + "/data/*/*.parquet"))]).sort_values("index")
fps = json.load(open(root + "/meta/info.json"))["fps"]
vk = "videos/observation.images.camera/"


def blue(hsv):
    return cv2.inRange(hsv, (95, 110, 60), (130, 255, 255)) > 0


def dark(hsv):
    return cv2.inRange(hsv, (0, 0, 0), (180, 255, 55)) > 0


# decode every frame once, keep a small per-frame record + a running blue count
per_file = {}
cnt, nfr = None, 0
for (ci, fi), grp in ep.groupby([vk + "chunk_index", vk + "file_index"]):
    path = f"{root}/videos/observation.images.camera/chunk-{ci:03d}/file-{fi:03d}.mp4"
    c = av.open(path)
    s = c.streams.video[0]
    ts, darks, blues = [], [], []
    for fr in c.decode(s):
        img = fr.to_ndarray(format="bgr24")
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        b = blue(hsv)
        cnt = b.astype(np.int32) if cnt is None else cnt + b
        nfr += 1
        ts.append(float(fr.time)); darks.append(np.packbits(dark(hsv)))
        fcnt = b.astype(np.int32) if len(ts) == 1 else fcnt + b
    c.close()
    per_file[(ci, fi)] = (np.array(ts), darks, fcnt, len(ts))
    print(f"decoded {path[-30:]}: {len(ts)} frames", file=sys.stderr)

H, W = cnt.shape


def target_mask(c, n):
    m = (c > 0.03 * n).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    k, lab, st, cen = cv2.connectedComponentsWithStats(m)
    big = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    return lab == big, cen[big]


# one target mask per video file: the camera can be bumped between recording sessions
masks = {}
for key, (_, _, fcnt, fn) in per_file.items():
    masks[key] = target_mask(fcnt, fn)
    m, c = masks[key]
    print(f"video file {key[1]}: target {int(m.sum())} px at ({c[0]:.0f},{c[1]:.0f})")
print()

rows = []
for _, e in ep.iterrows():
    i = int(e.episode_index)
    key = (int(e[vk + "chunk_index"]), int(e[vk + "file_index"]))
    ts, darks, _, _ = per_file[key]
    tgt, tc = masks[key]
    A = int(tgt.sum())
    sel = np.nonzero((ts >= e[vk + "from_timestamp"] - 1e-3) & (ts < e[vk + "to_timestamp"] - 1e-3))[0]
    cov, dist = [], []
    for j in sel:
        d = np.unpackbits(darks[j])[:H * W].reshape(H, W).astype(bool)
        cov.append((d & tgt).sum() / A)
        d8 = cv2.morphologyEx(d.astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        kk, ll, ss, cc = cv2.connectedComponentsWithStats(d8)
        if kk > 1:
            b = 1 + int(np.argmax(ss[1:, cv2.CC_STAT_AREA]))
            dist.append(float(np.hypot(*(cc[b] - tc))))
        else:
            dist.append(np.nan)
    cov, dist = np.array(cov), np.array(dist)
    d = data[data.episode_index == i]
    xy = np.stack(d["observation.state"].values)
    act = np.stack(d["action"].values)
    t = d.timestamp.values
    sp = np.r_[0, np.hypot(*np.diff(xy, axis=0).T) * fps]
    moving = np.nonzero(sp > 10)[0]
    lead = t[moving[0]] - t[0] if len(moving) else np.nan
    still_tail = 0.0
    for v in sp[::-1]:
        if v >= STILL:
            break
        still_tail += 1 / fps
    hit = np.nonzero(cov >= 0.9)[0]
    tail = (len(cov) - hit[0]) / fps if len(hit) else np.nan
    tail_sp = np.median(sp[hit[0]:]) if len(hit) else np.nan
    # pusher step size (action jump) near the goal vs far
    ajump = np.r_[0, np.hypot(*np.diff(act, axis=0).T)]
    rows.append(dict(ep=i, vfile=key[1], excl=i in excl, dur=len(t) / fps, cov0=cov[:3].mean(), dist0=np.nanmean(dist[:3]),
                     covend=cov[-3:].mean(), lead=lead, fin_tail=tail, fin_sp=tail_sp, still_end=still_tail,
                     sp_med=np.median(sp), near_sp=np.median(sp[cov >= 0.8]) if (cov >= 0.8).any() else np.nan,
                     near_frac=(cov >= 0.8).mean(),
                     x0=xy[0, 0], y0=xy[0, 1]))
r = pd.DataFrame(rows)
g = r[~r.excl]
pd.set_option("display.width", 200)
print(r.round(2).to_string(index=False))
print(f"\n=== {len(g)} episodes used for training ===")
print(f"duration           median {g.dur.median():.1f} s (range {g.dur.min():.0f}-{g.dur.max():.0f})")
print(f"start coverage     median {g.cov0.median():.2f};  T->target distance at start median {g.dist0.median():.0f} px "
      f"(quartiles {g.dist0.quantile(.25):.0f}/{g.dist0.quantile(.75):.0f}, max {g.dist0.max():.0f})")
print(f"still lead-in      median {g.lead.median():.1f} s (max {g.lead.max():.1f})")
print(f"final coverage     median {g.covend.median():.2f}; episodes ending >= 0.9: {(g.covend >= .9).sum()}/{len(g)}")
print(f"finish tail (from first cov>=0.9 to stop) median {g.fin_tail.median():.1f} s, max {g.fin_tail.max():.1f} s; "
      f"pusher speed in tail median {g.fin_sp.median():.1f} mm/s")
print(f"still at the end   median {g.still_end.median():.1f} s (max {g.still_end.max():.1f})")
print(f"fraction of all frames with cov >= 0.8: {np.average(g.near_frac, weights=g.dur):.0%}; "
      f"pusher speed there median {g.near_sp.median():.1f} mm/s vs whole-episode {g.sp_med.median():.1f} mm/s")
r.to_csv("/tmp/dataset_episode_stats.csv", index=False)
print("per-episode table: /tmp/dataset_episode_stats.csv")
