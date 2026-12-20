"""Linear-actuator show: runs a motion sequence AND draws a live visualization (rail + carriage, scrolling
goal/actual plot, readouts, wall clock for syncing with phone video). The visualization is also recorded to
an MJPG .avi in real time (--out), so it can be overlaid on the camera footage.

  python linear_show.py PORT [--out /tmp/linear_show.avi] [--mm-per-rev 40] [--phases intro sweep points wave hold]

Needs a node configured with set_stroke.py (Gear_Ratio + soft limits). Ctrl-C / closing the window = torque off.
"""
import argparse, math, sys, threading, time
import numpy as np, cv2
from sts_cli import Bus

ap = argparse.ArgumentParser()
ap.add_argument("port"); ap.add_argument("--id", type=int, default=1)
ap.add_argument("--out", default="/tmp/linear_show.avi")
ap.add_argument("--mm-per-rev", type=float, default=40.0)
ap.add_argument("--tl", type=int, default=1000)
ap.add_argument("--phases", nargs="+", default=["intro", "sweep", "points", "wave", "hold"])
ap.add_argument("--hold-s", type=float, default=12.0)
ap.add_argument("--fps", type=float, default=30.0)
a = ap.parse_args()
b = Bus(a.port, 1_000_000); I = a.id; lock = threading.Lock()
LO, HI = b.u16(I, 9), b.u16(I, 11); RATIO = b.u16(I, 37) / 100
MM = a.mm_per_rev * RATIO / 4096; MID = (LO + HI) // 2; M = 60
HALF = (HI - LO) / 2 * MM

S = {"t": [], "pos": [], "goal": [], "phase": "starting", "done": False, "err": None, "note": ""}


def rd(addr, n=2):
    with lock:
        return b.u16(I, addr) if n == 2 else b.read(I, addr, 1)[0]


def wr16(addr, v):
    with lock:
        b.w16(I, addr, v)


def wr8(addr, v):
    with lock:
        b.write(I, addr, [v])


goal_now = [MID]


def set_goal(c):
    c = int(max(LO + M, min(HI - M, c))); goal_now[0] = c; wr16(42, c)


def profile(speed, accel):
    wr16(46, speed); wr8(41, accel)


class Abort(Exception):
    pass


def sample():
    p = rd(56)
    with lock:
        S["t"].append(time.time()); S["pos"].append((p - MID) * MM); S["goal"].append((goal_now[0] - MID) * MM)
    if rd(40, 1) == 0:
        raise Abort(f"firmware dropped torque at {(p - MID) * MM:+.1f} mm")
    return p


def wait_until(tgt, timeout=8.0, tol=3):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if abs(sample() - tgt) <= tol:
            return
        if S["done"]:
            raise Abort("window closed")
        time.sleep(0.01)
    raise Abort(f"move to {tgt} timed out")


def dwell(s):
    t0 = time.time()
    while time.time() - t0 < s:
        sample(); time.sleep(0.01)
        if S["done"]:
            raise Abort("window closed")


def mmc(x):                                  # mm from mid -> counts
    return int(MID + x / MM)


def motion():
    try:
        wr16(48, a.tl); set_goal(rd(56)); profile(400, 20); wr8(73, 0)   # discrete moves: firmware trapezoid planner
        wr8(40, 1); time.sleep(0.6)
        S["phase"] = "ready"; set_goal(MID); wait_until(MID, 10); dwell(1.0)
        R = HALF - M * MM
        if "intro" in a.phases:
            S["phase"] = "small steps"; profile(1200, 40)
            for x in (5, 0, -5, 0, 10, 0, -10, 0):
                set_goal(mmc(x)); wait_until(mmc(x)); dwell(0.25)
        if "sweep" in a.phases:
            S["phase"] = "full-stroke sweep"; profile(960, 40)           # ~117 mm/s at 310 mm/s^2 (speed_sweep.py: clean both ways; higher accel bogs down)
            for x in (-R, R, -R, R, 0):
                set_goal(mmc(x)); wait_until(mmc(x), 9); dwell(0.3)
        if "points" in a.phases:
            S["phase"] = "point-to-point"; profile(960, 40)
            rng = np.random.default_rng(7)
            for x in rng.uniform(-R, R, 8):
                set_goal(mmc(x)); wait_until(mmc(x), 9); dwell(0.35)
            set_goal(MID); wait_until(MID, 9); dwell(0.5)
        if "wave" in a.phases:
            S["phase"] = "streamed sine (50 Hz goals)"; profile(2000, 60); wr8(73, 1)   # linear interp between streamed goals
            t0 = time.time(); T = 20.0
            while time.time() - t0 < T:
                tt = time.time() - t0
                f = 0.2 + 0.7 * tt / T                                   # 0.2 -> 0.9 Hz chirp
                w = 2 * math.pi * f
                amp = min(0.85 * R, 110.0 / w, 300.0 / (w * w))           # peak <= 110 mm/s and <= 300 mm/s^2
                ph = 2 * math.pi * (0.2 * tt + 0.35 * tt * tt / T)
                set_goal(mmc(amp * math.sin(ph))); sample(); time.sleep(0.02)
            wr8(73, 0); set_goal(MID); profile(1200, 40); wait_until(MID); dwell(0.5)
        if "hold" in a.phases:
            S["phase"] = "hold - push it!"; dwell(a.hold_s)
        S["phase"] = "done"
    except Abort as e:
        S["err"] = str(e)
    except Exception as e:
        S["err"] = repr(e)
    finally:
        try:
            wr8(40, 0); wr8(73, 2)
        except Exception:
            pass
        S["done_motion"] = True


# ------------------------------------------------------------------ OpenCV visualization (no matplotlib needed)
W, H = 1280, 720
BG, PANEL, GRID = (24, 20, 16), (33, 27, 22), (59, 50, 42)
CYAN, ORANGE, RED, WHITE, GREY = (247, 195, 79), (71, 179, 255), (43, 57, 192), (240, 240, 240), (170, 170, 170)
FONT = cv2.FONT_HERSHEY_SIMPLEX
RX0, RX1, RY = 70, W - 70, 215                      # rail pixel span + centre line
PX0, PX1, PY0, PY1 = 110, W - 50, 330, H - 70        # plot area
WIN = 10.0


def rail_x(mm_):
    return int(RX0 + (mm_ + HALF) / (2 * HALF) * (RX1 - RX0))


def plot_xy(dt, mm_):
    return (int(PX1 + dt / WIN * (PX1 - PX0)), int(PY0 + (HALF + 10 - mm_) / (2 * HALF + 20) * (PY1 - PY0)))


def txt(img, s, xy, scale=0.7, col=WHITE, th=1, right=False):
    if right:
        (w, _), _ = cv2.getTextSize(s, FONT, scale, th); xy = (xy[0] - w, xy[1])
    cv2.putText(img, s, xy, FONT, scale, col, th, cv2.LINE_AA)


def render(now):
    img = np.full((H, W, 3), BG, np.uint8)
    with lock:
        t = np.array(S["t"]); p = np.array(S["pos"]); g = np.array(S["goal"])
    txt(img, "step_servo  -  linear axis", (60, 62), 1.25, WHITE, 2)
    txt(img, S["phase"] + (f"   [{S['err']}]" if S["err"] else ""), (62, 102), 0.8, ORANGE if not S["err"] else RED, 2)
    txt(img, time.strftime("%H:%M:%S", time.localtime(now)) + f".{int(now * 10) % 10}", (W - 60, 62), 1.0, CYAN, 2, True)
    # rail
    cv2.rectangle(img, (RX0, RY - 6), (RX1, RY + 6), (80, 68, 58), -1)
    for x in (-HALF, HALF):
        cv2.rectangle(img, (rail_x(x) - 4, RY - 28), (rail_x(x) + 4, RY + 28), RED, -1)
    for mmv in range(-int(HALF // 50) * 50, int(HALF) + 1, 50):
        cv2.line(img, (rail_x(mmv), RY + 34), (rail_x(mmv), RY + 42), GREY, 1)
        txt(img, f"{mmv:+d}", (rail_x(mmv) - 18, RY + 62), 0.5, GREY)
    if len(t):
        gx = rail_x(g[-1])
        for yy in range(RY - 45, RY + 45, 10):
            cv2.line(img, (gx, yy), (gx, yy + 5), ORANGE, 2)
        cx = rail_x(p[-1]); cv2.rectangle(img, (cx - 26, RY - 26), (cx + 26, RY + 26), CYAN, -1)
        cv2.rectangle(img, (cx - 26, RY - 26), (cx + 26, RY + 26), WHITE, 2)
        v = (p[-1] - p[-6]) / max(1e-3, t[-1] - t[-6]) if len(t) > 6 else 0.0
        txt(img, f"pos {p[-1]:+7.1f} mm    err {p[-1] - g[-1]:+6.2f} mm    v {v:+6.0f} mm/s", (W - 60, 102), 0.8, WHITE, 2, True)
    # plot
    cv2.rectangle(img, (PX0, PY0), (PX1, PY1), PANEL, -1)
    for mmv in range(-int(HALF // 50) * 50, int(HALF) + 1, 50):
        y = plot_xy(0, mmv)[1]; cv2.line(img, (PX0, y), (PX1, y), GRID, 1); txt(img, f"{mmv:+d}", (PX0 - 58, y + 5), 0.5, GREY)
    for s_ in range(0, int(WIN) + 1, 2):
        x = plot_xy(-s_, 0)[0]; cv2.line(img, (x, PY0), (x, PY1), GRID, 1); txt(img, f"-{s_}s", (x - 15, PY1 + 22), 0.5, GREY)
    txt(img, "mm", (PX0 - 58, PY0 - 10), 0.5, GREY)
    if len(t) > 1:
        m = t > now - WIN
        for arr, col, th in ((g, ORANGE, 2), (p, CYAN, 3)):
            pts = np.array([plot_xy(tt - now, yy) for tt, yy in zip(t[m], arr[m])], np.int32)
            if len(pts) > 1:
                cv2.polylines(img, [pts], False, col, th, cv2.LINE_AA)
    cv2.line(img, (PX0 + 10, PY0 + 22), (PX0 + 40, PY0 + 22), ORANGE, 2); txt(img, "commanded", (PX0 + 48, PY0 + 28), 0.55, ORANGE)
    cv2.line(img, (PX0 + 170, PY0 + 22), (PX0 + 200, PY0 + 22), CYAN, 3); txt(img, "measured (encoder)", (PX0 + 208, PY0 + 28), 0.55, CYAN)
    return img


vw = cv2.VideoWriter(a.out, cv2.VideoWriter_fourcc(*"MJPG"), a.fps, (W, H)); frames = 0; t_start = time.time()
th = threading.Thread(target=motion, daemon=True); th.start()
try:
    while True:
        now = time.time(); img = render(now)
        while frames < (now - t_start) * a.fps:                   # duplicate frames to stay real-time
            vw.write(img); frames += 1
        cv2.imshow("step_servo linear axis", img)
        if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
            S["done"] = True; break
        if S.get("done_motion") and now - (S["t"][-1] if S["t"] else t_start) > 2.0:
            break                                                  # keep 2 s of tail after the motion ends
        time.sleep(max(0.0, 1 / a.fps - (time.time() - now)))
except KeyboardInterrupt:
    S["done"] = True
finally:
    S["done"] = True; th.join(timeout=3)
    try:
        b.write(I, 40, [0]); b.write(I, 73, [2])
    except Exception:
        pass
    vw.release(); cv2.destroyAllWindows()
    print(f"phase: {S['phase']}  error: {S['err']}  video: {a.out} ({frames} frames, {frames / a.fps:.1f} s), "
          f"started {time.strftime('%H:%M:%S', time.localtime(t_start))}")
