"""Motion-layer bench: stream canned goal paths through the SAME path the policy uses
(ScaraArm.command_xy at --hz with the --max-step-mm limiter), log encoders between ticks,
record the overhead camera, and score tracking from encoders AND from the camera.

  python motion_bench.py --port /dev/cu.usbmodemXXX --camera 1 --tag baseline \
      [--interp 1 1] [--damp 0 12] [--accel 100] [--speed 1500] [--paths steps zigzag circle replay]

Writes /tmp/mbench_<tag>_<time>.{csv,pkl,txt}; score with motion_bench_score.py.
Keep the T off the table. Paths stay inside x 90..210, y -80..+80 mm.
"""
import argparse, csv, math, os, threading, time
import cv2, numpy as np, pandas as pd
from common import Camera, add_port_args, config_from_args
from robot import ScaraArm, FIELD_DAMP_ADDR, STREAM_INTERP_ADDR

ap = argparse.ArgumentParser()
add_port_args(ap)
ap.add_argument("--camera", type=int, default=1)
ap.add_argument("--tag", default="run")
ap.add_argument("--hz", type=float, default=15.0, help="goal rate (policy = 15)")
ap.add_argument("--max-step-mm", type=float, default=6.0)
ap.add_argument("--interp", type=int, nargs=2, default=(1, 1), metavar=("SH", "EL"), help="reg 73 per joint")
ap.add_argument("--damp", type=int, nargs=2, default=(0, 12), metavar=("SH", "EL"), help="reg 74 per joint")
ap.add_argument("--accel", type=int, default=None, help="Acceleration register (x100 counts/s^2)")
ap.add_argument("--speed", type=int, default=None, help="Goal_Velocity register (counts/s)")
ap.add_argument("--smooth-ms", type=float, default=0.0, help="host-side 1st-order low-pass on the goal (0 = off)")
ap.add_argument("--paths", nargs="+", default=["steps", "zigzag", "circle", "replay"])
ap.add_argument("--replay", default="/tmp/scara_policy_20261213_135616.csv", help="policy log whose goals to replay")
ap.add_argument("--replay-s", type=float, default=30.0)
a = ap.parse_args()

C0 = (150.0, -10.0)


def path_steps():
    pts = [C0, (C0[0] + 40, C0[1]), C0, (C0[0], C0[1] + 40), C0, (C0[0] - 40, C0[1]), C0, (C0[0], C0[1] - 40), C0]
    out = []
    for p in pts:
        out += [p] * int(1.5 * a.hz)              # jump, then hold 1.5 s (the limiter shapes the move)
    return out


def path_zigzag():
    out = []
    for f_rev, amp in ((1.0, 30.0), (2.0, 20.0), (4.0, 10.0)):   # reversals per second, half-amplitude mm
        n = int(6 * a.hz)
        for i in range(n):
            ph = (i / a.hz) * f_rev / 2.0           # triangle: one full period = 2 reversals
            tri = 4 * abs(ph - math.floor(ph + 0.5)) - 1
            out.append((C0[0], C0[1] + amp * tri))
        out += [(C0[0], C0[1] + amp * 1.0)] * int(a.hz)
    return out


def path_circle():
    r, T = 40.0, 4.0
    n = int(2 * T * a.hz)
    return [(C0[0] - r + r * math.cos(2 * math.pi * i / (T * a.hz)), C0[1] + r * math.sin(2 * math.pi * i / (T * a.hz)))
            for i in range(n)] + [(C0[0], C0[1])] * int(a.hz)


def path_replay():
    d = pd.read_csv(a.replay)
    d = d[d.t <= a.replay_s]
    t = d.t.to_numpy(); g = d[["gx", "gy"]].to_numpy()
    tt = np.arange(0, t[-1], 1 / a.hz)
    return list(zip(np.interp(tt, t, g[:, 0]), np.interp(tt, t, g[:, 1])))


PATHS = {"steps": path_steps, "zigzag": path_zigzag, "circle": path_circle, "replay": path_replay}

RUN = time.strftime("%Y%m%d_%H%M%S")
STEM = f"/tmp/mbench_{a.tag}_{RUN}"
cfg = config_from_args(a)
cfg.stream_interp = {"shoulder": a.interp[0], "elbow": a.interp[1]}
cfg.field_damp = {"shoulder": a.damp[0], "elbow": a.damp[1]}
if a.accel is not None:
    cfg.acceleration = a.accel
if a.speed is not None:
    cfg.goal_speed = a.speed
arm = ScaraArm(cfg)
arm.connect()
arm.configure()
cam = Camera(a.camera)

frames, frames_lock, stop = [], threading.Lock(), threading.Event()


def red_blobs(img):                   # red pin cap (same detector as analysis_20261206/verify_rot.py)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    m = cv2.inRange(hsv, (0, 120, 90), (10, 255, 255)) | cv2.inRange(hsv, (170, 120, 90), (180, 255, 255))
    k, lab, st, cen = cv2.connectedComponentsWithStats(m)
    out = []
    for i in range(1, k):
        ar, w, h = st[i, cv2.CC_STAT_AREA], st[i, cv2.CC_STAT_WIDTH], st[i, cv2.CC_STAT_HEIGHT]
        if 60 <= ar <= 900 and 0.5 < w / max(h, 1) < 2.0 and ar / (w * h) > 0.55:
            out.append(cen[i])
    return out


thumbs = []


def cam_loop():                       # every new camera frame: arrival time + red-cap centres (640x360 px)
    last = None
    while not stop.is_set():
        with cam._lock:
            bgr, t = cam._bgr, cam._t
        if bgr is not None and t != last:
            last = t
            small = cv2.resize(bgr, (640, 360), interpolation=cv2.INTER_AREA)
            b = red_blobs(small)
            with frames_lock:
                frames.append((t, b))
                if len(frames) % 60 == 1:
                    thumbs.append(small)
        time.sleep(0.004)


rows = []                             # (wall t, kind, path, gx, gy, x, y)
th = threading.Thread(target=cam_loop, daemon=True)
try:
    arm.engage()
    arm.move_to(*C0, speed_mm_s=40)
    time.sleep(1.0)
    th.start()
    t_base = time.time()
    for name in a.paths:
        pts = PATHS[name]()
        arm.move_to(*pts[0], speed_mm_s=40)
        time.sleep(1.0)
        print(f"{name}: {len(pts)} goals ({len(pts) / a.hz:.1f} s)", flush=True)
        sm = np.array(pts[0], float)
        dt = 1.0 / a.hz
        t_next = time.monotonic()
        for p in pts:
            if a.smooth_ms > 0:
                k = 1 - math.exp(-dt / (a.smooth_ms / 1000))
                sm += k * (np.array(p) - sm); p = tuple(sm)
            tx, ty = arm.target_xy
            gx, gy = p
            jump = math.hypot(gx - tx, gy - ty)
            if jump > a.max_step_mm:
                gx, gy = tx + (gx - tx) * a.max_step_mm / jump, ty + (gy - ty) * a.max_step_mm / jump
            cx, cy = arm.command_xy(gx, gy)
            x, y = arm.pusher_xy()
            rows.append((time.time(), "goal", name, cx, cy, x, y))
            t_next += dt
            while time.monotonic() < t_next - 0.006:          # extra encoder samples between goals
                x, y = arm.pusher_xy()
                rows.append((time.time(), "read", name, cx, cy, x, y))
            while time.monotonic() < t_next:
                time.sleep(0.001)
        for _ in range(int(1.0 * a.hz)):                       # settle
            x, y = arm.pusher_xy(); rows.append((time.time(), "read", name, cx, cy, x, y)); time.sleep(dt)
except KeyboardInterrupt:
    pass
finally:
    stop.set()
    try:
        arm.torque(False)
        for j in ("shoulder", "elbow"):
            arm.joint_bus[j]._write(STREAM_INTERP_ADDR, 1, cfg.ids[j], 2)
    finally:
        arm.disconnect()
        cam.close()
    with open(STEM + ".csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(["t", "kind", "path", "gx", "gy", "x", "y"]); w.writerows(rows)
    with frames_lock:
        import pickle
        pickle.dump({"frames": frames, "thumbs": thumbs}, open(STEM + ".pkl", "wb"))
    open(STEM + ".txt", "w").write(str(vars(a)) + "\n")
    print("saved", STEM, f"({len(rows)} rows, {len(frames)} frames)")
