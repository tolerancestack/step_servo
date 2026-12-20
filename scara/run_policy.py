#!/usr/bin/env python3
"""run_policy.py — run a trained ACT policy on the Push-T SCARA.
  python run_policy.py --port shoulder=/dev/cu.usbmodemA3,elbow=/dev/cu.usbmodemB3 \
      --policy-repo-id <path or hub id of .../pretrained_model>
q in the preview window or Ctrl-C stops (torque off).

How actions are played (rewritten 2026-11-30):
  ACT predicts a chunk of 100 future pusher targets (15 fps -> 6.7 s) from one camera frame
  + pusher position. On this Mac's CPU one prediction takes ~1.1 s (up to several s), so the
  model runs on a BACKGROUND thread, back to back. Each chunk is stamped with the time of the
  observation it was computed from. The 15 Hz control loop plays the chunk on the wall clock:
  target(now) = chunk[(now - t_obs) * fps]. So the arm never waits for the model, and actions
  play at the speed they were recorded.
  Ensembling: by default (--ensemble-chunks 1) we play only the FRESHEST chunk. ACT's temporal
  ensembling assumes a new chunk every control step from a near-identical frame, so averaging
  is averaging small refinements of one plan. Here one prediction takes 1.1-3.8 s, so successive
  chunks are stamped seconds apart from DIFFERENT frames (the T has moved) -- blending them
  averages two different world states and smears the push into hesitant/off-target motion.
  --ensemble-chunks >1 restores the old newest-weighted blend for A/B comparison only.
  (The previous version called select_action() once per 4 control steps, which popped ACT's
  internal 100-step queue one entry per call: the plan played at 1/4 speed and was only
  re-planned every ~27 s.)
Safety: --max-step-mm limits the target jump per control step; robot.py's joint guard and
workspace clamp still apply; torque off on any exit.
"""
import argparse
import csv
import threading
import time
import cv2
import numpy as np
import torch
from common import DEFAULT_CAMERA, Camera, add_port_args, config_from_args, overlay
from robot import ScaraArm
ap = argparse.ArgumentParser()
add_port_args(ap)
ap.add_argument("--policy-repo-id", required=True, help="hub id or local .../pretrained_model folder")
ap.add_argument("--camera", type=int, default=DEFAULT_CAMERA)
ap.add_argument("--fps", type=int, default=15, help="must match the dataset fps")
ap.add_argument("--seconds", type=float, default=90.0, help="run length")
ap.add_argument("--speed", type=float, default=1.0,
                help="play plans at this fraction of recorded speed (0.5 = half speed; pushing is quasi-static, so slow-motion is still valid)")
ap.add_argument("--ensemble-chunks", type=int, default=1, help="average this many recent chunks (1 = freshest only, the default; >1 blends stale multi-second-old chunks -- A/B only)")
ap.add_argument("--ensemble-decay", type=float, default=0.5, help="weight of each older chunk relative to the next newer one")
ap.add_argument("--max-step-mm", type=float, default=6.0,
                help="largest target jump per control step (6 mm at 15 Hz = 90 mm/s, just above the 80 mm/s teleop cap)")
ap.add_argument("--device", default="cpu", help="cpu or mps (inference device)")
ap.add_argument("--shoulder-interp", type=int, default=1, choices=[0, 1, 2],
                help="shoulder reg 73 Stream_Interp (1 = linear, default: bypasses the playout speed-floor crawl; 2 = firmware playout)")
ap.add_argument("--elbow-interp", type=int, default=1, choices=[0, 1, 2],
                help="elbow reg 73 Stream_Interp (same; DP 2026-12-13: elbow pinned ~27 counts/s under playout)")
ap.add_argument("--commit", action="store_true",
                help="play each chunk through: start the next inference so it lands just as the current chunk ends "
                     "(standard DP receding-horizon execution) instead of re-planning back-to-back")
ap.add_argument("--dp-steps", type=int, default=0, help="diffusion only: denoising steps (0 = checkpoint's setting)")
ap.add_argument("--torch-threads", type=int, default=3, help="CPU threads for inference (leave one for the control loop)")
ap.add_argument("--center", type=float, nargs=2, default=(197.0, -36.0), metavar=("X", "Y"),
                help="start pose = table centre in arm mm (camera-frame centre)")
ap.add_argument("--log", default=None, help="per-control-step CSV (default /tmp/scara_policy_<time>.csv; keep it off Google Drive)")
ap.add_argument("--no-center", action="store_true",
                help="start where the pin is now (place it by hand with torque off); skips the move to --center")
ap.add_argument("--no-preview", action="store_true", help="no live window (saves CPU for the model); stop with Ctrl-C")
ap.add_argument("--no-video", action="store_true", help="do not write the run video")
ap.add_argument("--video-every", type=int, default=3, help="write every Nth control step to the video (3 -> 5 fps)")
ap.add_argument("--note", default="", help="free text saved next to the run (e.g. T start pose)")
a = ap.parse_args()
RUN = time.strftime("%Y%m%d_%H%M%S")
if a.log is None:
    a.log = f"/tmp/scara_policy_{RUN}.csv"
VIDEO = a.log[:-4] + ".avi"     # MJPG: mp4v cannot be opened by this OpenCV build (silently no file)
if a.note:
    open(a.log[:-4] + ".txt", "w").write(a.note + "\n")
from lerobot.policies.factory import make_pre_post_processors    # noqa: E402
torch.set_num_threads(a.torch_threads)
import json, os                                                    # noqa: E402
POLICY_TYPE = json.load(open(os.path.join(a.policy_repo_id, "config.json")))["type"] \
    if os.path.isdir(a.policy_repo_id) else "act"
if POLICY_TYPE == "diffusion":
    from lerobot.policies.diffusion.modeling_diffusion import DiffusionPolicy as PolicyCls  # noqa: E402
else:
    from lerobot.policies.act.modeling_act import ACTPolicy as PolicyCls                    # noqa: E402
policy = PolicyCls.from_pretrained(a.policy_repo_id)
if POLICY_TYPE == "diffusion" and a.dp_steps:
    policy.diffusion.num_inference_steps = a.dp_steps
pre, post = make_pre_post_processors(
    policy.config, pretrained_path=a.policy_repo_id,
    preprocessor_overrides={"device_processor": {"device": a.device}},
    postprocessor_overrides={"device_processor": {"device": "cpu"}})
policy.to(a.device).eval()
N_OBS = int(getattr(policy.config, "n_obs_steps", 1))
print(f"policy: {POLICY_TYPE}, device {a.device}, n_obs_steps {N_OBS}"
      + (f", {policy.diffusion.num_inference_steps} denoising steps" if POLICY_TYPE == "diffusion" else ""))
_cfg = config_from_args(a)
_cfg.stream_interp = {"shoulder": a.shoulder_interp, "elbow": a.elbow_interp}
arm = ScaraArm(_cfg)
arm.connect()
if arm.cal is None:
    raise SystemExit("No scara_calibration.json — run calibrate.py first.")
arm.configure()
cam = Camera(a.camera)

# ------------------------------------------------------------------ background inference
chunks = []                      # list of (t_obs, chunk ndarray (N, 2) mm), newest last
chunks_lock = threading.Lock()
stop = threading.Event()
infer_s = []


obs_hist = []                    # diffusion only: (t, rgb, (x, y)) sampled once per control tick (= dataset fps)
obs_hist_lock = threading.Lock()


def img_t(rgb):
    return torch.from_numpy(rgb).permute(2, 0, 1).float().div(255.0)


def infer_loop():
    while not stop.is_set():
        if POLICY_TYPE == "diffusion":
            with obs_hist_lock:
                h = list(obs_hist[-N_OBS:])
            if not h:
                time.sleep(0.01)
                continue
            h = [h[0]] * (N_OBS - len(h)) + h        # pad like LeRobot's populate_queues
            t_obs = h[-1][0]
            obs = {"observation.state": torch.tensor([[xy for _, _, xy in h]], dtype=torch.float32),
                   "observation.images.camera": torch.stack([img_t(r) for _, r, _ in h]).unsqueeze(0)}
            t1 = time.monotonic()
            with torch.no_grad():
                b = pre(obs)
                b["observation.images"] = torch.stack([b["observation.images.camera"]], dim=-4)
                ch = post(policy.diffusion.generate_actions(b)).squeeze(0).cpu().numpy()
        else:
            rgb, _, _ = cam.latest()
            x, y = pusher_xy_cache[0]                # set by the control loop (never touch the serial port here)
            t_obs = time.monotonic()
            obs = {"observation.state": torch.tensor([[x, y]], dtype=torch.float32),
                   "observation.images.camera": img_t(rgb).unsqueeze(0)}
            t1 = time.monotonic()
            with torch.no_grad():
                ch = post(policy.predict_action_chunk(pre(obs))).squeeze(0).cpu().numpy()
        infer_s.append(time.monotonic() - t1)
        with chunks_lock:
            chunks.append((t_obs, ch))
            del chunks[:-a.ensemble_chunks]
        if a.commit:                                     # wait so the next chunk lands as this one runs out
            t_end = t_obs + len(ch) / (a.fps * a.speed)
            lead = float(np.median(infer_s[-10:])) + 1.0 / a.fps     # inference time + one control step of margin
            while not stop.is_set() and time.monotonic() < t_end - lead:
                time.sleep(0.005)


def target_at(now):
    with chunks_lock:
        cs = list(chunks)
    pts, ws = [], []
    w = 1.0
    for t_obs, ch in reversed(cs):                    # newest first
        k = int(round((now - t_obs) * a.fps * a.speed))
        if 0 <= k < len(ch):
            pts.append(ch[k]); ws.append(w)
        w *= a.ensemble_decay
    if not pts:
        return None
    return np.average(np.array(pts), axis=0, weights=ws)


pusher_xy_cache = [None]
arm.engage()
if not a.no_center:
    arm.move_to(*a.center)
pusher_xy_cache[0] = arm.pusher_xy()
th = threading.Thread(target=infer_loop, daemon=True)
dt = 1.0 / a.fps
log_f = open(a.log, "w", newline="")
log = csv.writer(log_f)
log.writerow(["t", "x", "y", "gx", "gy", "cx", "cy", "n_chunks", "chunk_age_s"])
vid = None                       # overlay view video (every --video-every control steps)
frame_i = 0
t_start = time.monotonic()
try:
    th.start()
    print("waiting for the first prediction...")
    while not chunks and time.monotonic() - t_start < 30:
        pusher_xy_cache[0] = arm.pusher_xy()
        if POLICY_TYPE == "diffusion":
            with obs_hist_lock:
                obs_hist.append((time.monotonic(), cam.latest()[0], pusher_xy_cache[0]))
                del obs_hist[:-N_OBS]
        time.sleep(dt)
    t_run = time.monotonic()
    while time.monotonic() - t_run < a.seconds:
        t0 = time.monotonic()
        x, y = arm.pusher_xy()
        pusher_xy_cache[0] = (x, y)
        if POLICY_TYPE == "diffusion":               # obs history at the control (= dataset) rate
            with obs_hist_lock:
                obs_hist.append((t0, cam.latest()[0], (x, y)))
                del obs_hist[:-N_OBS]
        g = target_at(t0)
        tx, ty = arm.target_xy
        if g is None:                                   # no chunk covers now: hold
            gx, gy = tx, ty
        else:
            gx, gy = float(g[0]), float(g[1])
        jump = float(np.hypot(gx - tx, gy - ty))
        if jump > a.max_step_mm:                        # rate-limit, don't drop
            gx, gy = tx + (gx - tx) * a.max_step_mm / jump, ty + (gy - ty) * a.max_step_mm / jump
        cx, cy = arm.command_xy(float(gx), float(gy))
        with chunks_lock:
            n, age = len(chunks), (t0 - chunks[-1][0]) if chunks else -1.0
        log.writerow([f"{t0 - t_run:.3f}", f"{x:.1f}", f"{y:.1f}", f"{gx:.1f}", f"{gy:.1f}",
                      f"{cx:.1f}", f"{cy:.1f}", n, f"{age:.2f}"])
        frame_i += 1
        if not a.no_preview or (not a.no_video and frame_i % a.video_every == 0):
            _, bgr, _ = cam.latest()
            view = overlay(cv2.resize(bgr, (640, 360) if a.no_preview else (960, 540)), [
                f"t {t0 - t_run:5.1f}/{a.seconds:.0f} s  x{a.speed:.2f}  newest chunk {age:4.1f} s old  "
                f"infer {np.median(infer_s) if infer_s else 0:.2f} s",
                f"pusher x={x:6.1f} y={y:6.1f}  target x={cx:6.1f} y={cy:6.1f}"])
            if not a.no_video and frame_i % a.video_every == 0:
                if vid is None:
                    vid = cv2.VideoWriter(VIDEO, cv2.VideoWriter_fourcc(*"MJPG"), a.fps / a.video_every,
                                          (view.shape[1], view.shape[0]))
                vid.write(view)
            if not a.no_preview:
                cv2.imshow("Push-T SCARA policy", view)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
        slack = dt - (time.monotonic() - t0)
        if slack > 0:
            time.sleep(slack)
except KeyboardInterrupt:
    pass
finally:
    stop.set()
    log_f.close()
    if vid is not None:
        vid.release()
    try:
        arm.torque(False)
        from robot import STREAM_INTERP_ADDR             # leave the boards in their power-up mode (teleop is tuned on playout)
        for j in ("shoulder", "elbow"):
            if arm.cfg.stream_interp.get(j, 2) != 2:
                arm.joint_bus[j]._write(STREAM_INTERP_ADDR, 1, arm.cfg.ids[j], 2)
    finally:
        arm.disconnect()
        cam.close()
        cv2.destroyAllWindows()
    if infer_s:
        print("inference: %d chunks, median %.2f s, max %.2f s" % (len(infer_s), np.median(infer_s), max(infer_s)))
    print("log:", a.log, " video:", VIDEO)
