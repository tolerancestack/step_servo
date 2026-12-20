#!/usr/bin/env python3
"""record.py — teleop the Push-T SCARA with the 8BitDo and record a LeRobot dataset.

Ported from claw_machine_firmware/record_lerobot.py (same controller, same
background-save pattern), with grblHAL jogs replaced by IK on two step_servos.

  python record.py --port shoulder=/dev/cu.usbmodemA3,elbow=/dev/cu.usbmodemB3 \
      --repo-id btpphillip/pusht-scara-v1 --num-episodes 20
  python record.py ... --dry-run          # teleop only, nothing recorded

Dataset (per frame, at --fps):
  observation.state          [x, y]  pusher position from encoders + FK (mm, table frame)
  action                     [x, y]  pusher target actually commanded (mm)
  observation.images.camera  overhead iPhone (Camo) frame, 640x360 RGB

8BitDo Ultimate 2C:
  left stick  move pusher            A (0)        go to table centre
  btn 4       start / stop episode   btn 10 held  ...while stopping = discard
  btn 11      park (out of view)     btn 12       torque on / off
  q in the preview window or Ctrl-C  quit (saves + pushes)
"""
import argparse
import os
import pickle
import queue
import shutil
import sys
import tempfile
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from common import (AXIS_LX, AXIS_LY, BTN_A, BTN_DISCARD, BTN_PARK, BTN_RECORD, BTN_TORQUE, DEADZONE,
                    DEFAULT_CAMERA, IMG_H, IMG_W, Camera, add_port_args, config_from_args,
                    deadzone, np_xy, overlay, stick_to_table)
from robot import ScaraArm

ap = argparse.ArgumentParser()
add_port_args(ap)
ap.add_argument("--repo-id")
ap.add_argument("--task", default="Push the T-shaped block onto the target")
ap.add_argument("--num-episodes", type=int, default=10)
ap.add_argument("--camera", type=int, default=DEFAULT_CAMERA)
ap.add_argument("--fps", type=int, default=15, help="Camo delivers ~18 fps; keep below that")
ap.add_argument("--ctrl-hz", type=int, default=50, help="stick -> servo target rate (record rate is --fps)")
ap.add_argument("--max-speed", type=float, default=80.0, help="pusher mm/s at full stick (80: above ~100 the joints fall behind and the firmware playout floor stutters, 2026-11-29)")
ap.add_argument("--stick-rot", type=int, default=0, choices=(0, 90, 180, 270))
ap.add_argument("--center", type=float, nargs=2, default=(197.0, -36.0), metavar=("X", "Y"),
                help="table centre in arm mm (camera-frame centre, set 2026-11-07)")
ap.add_argument("--vcodec", default="libsvtav1")
ap.add_argument("--append", action="store_true")
ap.add_argument("--no-push", action="store_true")
ap.add_argument("--dry-run", action="store_true")
ap.add_argument("--log", default=None,
                help="per-control-tick CSV log (default /tmp/scara_teleop_<time>.csv, one per run; keep it off Google Drive)")
a = ap.parse_args()
if a.log is None:
    a.log = time.strftime("/tmp/scara_teleop_%Y%m%d_%H%M%S.csv")
if not a.dry_run and not a.repo_id:
    ap.error("--repo-id is required unless --dry-run")

import pygame  # noqa: E402

pygame.init()
pygame.joystick.init()
if pygame.joystick.get_count() == 0:
    sys.exit("No controller. Pair the 8BitDo over Bluetooth first.")
js = pygame.joystick.Joystick(0)
js.init()
print("controller:", js.get_name())

arm = ScaraArm(config_from_args(a))
arm.connect()
if arm.cal is None:
    sys.exit("No scara_calibration.json — run calibrate.py first.")
arm.configure()
cam = Camera(a.camera)

dataset = None
if not a.dry_run:
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    features = {
        "observation.state": {"dtype": "float32", "shape": (2,), "names": ["x", "y"]},
        "action": {"dtype": "float32", "shape": (2,), "names": ["x", "y"]},
        "observation.images.camera": {"dtype": "video", "shape": (IMG_H, IMG_W, 3),
                                      "names": ["height", "width", "channel"]},
    }
    cache = Path.home() / ".cache" / "huggingface" / "lerobot" / a.repo_id
    if a.append:
        dataset = LeRobotDataset.resume(repo_id=a.repo_id, root=cache, vcodec=a.vcodec)
        print(f"resuming: {dataset.num_episodes} episodes already recorded")
    else:
        if cache.exists():
            sys.exit(f"{cache} exists. Use --append or a new --repo-id.")
        dataset = LeRobotDataset.create(repo_id=a.repo_id, fps=a.fps, features=features,
                                        robot_type="step_servo_scara", vcodec=a.vcodec)

# Background saver (video encoding is slow on this Mac; never block the control loop).
save_q: "queue.Queue" = queue.Queue()


def saver():
    while True:
        item = save_q.get()
        if item is None:
            return
        path, n = item
        with open(path, "rb") as f:
            frames = pickle.load(f)
        os.unlink(path)
        for fr in frames:
            dataset.add_frame(fr)
        dataset.save_episode()
        print(f"  [SAVE] episode {n} saved ({len(frames)} frames)")


save_th = threading.Thread(target=saver, daemon=False)
if dataset is not None:
    save_th.start()


def queue_episode(frames, n):
    tmp = tempfile.NamedTemporaryFile(delete=False, suffix=".pkl")
    pickle.dump(frames, tmp)
    tmp.close()
    save_q.put((tmp.name, n))


# Stick must rest centred before anything is enabled (a drifting stick drags the
# target in one direction from the first tick).
t_c = time.monotonic()
while True:
    pygame.event.pump()
    lx, ly = js.get_axis(AXIS_LX), js.get_axis(AXIS_LY)
    if abs(lx) < DEADZONE and abs(ly) < DEADZONE:
        break
    if time.monotonic() - t_c > 10:
        arm.disconnect(); cam.close()
        sys.exit(f"left stick not centred (x={lx:+.2f} y={ly:+.2f}) — check the axis map "
                 f"(claw_machine_firmware/identify_controller.py)")
    time.sleep(0.05)
print(f"stick at rest: x={lx:+.3f} y={ly:+.3f} (deadzone {DEADZONE})")

# per-tick log for diagnosis: stick, target, goals, measured counts
import csv  # noqa: E402
log_f = open(a.log, "w", newline="")
log = csv.writer(log_f)
log.writerow(["t", "lx", "ly", "torque", "tx", "ty", "goal_sh", "goal_el", "pos_sh", "pos_el", "guard"])
t_log0 = time.monotonic()

arm.engage()
torque_on = True
recording, frames, done = False, [], 0
attempt_n, attempt_t0 = 0, None      # dry-run stopwatch (btn 4)
prev = {b: False for b in (BTN_RECORD, BTN_TORQUE, BTN_PARK, BTN_A)}
dt = 1.0 / a.ctrl_hz                 # control period: stick -> target -> servos
rec_dt = 1.0 / a.fps                 # dataset / preview period (slower)
next_rec = time.monotonic()
print(f"Ready. btn {BTN_RECORD} = start/stop episode. control {a.ctrl_hz} Hz, record {a.fps} fps")
try:
    while a.dry_run or done < a.num_episodes:
        t0 = time.monotonic()
        pygame.event.pump()
        btn = {b: bool(js.get_button(b)) for b in prev}
        edge = {b: btn[b] and not prev[b] for b in prev}
        prev = btn

        if edge[BTN_TORQUE]:
            torque_on = not torque_on
            arm.engage() if torque_on else arm.torque(False)
            print("torque", "ON" if torque_on else "OFF (limp)")
        if torque_on and edge[BTN_PARK]:
            arm.move_to(*arm.cfg.park_xy)
        if torque_on and edge[BTN_A]:
            arm.move_to(*a.center)

        # teleop: integrate the stick into a table-frame target, IK in command_xy
        lx, ly = js.get_axis(AXIS_LX), js.get_axis(AXIS_LY)
        vx, vy = stick_to_table(deadzone(lx), deadzone(ly), a.stick_rot)
        if torque_on:
            tx, ty = arm.target_xy
            act = arm.command_xy(tx + vx * a.max_speed * dt, ty + vy * a.max_speed * dt)
        else:
            arm.target_xy = None
            act = arm.pusher_xy()
        gl, pc = arm.last_goals, arm.last_counts
        log.writerow([f"{time.monotonic() - t_log0:.3f}", f"{lx:+.3f}", f"{ly:+.3f}", int(torque_on),
                      f"{act[0]:.1f}", f"{act[1]:.1f}", gl.get("shoulder", ""), gl.get("elbow", ""),
                      pc.get("shoulder", ""), pc.get("elbow", ""), arm.guard_trips])
        if edge[BTN_RECORD] and a.dry_run:   # dry run: btn 4 (Y) = attempt stopwatch
            if attempt_t0 is None:
                attempt_n += 1
                attempt_t0 = time.monotonic()
                print(f"  [ATTEMPT {attempt_n}] started", flush=True)
            else:
                print(f"  [ATTEMPT {attempt_n}] stopped at {time.monotonic() - attempt_t0:.1f} s", flush=True)
                attempt_t0 = None
        if edge[BTN_RECORD] and not a.dry_run:
            if not recording:
                if save_q.qsize() >= 3:
                    print("  [WAIT] 3 episodes still encoding")
                else:
                    recording, frames = True, []
                    print(f"  [REC] episode {done} started")
            else:
                recording = False
                if js.get_button(BTN_DISCARD):
                    print(f"  [DISCARD] episode {done}")
                elif frames:
                    queue_episode(frames, done)
                    done += 1
                    print(f"  [REC] episode {done - 1} queued ({len(frames)} frames)")
                frames = []
        # record + preview at --fps; the servos keep getting targets at --ctrl-hz
        if t0 < next_rec:
            slack = dt - (time.monotonic() - t0)
            if slack > 0:
                time.sleep(slack)
            continue
        next_rec += rec_dt
        if next_rec < t0:                 # fell behind: don't burst-record to catch up
            next_rec = t0 + rec_dt
        obs_xy = arm.pusher_xy()
        rgb, bgr, age = cam.latest()
        if recording:
            frames.append({"observation.state": np_xy(*obs_xy), "action": np_xy(*act),
                           "observation.images.camera": rgb, "task": a.task})

        view = cv2.resize(bgr, (960, 540))
        lines = [f"pusher x={obs_xy[0]:6.1f} y={obs_xy[1]:6.1f}  target x={act[0]:6.1f} y={act[1]:6.1f}",
                 f"torque {'ON' if torque_on else 'off'}   cam age {age*1000:3.0f} ms   "
                 f"episodes {done}/{a.num_episodes}  saving {save_q.qsize()}"]
        if recording:
            lines.insert(0, f"REC {len(frames)}")
        elif a.dry_run and attempt_t0 is not None:
            lines.insert(0, f"ATTEMPT {attempt_n}   {time.monotonic() - attempt_t0:5.1f} s")
        elif a.dry_run and attempt_n:
            lines.insert(0, f"attempt {attempt_n} done  (Y = next)")
        cv2.imshow("Push-T SCARA", overlay(view, lines, (0, 0, 255) if recording else (0, 255, 0)))
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
        slack = dt - (time.monotonic() - t0)
        if slack > 0:
            time.sleep(slack)
except KeyboardInterrupt:
    print("\nstopping")
finally:
    if recording and frames and dataset is not None:
        queue_episode(frames, done)
        print("  [REC] partial episode queued")
    log_f.close()
    try:
        arm.torque(False)
    finally:
        arm.disconnect()
        cam.close()
        cv2.destroyAllWindows()
        pygame.quit()
    if dataset is not None:
        save_q.put(None)
        print("waiting for saves...")
        save_th.join()
        dataset.finalize()
        if not a.no_push:
            dataset.push_to_hub()
            print("pushed", a.repo_id)
