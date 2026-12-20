"""common.py — shared bits for the SCARA scripts: ports, camera thread, gamepad map."""
from __future__ import annotations

import argparse
import threading
import time

import cv2
import numpy as np

from robot import ScaraConfig

# 8BitDo Ultimate 2C under pygame on macOS — indices carried over from the claw machine
# (claw_machine_firmware/teleop.py + record_lerobot.py). Re-check with
# claw_machine_firmware/identify_controller.py if anything feels wrong.
AXIS_LX, AXIS_LY = 0, 1
BTN_A = 0           # go to table centre
BTN_RECORD = 4      # start / stop an episode
BTN_DISCARD = 10    # hold while stopping an episode = throw it away
BTN_PARK = 11       # move the pusher out of the camera's view
BTN_TORQUE = 12     # torque on/off (limp = push the arm by hand)
DEADZONE = 0.08

# Camo ("Camo Camera") was OpenCV index 1 on this Mac (2026-11-07); re-check with
# firmware/tools/cam_test.py if the built-in camera shows up instead.
DEFAULT_CAMERA = 1
CAP_W, CAP_H = 1280, 720
IMG_W, IMG_H = 640, 360      # stored in the dataset / fed to the policy


def add_port_args(ap: argparse.ArgumentParser) -> None:
    ap.add_argument("--port", required=True,
                    help="one port for both joints (bus adapter), or "
                         "'shoulder=/dev/cu.usbmodemA3,elbow=/dev/cu.usbmodemB3' (one board each, USB STS ports)")
    ap.add_argument("--baud", type=int, default=1_000_000, help="115200 for sim_pty")


def config_from_args(a) -> ScaraConfig:
    if "=" in a.port:
        ports = dict(kv.split("=", 1) for kv in a.port.split(","))
    else:
        ports = {"shoulder": a.port, "elbow": a.port}
    return ScaraConfig(ports=ports, baud=a.baud)


def deadzone(v: float, dz: float = DEADZONE) -> float:
    if abs(v) < dz:
        return 0.0
    return (abs(v) - dz) / (1.0 - dz) * (1 if v > 0 else -1)


class Camera:
    """Grabs frames on a background thread so a slow camera (Camo ~18 fps) never
    stalls the control loop. latest() returns (rgb_small, bgr_full, age_s)."""

    def __init__(self, index: int):
        self.cap = cv2.VideoCapture(index, cv2.CAP_AVFOUNDATION)
        if not self.cap.isOpened():
            raise RuntimeError(f"camera {index} not available (run firmware/tools/cam_test.py)")
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAP_W)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAP_H)
        self._lock = threading.Lock()
        self._bgr = None
        self._t = 0.0
        self._run = True
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()
        t0 = time.time()
        while self._bgr is None and time.time() - t0 < 5:
            time.sleep(0.05)
        if self._bgr is None:
            raise RuntimeError("camera opened but delivered no frames")

    def _loop(self):
        while self._run:
            ok, f = self.cap.read()
            if ok:
                with self._lock:
                    self._bgr, self._t = f, time.time()

    def latest(self):
        with self._lock:
            bgr, t = self._bgr, self._t
        small = cv2.resize(bgr, (IMG_W, IMG_H), interpolation=cv2.INTER_AREA)
        return cv2.cvtColor(small, cv2.COLOR_BGR2RGB), bgr, time.time() - t

    def close(self):
        self._run = False
        self._th.join(timeout=1)
        self.cap.release()


def stick_to_table(lx: float, ly: float, rot_deg: int) -> tuple[float, float]:
    """Left stick -> table-frame unit velocity. rot 0: stick UP = +x (away from the
    shoulder, along the calibration direction), stick RIGHT = -y. Use --stick-rot
    90/180/270 if the camera view makes another mapping more natural."""
    up, right = -ly, lx
    vx, vy = up, -right
    for _ in range((rot_deg // 90) % 4):
        vx, vy = -vy, vx
    return vx, vy


def overlay(img, lines, color=(0, 255, 0)):
    for i, s in enumerate(lines):
        cv2.putText(img, s, (10, 25 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
    return img


def np_xy(x: float, y: float) -> np.ndarray:
    return np.array([x, y], dtype=np.float32)
