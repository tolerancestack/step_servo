#!/usr/bin/env python3
"""Probe cameras the way LeRobot/OpenCV will see them.

  python cam_test.py            # list indices, grab one frame from each
  python cam_test.py --live 1   # live preview of index 1 (q to quit)

Frames are saved to media/camtest/cam<N>.jpg so you can check which index
is which (OpenCV on macOS gives indices, not names).
"""
import argparse, os, subprocess, time
import cv2

OUT = os.path.join(os.path.dirname(__file__), "..", "..", "media", "camtest")


def names():
    txt = subprocess.run(["system_profiler", "SPCameraDataType"],
                         capture_output=True, text=True).stdout
    return [l.strip().rstrip(":") for l in txt.splitlines()
            if l.startswith("    ") and not l.startswith("      ") and l.strip().endswith(":")]


def probe(max_idx=6):
    os.makedirs(OUT, exist_ok=True)
    print("macOS camera list:", names())
    for i in range(max_idx):
        cap = cv2.VideoCapture(i, cv2.CAP_AVFOUNDATION)
        if not cap.isOpened():
            continue
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        ok, frame = False, None
        for _ in range(20):            # first frames are often black
            ok, frame = cap.read()
            time.sleep(0.05)
        n, t0 = 0, time.time()
        while time.time() - t0 < 2.0:
            if cap.read()[0]:
                n += 1
        fps = n / 2.0
        if ok:
            path = os.path.join(OUT, f"cam{i}.jpg")
            cv2.imwrite(path, frame)
            h, w = frame.shape[:2]
            print(f"index {i}: {w}x{h}  ~{fps:.0f} fps  mean={frame.mean():.0f}  -> {path}")
        else:
            print(f"index {i}: opened but no frame")
        cap.release()


def live(i):
    cap = cv2.VideoCapture(i, cv2.CAP_AVFOUNDATION)
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        cv2.imshow(f"cam {i} (q quits)", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--live", type=int)
    a = ap.parse_args()
    live(a.live) if a.live is not None else probe()
