#!/usr/bin/env python3
"""viz_arm.py — live top-down view of what the software thinks the arm is doing.

Torque stays OFF. Move the arm by hand; the window draws the upper arm (blue),
forearm (green) and pin (red) from the encoders + calibration, and leaves a
yellow trail of everywhere the pin has been. View matches the overhead camera:
+x UP the image, +y (CCW seen from above) LEFT.

Keys (window focused):  c = clear trail   q / Esc = quit
On quit: trail saved to trace_<time>.csv and the field analysis (field.py) runs
on it -> trace_<time>_field.png + the largest reachable rectangles.

  python viz_arm.py --port shoulder=/dev/cu.usbmodem14103,elbow=/dev/cu.usbmodem14203
"""
import argparse
import csv
import math
import time
from pathlib import Path

import cv2
import numpy as np
import serial

import field as F
from kinematics import counts_to_angle

IDS = {"shoulder": 1, "elbow": 2}
HERE = Path(__file__).resolve().parent


def pkt(sid, inst, p=b""):
    body = bytes([sid, len(p) + 2, inst]) + bytes(p)
    return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])


def read_pos(s, sid):
    s.reset_input_buffer()
    s.write(pkt(sid, 0x02, bytes([56, 2])))
    s.flush()
    buf, t0 = b"", time.time()
    while time.time() - t0 < 0.02:
        buf += s.read(16)
        i = buf.find(b"\xff\xff")
        if i >= 0 and len(buf) >= i + 8:
            d = buf[i + 5:i + 7]
            return d[0] | d[1] << 8
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--out", default=None, help="trace CSV (default trace_<time>.csv here)")
    a = ap.parse_args()
    ports = dict(kv.split("=", 1) for kv in a.port.split(","))
    ser = {j: serial.Serial(ports[j], 1_000_000, timeout=0.005) for j in IDS}
    for j, sid in IDS.items():                      # nothing energized while we watch
        ser[j].write(pkt(sid, 0x03, bytes([40, 0])))
        ser[j].flush()
    time.sleep(0.05)

    sign, g = F.load_cal()
    v = F.View()
    bg = F.background(v, g)
    tc = (197.0, -36.0)                              # table centre (150 mm forearm, 2026-11-29)
    cv2.drawMarker(bg, v.px(*tc), (200, 200, 200), cv2.MARKER_CROSS, 14, 1)
    trail = np.zeros_like(bg)

    out = Path(a.out) if a.out else HERE / time.strftime("trace_%Y%m%d_%H%M%S.csv")
    f = open(out, "w", newline="")
    w = csv.writer(f)
    w.writerow(["t", "shoulder", "elbow", "q1_deg", "q2_deg", "x", "y"])
    lo = {j: 99999 for j in IDS}
    hi = {j: -1 for j in IDS}
    prev_px = None
    t0 = last = time.monotonic()
    n_win = 0
    hz = 0.0
    win = "step_servo SCARA — what the software sees"
    cv2.namedWindow(win)
    print(f"viz running, trail -> {out}. Focus the window: c = clear, q = quit", flush=True)
    try:
        while True:
            c = {j: read_pos(ser[j], IDS[j]) for j in IDS}
            if None in c.values():
                if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                    break
                continue
            q1 = counts_to_angle(c["shoulder"], sign["shoulder"])
            q2 = counts_to_angle(c["elbow"], sign["elbow"])
            frame = bg.copy()
            m = trail.any(axis=2)
            frame[m] = trail[m]
            x, y = F.draw_arm(frame, v, g, q1, q2)
            p = v.px(x, y)
            if prev_px is not None:
                cv2.line(trail, prev_px, p, (0, 220, 255), 2)
            prev_px = p
            now = time.monotonic()
            w.writerow([f"{now - t0:.3f}", c["shoulder"], c["elbow"], f"{math.degrees(q1):.2f}",
                        f"{math.degrees(q2):.2f}", f"{x:.1f}", f"{y:.1f}"])
            for j in IDS:
                lo[j] = min(lo[j], c[j]); hi[j] = max(hi[j], c[j])
            n_win += 1
            if now - last >= 0.5:
                hz, n_win, last = n_win / (now - last), 0, now
            side = "elbow bent +" if q2 > math.radians(2) else ("elbow bent -" if q2 < -math.radians(2) else "elbow straight")
            lines = [f"shoulder {c['shoulder']:4d}  q1 {math.degrees(q1):+6.1f} deg   [{lo['shoulder']}..{hi['shoulder']}]",
                     f"elbow    {c['elbow']:4d}  q2 {math.degrees(q2):+6.1f} deg   [{lo['elbow']}..{hi['elbow']}]   {side}",
                     f"pin x {x:6.1f}  y {y:6.1f} mm      {hz:4.0f} Hz      c = clear  q = quit"]
            for k, s in enumerate(lines):
                cv2.putText(frame, s, (10, 22 + 20 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (235, 235, 235), 1)
            cv2.imshow(win, frame)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("c"):
                trail[:] = 0
                prev_px = None
    except KeyboardInterrupt:
        pass
    finally:
        f.close()
        cv2.destroyAllWindows()
        print(f"trail saved: {out}", flush=True)
        try:
            gg, res = F.analyse([str(out)])
            png = out.with_name(out.stem + "_field.png")
            F.render(gg, res, png)
            print(F.summary(res), flush=True)
            print("field image:", png, flush=True)
        except Exception as e:                       # too few points etc.
            print("field analysis skipped:", e, flush=True)


if __name__ == "__main__":
    main()
