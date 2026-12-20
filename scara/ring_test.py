#!/usr/bin/env python3
"""ring_test.py — hold ONE joint with torque on, log its encoder as fast as the bus
allows, then find the ringing frequency after a hand flick.
  python ring_test.py PORT ID [--secs 12] [--out ring.csv]
Torque comes on at the present position (no snap) and goes off at the end / Ctrl-C.
Flick the arm a few times during the window and let it ring out each time.
"""
import argparse
import subprocess
import csv
import time
import numpy as np
import serial

ap = argparse.ArgumentParser()
ap.add_argument("port")
ap.add_argument("id", type=int)
ap.add_argument("--secs", type=float, default=12.0)
ap.add_argument("--out", default="ring.csv")
ap.add_argument("--damp", default="", help="comma list of reg-74 Field_Damp gains, one stage each (e.g. 0,40,80,140)")
ap.add_argument("--stage", type=float, default=30.0, help="seconds per damping stage")
ap.add_argument("--say", action="store_true", help="announce each stage out loud (macOS say)")
a = ap.parse_args()
SID = a.id
s = serial.Serial(a.port, 1_000_000, timeout=0.01)


def pkt(inst, p=b""):
    body = bytes([SID, len(p) + 2, inst]) + bytes(p)
    return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])


def xfer(inst, p):
    s.reset_input_buffer(); s.write(pkt(inst, p)); s.flush()
    buf, t0 = b"", time.perf_counter()
    while time.perf_counter() - t0 < 0.01:
        buf += s.read(s.in_waiting or 1)
        i = buf.find(b"\xff\xff")
        if i >= 0 and len(buf) >= i + 4 and len(buf) >= i + 4 + buf[i + 3]:
            return buf[i + 5:i + 3 + buf[i + 3]]
    return None


def wr(addr, data): xfer(0x03, bytes([addr]) + bytes(data))
def le16(v): return [v & 0xFF, (v >> 8) & 0xFF]


def pos():
    d = xfer(0x02, bytes([56, 2]))
    return None if d is None or len(d) < 2 else d[0] | d[1] << 8


stages = [int(x) for x in a.damp.split(",")] if a.damp else []
if stages:
    a.secs = a.stage * len(stages)
def say(msg):
    print(msg, flush=True)
    if a.say: subprocess.Popen(["say", msg])
wr(40, [0]); wr(48, le16(1000))
if stages: wr(74, [stages[0]])
p0 = pos()
wr(42, le16(p0)); wr(40, [1])
print(f"ID {SID} holding at {p0}. FLICK the arm now, let it ring out, repeat. {a.secs:.0f} s...")
t, p, g = [], [], []
cur = stages[0] if stages else -1
if stages: say(f"damping {cur}. flick now")
try:
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < a.secs:
        el = time.perf_counter() - t0
        if stages:
            k = min(int(el // a.stage), len(stages) - 1)
            if stages[k] != cur:
                cur = stages[k]; wr(74, [cur]); say(f"damping {cur}. flick now")
        v = pos()
        if v is not None:
            t.append(el); p.append(v); g.append(cur)
            if abs(v - p0) > 300:                       # ~26 deg off the hold: runaway, cut torque
                say(f"runaway at damping {cur}. torque off"); break
            if len(t) % 500 == 0:
                tq = xfer(0x02, bytes([40, 1]))           # stall fault -> firmware drops torque
                if tq is not None and len(tq) >= 1 and tq[0] == 0:
                    say(f"fault at damping {cur}. stopping"); break
finally:
    wr(40, [0]); wr(74, [0])
    say("torque off")

t, p = np.array(t), np.array(p, float)
with open(a.out, "w", newline="") as f:
    w = csv.writer(f); w.writerow(["t", "pos", "damp"]); w.writerows(zip(t, p, g))
if stages: raise SystemExit(f"logged {len(t)} samples to {a.out}")
fs = len(t) / t[-1]
print(f"{len(t)} samples, {fs:.0f} Hz, span {p.min():.0f}..{p.max():.0f} (hold {p0}), log {a.out}")

# resample uniform, remove slow drift, FFT of the excited part
tu = np.arange(0, t[-1], 1 / fs)
pu = np.interp(tu, t, p) - p0
k = max(1, int(fs * 1.0))
detr = pu - np.convolve(pu, np.ones(k) / k, mode="same")
act = np.abs(detr) > 3
if act.sum() < fs * 0.2:
    print("barely moved: no flick detected"); raise SystemExit
spec = np.abs(np.fft.rfft(detr * np.hanning(len(detr))))
fr = np.fft.rfftfreq(len(detr), 1 / fs)
band = (fr > 0.5) & (fr < fs / 2.2)
top = np.argsort(spec[band])[::-1][:5]
print("top spectral peaks (Hz):", ", ".join(f"{fr[band][i]:.1f}" for i in top))

# zero-crossing frequency + decay per burst
zc = np.where(np.diff(np.sign(detr)) != 0)[0]
if len(zc) > 4:
    gaps = np.diff(tu[zc])
    gaps = gaps[(gaps > 0.01) & (gaps < 1.0)]
    if len(gaps):
        print(f"zero-crossing estimate: {1 / (2 * np.median(gaps)):.1f} Hz")
print(f"peak excursion from hold: {np.abs(pu).max():.0f} counts ({np.abs(pu).max() * 360 / 4096:.1f} deg); "
      f"final {pu[-1]:+.0f} counts")
