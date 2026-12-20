#!/usr/bin/env python3
"""tinker.py — keyboard/GUI jog + live gain tuning for ONE joint (default shoulder, ID 1).
  python tinker.py PORT [--id 1] [--sign 1] [--limit 120]
Keys (window focused):
  Left / Right   jog goal by the step size (CCW / CW from above for sign +1)
  Up / Down      step size bigger / smaller (0.25 .. 45 deg)
  0              goal = 0 deg (straight)          space  torque on/off
  s              start/stop auto sweep (+-step around the sweep centre)
  Esc / q        torque off and quit
Gain boxes: type a value + Enter (or use the -/+ buttons). Writes go straight to the
register; the firmware re-reads them every tick. P/D/I are EEPROM: the tool unlocks
(reg 55 = 0) to write them, and the board persists them to flash on the next torque
off -> use "STS defaults" to put 32/32/0 back before you finish.
Logs every sample (~150-250 Hz) to tinker_log.csv: t, goal, present, speed.
"""
import argparse
import collections
import csv
import queue
import threading
import time
import tkinter as tk
import serial

ap = argparse.ArgumentParser()
ap.add_argument("port")
ap.add_argument("--id", type=int, default=1)
ap.add_argument("--sign", type=int, default=1)
ap.add_argument("--limit", type=float, default=120.0, help="|goal| clamp, deg from straight")
ap.add_argument("--log", default="tinker_log.csv")
a = ap.parse_args()
SID = a.id
CPD = 4096 / 360.0


def pkt(sid, inst, p=b""):
    body = bytes([sid, len(p) + 2, inst]) + bytes(p)
    return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])


class Bus:
    def __init__(self, port):
        self.s = serial.Serial(port, 1_000_000, timeout=0.003)

    def xfer(self, inst, p=b""):
        s = self.s
        s.reset_input_buffer()
        s.write(pkt(SID, inst, p))
        s.flush()
        buf, t0 = b"", time.time()
        while time.time() - t0 < 0.02:
            buf += s.read(64)
            i = buf.find(b"\xff\xff")
            if i >= 0 and len(buf) >= i + 4 and len(buf) >= i + 4 + buf[i + 3]:
                return buf[i + 5:i + 3 + buf[i + 3]]
        return None

    def read(self, addr, n):
        return self.xfer(0x02, bytes([addr, n]))

    def write(self, addr, data):
        return self.xfer(0x03, bytes([addr]) + bytes(data))


def u16(v):
    return [v & 0xFF, (v >> 8) & 0xFF]


def sm16(raw, bit=15):
    return -(raw & ((1 << bit) - 1)) if raw & (1 << bit) else raw


# register: (addr, size, eeprom, label, lo, hi, step)
REGS = {
    "P (21)":       (21, 1, True,  0, 254, 4),
    "D (22)":       (22, 1, True,  0, 254, 4),
    "I (23)":       (23, 1, True,  0, 254, 1),
    "Damp (74)":    (74, 1, False, 0, 254, 10),
    "Speed (46)":   (46, 2, False, 0, 3000, 50),
    "Accel (41)":   (41, 1, False, 0, 254, 5),
    "Torque (48)":  (48, 2, False, 0, 1000, 50),
}

bus = Bus(a.port)
cmdq = queue.Queue()
hist = collections.deque(maxlen=2000)       # (t, goal_c, pres_c, speed)
state = {"goal": None, "torque": False, "pres": None, "speed": 0, "hz": 0.0, "err": ""}
stop = threading.Event()
T0 = time.time()


def worker():
    f = open(a.log, "w", newline="")
    w = csv.writer(f)
    w.writerow(["t", "goal", "present", "speed", "torque"])
    n, tn = 0, time.time()
    while not stop.is_set():
        try:
            while True:
                fn = cmdq.get_nowait()
                fn()
        except queue.Empty:
            pass
        d = bus.read(56, 4)
        if d and len(d) >= 4:
            p = (d[0] | d[1] << 8) & 0x7FFF
            sp = sm16(d[2] | d[3] << 8)
            state["pres"], state["speed"] = p, sp
            if state["goal"] is None:
                state["goal"] = p
            t = time.time() - T0
            hist.append((t, state["goal"], p, sp))
            w.writerow([f"{t:.4f}", state["goal"], p, sp, int(state["torque"])])
            n += 1
        if time.time() - state.get("tq_t", 0) > 0.2:
            state["tq_t"] = time.time()
            d40 = bus.read(40, 1)
            d65 = bus.read(65, 1)
            if d40:
                state["torque"] = bool(d40[0])
            if d65:
                state["status"] = d65[0]
        if time.time() - tn > 1.0:
            state["hz"] = n / (time.time() - tn)
            n, tn = 0, time.time()
    for _ in range(3):
        bus.write(40, [0])
    f.close()


def set_goal(c):
    lim = a.limit * CPD
    c = int(round(max(2048 - lim, min(2048 + lim, c))))
    state["goal"] = c
    cmdq.put(lambda: bus.write(42, u16(c)))


def torque(on):
    def f():
        if on:
            p = state["pres"]
            if p is None:
                return
            state["goal"] = p
            bus.write(42, u16(p))
            bus.write(40, [1])
        else:
            bus.write(40, [0])
        state["torque"] = on
    cmdq.put(f)


def write_reg(name, v):
    addr, size, ee, lo, hi, _ = REGS[name]
    v = int(max(lo, min(hi, v)))

    def f():
        if ee:
            bus.write(55, [0])
        r = bus.write(addr, u16(v) if size == 2 else [v])
        state["err"] = f"{name} = {v}" + ("" if r is not None else "  (no reply)")
    cmdq.put(f)
    return v


def read_regs():
    out = {}
    for name, (addr, size, *_r) in REGS.items():
        d = bus.read(addr, size)
        out[name] = (d[0] | (d[1] << 8 if size == 2 else 0)) if d else None
    return out


# ---------- GUI ----------
init = read_regs()
bus.write(48, u16(1000))
init["Torque (48)"] = 1000
root = tk.Tk()
root.title(f"tinker — ID {SID}")
top = tk.Frame(root)
top.pack(fill="x")
lbl = tk.Label(top, font=("Menlo", 15), justify="left", anchor="w")
lbl.pack(side="left", padx=8, pady=4)
steps = [0.25, 0.5, 1, 2, 5, 10, 20, 30, 45]
ui = {"step_i": 4, "sweep": False, "sweep_c": None, "sweep_dir": 1, "sweep_t": 0.0}

gf = tk.Frame(root)
gf.pack(fill="x", padx=6)
vars_ = {}
for i, name in enumerate(REGS):
    fr = tk.Frame(gf)
    fr.grid(row=i // 4, column=i % 4, padx=4, pady=2, sticky="w")
    tk.Label(fr, text=name, width=11, anchor="e").pack(side="left")
    v = tk.StringVar(value=str(init.get(name)))
    vars_[name] = v
    e = tk.Entry(fr, textvariable=v, width=6)
    e.pack(side="left")

    def commit(ev=None, n=name):
        try:
            vars_[n].set(str(write_reg(n, int(vars_[n].get()))))
        except ValueError:
            pass
        root.focus_set()
    e.bind("<Return>", commit)

    def bump(d, n=name):
        try:
            cur = int(vars_[n].get())
        except ValueError:
            return
        vars_[n].set(str(write_reg(n, cur + d * REGS[n][5])))
    tk.Button(fr, text="-", width=1, command=lambda b=bump: b(-1), takefocus=0).pack(side="left")
    tk.Button(fr, text="+", width=1, command=lambda b=bump: b(+1), takefocus=0).pack(side="left")


def defaults():
    for n, v in (("P (21)", 32), ("D (22)", 32), ("I (23)", 0), ("Damp (74)", 0)):
        vars_[n].set(str(write_reg(n, v)))


tk.Button(gf, text="STS defaults (P32 D32 I0 Damp0)", command=defaults, takefocus=0).grid(
    row=2, column=0, columnspan=2, sticky="w", pady=3)

W, H = 1000, 420
cv = tk.Canvas(root, width=W, height=H, bg="black")
cv.pack(padx=4, pady=4)
SPAN = 6.0          # seconds shown


def on_key(ev):
    k = ev.keysym
    g = state["goal"]
    st = steps[ui["step_i"]] * CPD * a.sign
    if k in ("Escape", "q"):
        quit_()
    elif k == "space":
        if time.time() - ui.get("space_t", 0) < 0.6:     # ignore key auto-repeat
            return
        ui["space_t"] = time.time()
        torque(not state["torque"])
    elif g is None:
        return
    elif k == "Left":
        set_goal(g + st)
    elif k == "Right":
        set_goal(g - st)
    elif k == "Up":
        ui["step_i"] = min(len(steps) - 1, ui["step_i"] + 1)
    elif k == "Down":
        ui["step_i"] = max(0, ui["step_i"] - 1)
    elif k == "0":
        set_goal(2048)
    elif k == "s":
        ui["sweep"] = not ui["sweep"]
        ui["sweep_c"] = g
        ui["sweep_t"] = 0.0


root.bind("<Key>", on_key)


def quit_():
    stop.set()
    root.after(200, root.destroy)


root.protocol("WM_DELETE_WINDOW", quit_)


def deg(c):
    return (c - 2048) / CPD * a.sign


def redraw():
    now = time.time() - T0
    # auto sweep: dwell 2 s at each end
    if ui["sweep"] and state["torque"] and now - ui["sweep_t"] > 2.0:
        ui["sweep_t"] = now
        ui["sweep_dir"] *= -1
        set_goal(ui["sweep_c"] + ui["sweep_dir"] * steps[ui["step_i"]] * CPD * a.sign)
    p, g = state["pres"], state["goal"]
    if p is not None and g is not None:
        lbl.config(text=(f"torque {'ON ' if state['torque'] else 'off'}   goal {deg(g):+7.2f}°   "
                         f"present {deg(p):+7.2f}°   err {p - g:+5d} cnt   speed {state['speed']:+5d} c/s   "
                         f"step {steps[ui['step_i']]}°   sweep {'ON' if ui['sweep'] else 'off'}   "
                         f"{state['hz']:.0f} Hz   status 0x{state.get('status', 0):02x}   {state['err']}"))
    cv.delete("all")
    pts = [h for h in list(hist) if h[0] > now - SPAN]
    if len(pts) > 2:
        # top: goal (yellow) + present (cyan), auto-scaled
        top_h, bot0 = H * 0.55, H * 0.6
        vals = [x for h in pts for x in (h[1], h[2])]
        lo, hi = min(vals), max(vals)
        if hi - lo < 40:
            mid = (hi + lo) / 2
            lo, hi = mid - 20, mid + 20
        X = lambda t: (t - (now - SPAN)) / SPAN * W
        Y = lambda c: top_h - (c - lo) / (hi - lo) * (top_h - 10)
        for idx, col in ((1, "yellow"), (2, "cyan")):
            cv.create_line(*[v for h in pts for v in (X(h[0]), Y(h[idx]))], fill=col)
        cv.create_text(6, 8, anchor="nw", fill="white",
                       text=f"goal (yellow) / present (cyan)   {deg(hi):+.1f}° .. {deg(lo):+.1f}°")
        # bottom: error, fixed-ish scale
        errs = [h[2] - h[1] for h in pts]
        em = max(10, max(abs(e) for e in errs))
        YE = lambda e: bot0 + (H - bot0) / 2 - e / em * (H - bot0) / 2 * 0.95
        cv.create_line(0, YE(0), W, YE(0), fill="#444")
        cv.create_line(*[v for h, e in zip(pts, errs) for v in (X(h[0]), YE(e))], fill="red")
        cv.create_text(6, bot0 + 2, anchor="nw", fill="white",
                       text=f"error present-goal (red), ±{em} cnt  (1 cnt = 0.088°)")
    if not stop.is_set():
        root.after(40, redraw)


threading.Thread(target=worker, daemon=True).start()
root.after(100, redraw)
root.focus_force()
root.mainloop()
stop.set()
time.sleep(0.2)
bus.write(40, [0])
print("torque off. log:", a.log)
