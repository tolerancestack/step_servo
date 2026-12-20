#!/usr/bin/env python3
"""servo_demo.py — interactive live demo of the step_servo closed loop.

A round dial shows the REAL shaft angle (read from the encoder) chasing a TARGET
you drive with your mouse, plus a scrolling plot of goal vs. actual so you can see
the loop track. Watch the physical shaft/coupler follow the dial in real time.

Three ways to drive it:
  * DRAG on the dial            -> set the target angle (point-and-go)
  * the SPEED slider            -> how fast it chases (Goal_Speed)
  * press  S                    -> SPIN mode: target sweeps a smooth sine forever
  * press  C                    -> CENTER the target where the shaft is now
  * press  SPACE                -> stop/hold (freeze the target here)
  * press  Q or close window    -> torque off, quit

Usage:
  ~/miniforge3/bin/python tools/servo_demo.py PORT [ID] [--baud 115200]
  e.g. ~/miniforge3/bin/python tools/servo_demo.py /dev/cu.usbmodem14103 1
"""
import sys, time, math, argparse, threading, collections
import serial

READ, WRITE = 0x02, 0x03
R_TORQUE, R_ACCEL, R_GOAL, R_SPEED, R_POS = 40, 41, 42, 46, 56


def sm_dec(v, b): return -(v & ((1 << b) - 1)) if v & (1 << b) else v
def sm_enc(v, b): return ((-v) | (1 << b)) if v < 0 else v


class Bus:
    """Serial access serialized behind a lock (GUI thread + IO thread share it)."""
    def __init__(self, port, baud):
        self.s = serial.Serial(port, baud, timeout=0.02)
        self.lock = threading.Lock()

    def _pkt(self, sid, inst, p=b""):
        body = bytes([sid, len(p) + 2, inst]) + bytes(p)
        return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])

    def xfer(self, sid, inst, p=b"", to=0.03):
        pkt = self._pkt(sid, inst, p)
        with self.lock:
            self.s.reset_input_buffer()
            self.s.write(pkt)
            self.s.flush()
            buf = b""
            t0 = time.time()
            while time.time() - t0 < to:
                buf += self.s.read(64)
                if buf.startswith(pkt):
                    buf = buf[len(pkt):]
                i = buf.find(b"\xff\xff")
                if i >= 0 and len(buf) >= i + 4:
                    ln = buf[i + 3]
                    if len(buf) >= i + 4 + ln:
                        fr = buf[i + 2:i + 4 + ln]
                        if ((~sum(fr[:-1])) & 0xFF) != fr[-1]:
                            return None
                        return fr[0], fr[2], bytes(fr[3:-1])
            return None

    def read(self, sid, addr, n):
        r = self.xfer(sid, READ, bytes([addr, n]))
        return r[2] if r else None

    def write(self, sid, addr, d):
        self.xfer(sid, WRITE, bytes([addr]) + bytes(d))

    def w16(self, sid, addr, v):
        self.write(sid, addr, [v & 0xFF, v >> 8 & 0xFF])


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("id", nargs="?", type=int, default=1)
    ap.add_argument("--baud", type=int, default=115200)
    a = ap.parse_args()

    import numpy as np
    import matplotlib.pyplot as plt
    from matplotlib.widgets import Slider
    from matplotlib.patches import Circle

    b = Bus(a.port, a.baud)
    sid = a.id

    blk = b.read(sid, R_POS, 11)
    if blk is None:
        print("no reply from ID %d on %s (use the STS port, not the console)" % (sid, a.port))
        sys.exit(1)
    pos0 = blk[0] | blk[1] << 8

    # shared control state (GUI thread writes, IO thread reads)
    state = {"goal": pos0, "speed": 500, "spin": False, "run": True,
             "pos": pos0, "load": 0, "t0": time.time()}
    b.w16(sid, R_SPEED, state["speed"])
    b.write(sid, R_ACCEL, [20])
    b.w16(sid, R_GOAL, sm_enc(state["goal"], 15))
    b.write(sid, R_TORQUE, [1])

    # history for the strip chart
    N = 300
    T = collections.deque(maxlen=N)
    G = collections.deque(maxlen=N)
    P = collections.deque(maxlen=N)

    def io_loop():
        spin_phase = 0.0
        last = time.time()
        while state["run"]:
            now = time.time()
            if state["spin"]:
                dt = now - last
                spin_phase += dt
                # smooth sine sweep, +-900 counts (~80 deg), ~5 s period. Peak target
                # speed ~= 900 * (2pi/5) ~= 1130 counts/s; keep chase speed >= that so
                # the shaft tracks the sine instead of lagging it.
                w = 2 * math.pi / 8.0        # 8 s period: tight tracking, reads as a crisp sweep
                g = int(state["spin_center"] + 900 * math.sin(spin_phase * w))
                state["goal"] = max(150, min(3945, g))   # stay inside one rev: no 0/4096 wrap
                if state["speed"] < 1300:
                    state["speed"] = 1300
                    b.w16(sid, R_SPEED, 1300)
            last = now
            b.w16(sid, R_GOAL, sm_enc(int(state["goal"]) & 0x7FFF if state["goal"] >= 0 else state["goal"], 15))
            d = b.read(sid, R_POS, 11)
            if d:
                state["pos"] = sm_dec(d[0] | d[1] << 8, 15)
                state["load"] = sm_dec(d[4] | d[5] << 8, 10)
            time.sleep(0.01)

    th = threading.Thread(target=io_loop, daemon=True)
    th.start()

    # ---------- figure ----------
    plt.rcParams["toolbar"] = "none"
    fig = plt.figure(figsize=(12, 6))
    fig.suptitle("step_servo live demo  —  drag the dial to aim  |  S spin  |  C center  |  space hold  |  Q quit",
                 fontsize=11)
    ax_dial = fig.add_axes([0.03, 0.12, 0.42, 0.78], projection="polar")
    ax_trk = fig.add_axes([0.52, 0.30, 0.45, 0.60])
    ax_sld = fig.add_axes([0.52, 0.12, 0.45, 0.04])

    # dial: 0..4096 counts -> 0..2pi, 0 at top, clockwise (like a gauge)
    def c2a(counts):
        return math.pi / 2 - (counts % 4096) / 4096.0 * 2 * math.pi
    ax_dial.set_theta_zero_location("N")
    ax_dial.set_theta_direction(-1)
    ax_dial.set_rticks([])
    ax_dial.set_thetagrids(range(0, 360, 30))
    ax_dial.set_ylim(0, 1)
    ax_dial.set_title("shaft dial", pad=14)
    (goal_line,) = ax_dial.plot([c2a(state["goal"])] * 2, [0, 0.95], color="tab:orange", lw=2.5, label="target")
    (pos_line,) = ax_dial.plot([c2a(state["pos"])] * 2, [0, 0.82], color="tab:blue", lw=4, label="shaft")
    pos_dot = ax_dial.plot([c2a(state["pos"])], [0.82], "o", color="tab:blue", ms=10)[0]
    ax_dial.legend(loc="lower center", bbox_to_anchor=(0.5, -0.12), ncol=2, frameon=False)

    (ln_g,) = ax_trk.plot([], [], color="tab:orange", lw=1.6, label="target")
    (ln_p,) = ax_trk.plot([], [], color="tab:blue", lw=1.6, label="shaft")
    ax_trk.set_ylabel("angle (counts, 4096 = 1 rev)")
    ax_trk.set_xlabel("time (s)")
    ax_trk.grid(alpha=0.3)
    ax_trk.legend(loc="upper right", frameon=False)
    err_txt = ax_trk.text(0.01, 0.97, "", transform=ax_trk.transAxes, va="top",
                          fontfamily="monospace", fontsize=10)

    sld = Slider(ax_sld, "chase speed", 100, 2500, valinit=state["speed"], valstep=50)

    def on_speed(v):
        state["speed"] = int(v)
        b.w16(sid, R_SPEED, state["speed"])
    sld.on_changed(on_speed)

    def on_click(event):
        if event.inaxes is ax_dial and event.xdata is not None:
            # polar: event.xdata is theta. invert c2a
            theta = event.xdata
            counts = int(((math.pi / 2 - theta) % (2 * math.pi)) / (2 * math.pi) * 4096)
            # single-rev frame (0..4095): the demo aims within one turn, no wrap math
            state["goal"] = max(0, min(4095, counts))
            state["spin"] = False
    fig.canvas.mpl_connect("button_press_event", on_click)
    fig.canvas.mpl_connect("motion_notify_event",
                           lambda e: on_click(e) if (e.button and e.inaxes is ax_dial) else None)

    def on_key(event):
        if event.key in ("q", "escape"):
            state["run"] = False
            plt.close(fig)
        elif event.key == "s":
            state["spin_center"] = 2048        # mid-rev so the +-900 sweep never crosses 0/4096
            state["spin"] = True
        elif event.key == "c":
            state["goal"] = int(state["pos"])
            state["spin"] = False
        elif event.key == " ":
            state["goal"] = int(state["pos"])
            state["spin"] = False
    fig.canvas.mpl_connect("key_press_event", on_key)

    try:
        while state["run"] and plt.fignum_exists(fig.number):
            now = time.time() - state["t0"]
            g, p, ld = state["goal"], state["pos"], state["load"]
            T.append(now); G.append(g); P.append(p)
            goal_line.set_data([c2a(g)] * 2, [0, 0.95])
            pos_line.set_data([c2a(p)] * 2, [0, 0.82])
            pos_dot.set_data([c2a(p)], [0.82])
            xs = list(T)
            ln_g.set_data(xs, list(G)); ln_p.set_data(xs, list(P))
            if xs:
                ax_trk.set_xlim(max(0, now - 8), max(8, now))
                allv = list(G) + list(P)
                lo, hi = min(allv), max(allv)
                pad = max(200, (hi - lo) * 0.15)
                ax_trk.set_ylim(lo - pad, hi + pad)
            err = p - g
            err_txt.set_text("target=%5d  shaft=%5d  err=%+4d (%.1f deg)  load=%+4d  %s"
                             % (g, p, err, err * 360.0 / 4096.0, ld,
                                "SPIN" if state["spin"] else "track"))
            fig.canvas.draw_idle(); fig.canvas.flush_events()
            plt.pause(0.03)
    except Exception:
        pass
    finally:
        state["run"] = False
        time.sleep(0.05)
        try:
            b.write(sid, R_TORQUE, [0])
            print("torque off. demo done.")
        except Exception:
            pass


if __name__ == "__main__":
    main()
