#!/usr/bin/env python3
"""live_hold.py — real-time strip chart of a step_servo position hold, for
manually disturbing the shaft and watching the closed loop fight back and return.

Streams Present_Position, Goal_Position, Present_Load and the status byte over a
board's "step_servo STS" USB port (or a TTL bus adapter) at ~40 Hz and scrolls
three stacked plots:

  1. Position error  = present - goal, in encoder counts (4096 = 1 rev, ~0.088 deg)
  2. Following load   = register 60, +-1000 = +-1 full step of lag  (how hard it pushes)
  3. Status / fault   = red band whenever a fault bit is set (e.g. 0x20 overload = stalled)

Usage:
  python tools/live_hold.py PORT ID [--goal POS] [--window SECONDS] [--no-enable] [--log [FILE]]

  PORT        e.g. /dev/cu.usbmodem14103  (the STS port, NOT the console)
  ID          servo id (default 1)
  --goal POS  move to POS and hold there; default = hold wherever the shaft is now
  --window S  seconds of history on screen (default 15)
  --no-enable don't touch torque; just watch (use if you enabled it yourself)
  --log[=F]   log every sample to CSV. No name -> media/holdtest/hold_<id>_<ts>.csv

Torque is turned OFF on exit (Ctrl-C or closing the window) so the shaft goes limp.

CSV columns: t_s, pos, goal, err, load, speed, status, fault (fault = status bits
masked to the error bits; voltage=1 angle=2 overheat=4 current=8 overload=0x20).

This polls over USB at ~40 Hz. The real control loop runs at 2 kHz on the board;
the plot shows the disturbance/recovery envelope faithfully but will alias a
transient shorter than ~25 ms. Hand disturbances are far slower, so that's fine.
"""
import sys
import time
import argparse
import collections
import serial

PING, READ, WRITE = 0x01, 0x02, 0x03
R_TORQUE, R_GOAL = 40, 42
R_POS = 56  # present pos..moving block starts here


def sm_decode(v, bit):
    return -(v & ((1 << bit) - 1)) if v & (1 << bit) else v


def sm_encode(v, bit):
    return ((-v) | (1 << bit)) if v < 0 else v


class Bus:
    def __init__(self, port, baud):
        self.s = serial.Serial(port, baud, timeout=0.02)

    def _pkt(self, sid, inst, params=b""):
        body = bytes([sid, len(params) + 2, inst]) + bytes(params)
        return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])

    def xfer(self, sid, inst, params=b"", timeout=0.04):
        pkt = self._pkt(sid, inst, params)
        self.s.reset_input_buffer()
        self.s.write(pkt)
        self.s.flush()
        buf = b""
        t0 = time.time()
        while time.time() - t0 < timeout:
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

    def write(self, sid, addr, data):
        self.xfer(sid, WRITE, bytes([addr]) + bytes(data))

    def u16(self, sid, addr):
        d = self.read(sid, addr, 2)
        return (d[0] | d[1] << 8) if d else None


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("id", nargs="?", type=int, default=1)
    ap.add_argument("--goal", type=int, default=None)
    ap.add_argument("--window", type=float, default=15.0)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--no-enable", action="store_true")
    ap.add_argument("--log", nargs="?", const="", default=None,
                    help="CSV log path; bare --log auto-names under media/holdtest/")
    a = ap.parse_args()

    import os
    import csv
    import datetime
    import matplotlib.pyplot as plt

    logf = None
    logw = None
    if a.log is not None:
        path = a.log
        if not path:
            ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            d = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                             "..", "media", "holdtest")
            os.makedirs(d, exist_ok=True)
            path = os.path.join(d, "hold_%d_%s.csv" % (a.id, ts))
        logf = open(path, "w", newline="")
        logw = csv.writer(logf)
        logw.writerow(["t_s", "pos", "goal", "err", "load", "speed", "status", "fault"])
        print("logging to %s" % os.path.realpath(path))

    b = Bus(a.port, a.baud)
    sid = a.id

    # confirm the board is there
    blk = b.read(sid, R_POS, 11)
    if blk is None:
        print("no reply from ID %d on %s — wrong port? (use the STS port, not the console)"
              % (sid, a.port))
        sys.exit(1)

    if not a.no_enable:
        if a.goal is None:
            pos = blk[0] | blk[1] << 8
            goal = pos
            print("holding at the current shaft position: %d" % goal)
        else:
            goal = a.goal
            print("moving to and holding %d" % goal)
        b.write(sid, R_GOAL, [sm_encode(goal, 15) & 0xFF, sm_encode(goal, 15) >> 8 & 0xFF])
        b.write(sid, R_TORQUE, [1])
    else:
        print("watch-only (torque not touched)")

    win = a.window
    T = collections.deque()
    ERR = collections.deque()
    LOAD = collections.deque()
    FAULT = collections.deque()

    plt.ion()
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 7), sharex=True,
                                        gridspec_kw={"height_ratios": [3, 2, 0.6]})
    fig.suptitle("step_servo ID %d — position hold under disturbance "
                 "(shove the shaft, watch it return)" % sid)
    (ln_err,) = ax1.plot([], [], lw=1.5, color="tab:blue")
    ax1.axhline(0, color="gray", lw=0.8, ls="--")
    ax1.set_ylabel("position error\n(counts; 4096 = 1 rev)")
    ax1.grid(alpha=0.3)
    (ln_load,) = ax2.plot([], [], lw=1.2, color="tab:red")
    ax2.axhline(0, color="gray", lw=0.8, ls="--")
    ax2.set_ylabel("load\n(+-1000 = +-1 full step)")
    ax2.grid(alpha=0.3)
    ax3.set_ylabel("fault")
    ax3.set_yticks([])
    ax3.set_xlabel("time (s)")
    txt = ax1.text(0.01, 0.95, "", transform=ax1.transAxes, va="top",
                   fontfamily="monospace", fontsize=9)

    peak_err = 0
    peak_load = 0
    fault_latch = 0
    t0 = time.time()
    fault_spans = []
    in_fault = None

    try:
        while plt.fignum_exists(fig.number):
            d = b.read(sid, R_POS, 11)
            now = time.time() - t0
            if d is None:
                continue
            pos = sm_decode(d[0] | d[1] << 8, 15)
            speed = sm_decode(d[2] | d[3] << 8, 15)
            load = sm_decode(d[4] | d[5] << 8, 10)
            st = d[9]
            g = b.u16(sid, R_GOAL)
            goal = sm_decode(g, 15) if g is not None else 0
            err = pos - goal
            fault_bits = st & 0x2F  # voltage|angle|overheat|current|overload

            if logw is not None:
                logw.writerow(["%.4f" % now, pos, goal, err, load, speed, st, fault_bits])

            T.append(now); ERR.append(err); LOAD.append(load); FAULT.append(st)
            while T and now - T[0] > win:
                T.popleft(); ERR.popleft(); LOAD.popleft(); FAULT.popleft()

            if abs(err) > abs(peak_err):
                peak_err = err
            if abs(load) > abs(peak_load):
                peak_load = load
            fault_latch |= st

            # fault shading
            faulted = (st & ~0x00) != 0
            if faulted and in_fault is None:
                in_fault = now
            elif not faulted and in_fault is not None:
                fault_spans.append((in_fault, now)); in_fault = None

            xs = list(T)
            ln_err.set_data(xs, list(ERR))
            ln_load.set_data(xs, list(LOAD))
            x_hi = max(now, win)
            ax1.set_xlim(x_hi - win, x_hi)
            ax1.relim(); ax1.autoscale_view(scalex=False)
            ax2.relim(); ax2.autoscale_view(scalex=False)

            # redraw fault bands
            for coll in list(ax3.collections):
                coll.remove()
            spans = fault_spans + ([(in_fault, now)] if in_fault is not None else [])
            for (s0, s1) in spans:
                ax3.axvspan(s0, s1, color="red", alpha=0.6)
            ax3.set_xlim(x_hi - win, x_hi)

            txt.set_text(
                "err=%+5d  load=%+5d  status=0x%02X%s\n"
                "peak err=%+5d (%.1f deg)  peak load=%+5d  seen faults=0x%02X"
                % (err, load, st, "  <-- FAULT" if faulted else "",
                   peak_err, peak_err * 360.0 / 4096.0, peak_load, fault_latch))
            fig.canvas.draw_idle()
            fig.canvas.flush_events()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            b.write(sid, R_TORQUE, [0])
            print("\ntorque off. peak err=%+d (%.1f deg), peak load=%+d, faults seen=0x%02X"
                  % (peak_err, peak_err * 360.0 / 4096.0, peak_load, fault_latch))
        except Exception:
            pass
        if logf is not None:
            logf.close()


if __name__ == "__main__":
    main()
