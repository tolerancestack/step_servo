#!/usr/bin/env python3
"""Stream a sine Goal_Position to ONE joint over the bus, to A/B the firmware's stream
smoothing (Stream_Interp, reg 73) by eye and by log.

    python3 scara/stream_axis.py --port /dev/cu.usbmodemXXXX --id 2 --mode playout \
        --timing jittered --rate 40 --amp 140 --freq 0.17 --duration 20 --log /tmp/elbow_playout.csv

--mode      reg 73:  off (0, plan-and-stop each goal) | linear (1, the old segments)
                     | playout (2, jitter buffer) | keep (leave the board's value)
--timing    steady   : precise deadline timing (sleep, then busy-wait the last 1.5 ms)
            jittered : the host timing measured on the slow Mac on 2026-11-22: gaps
                       N(1/rate, 6 ms) plus a stall of 100-182 ms about every --stall-every s
--clock     send  : the path is sampled when each goal is sent (scara/teleop_bare.py does this)
            grid  : goal k is path(k / rate) however late it is sent (a fixed-rate policy loop)
--stamp     also write the opt-in Stream_Stamp (reg 236, 100 us units) to every board (broadcast)
            before each goal. Only mode playout reads it.

The path is  centre + amp * sin(2 pi f t)  with a one-cycle raised-cosine entry, centre = where the
shaft is when the script starts (joint units, 4096/rev). Goals outside the board's
Min/Max_Angle_Limit are refused before torque is ever enabled. Torque is cut on exit, Ctrl-C and
any error (also on a following error above --max-lead). Reg 73 is put back as found.

Raw pyserial, no LeRobot. NEVER leave this running unattended: it moves the joint.
"""
import argparse
import csv
import math
import random
import sys
import time

R_MIN_LIMIT, R_MAX_LIMIT = 9, 11
R_TORQUE, R_ACCEL, R_GOAL, R_SPEED = 40, 41, 42, 46
R_LOCK, R_POS = 55, 56
R_STREAM_INTERP = 73
R_STREAM_STAMP = 236
BROADCAST = 0xFE
PING, READ, WRITE = 0x01, 0x02, 0x03
MODES = {"off": 0, "linear": 1, "playout": 2}


def sm_encode(v, bit):
    return ((-v) | (1 << bit)) if v < 0 else v


def sm_decode(v, bit):
    return -(v & ~(1 << bit)) if v & (1 << bit) else v


class Bus:
    """Raw STS packets over one serial port (same framing as teleop_bare.py / sts_cli.py)."""

    def __init__(self, port, baud):
        import serial
        self.s = serial.Serial(port, baud, timeout=0.01)

    @staticmethod
    def pkt(sid, inst, params=b""):
        body = bytes([sid, len(params) + 2, inst]) + bytes(params)
        return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])

    def xfer(self, sid, inst, params=b"", timeout=0.03, expect_len=None):
        # expect_len: only accept a reply from `sid` carrying exactly this many data bytes.
        # Goals go out with write_noreply(), but the board still ACKs them (Response_Level 1);
        # an ACK landing after reset_input_buffer() used to be taken as the READ reply (0 data
        # bytes) -> nearly every Present read failed (2026-11-29). Skip such frames.
        p = self.pkt(sid, inst, params)
        self.s.reset_input_buffer()
        self.s.write(p)
        self.s.flush()
        buf = b""
        t0 = time.time()
        while time.time() - t0 < timeout:
            buf += self.s.read(64)
            if buf.startswith(p):
                buf = buf[len(p):]
            while True:
                i = buf.find(b"\xff\xff")
                if i < 0 or len(buf) < i + 4:
                    break
                ln = buf[i + 3]
                if len(buf) < i + 4 + ln:
                    break
                fr = buf[i + 2:i + 4 + ln]
                buf = buf[i + 4 + ln:]
                data = bytes(fr[3:-1])
                if expect_len is None or (fr[0] == sid and len(data) == expect_len):
                    return fr[0], fr[2], data
        return None

    def read(self, sid, addr, n):
        r = self.xfer(sid, READ, bytes([addr, n]), expect_len=n)
        return r[2] if r else None

    def write(self, sid, addr, data):
        return self.xfer(sid, WRITE, bytes([addr]) + bytes(data))

    def write_noreply(self, sid, addr, data):
        self.s.write(self.pkt(sid, WRITE, bytes([addr]) + bytes(data)))
        self.s.flush()


def read_u16(bus, sid, addr):
    d = bus.read(sid, addr, 2)
    if not d or len(d) < 2:
        raise RuntimeError(f"no reply reading reg {addr} from ID {sid}")
    return d[0] | d[1] << 8


def path_pos(centre, amp, freq, t):
    ramp = 0.5 - 0.5 * math.cos(math.pi * min(1.0, t * freq))      # raised-cosine entry over one cycle
    return centre + amp * ramp * math.sin(2 * math.pi * freq * t)


def gen_schedule(rate, duration, timing, clock, sd_ms=6.0, stall_every=10.0, seed=1):
    """[(send_time_s, path_time_s)] for every goal. send_time is when the goal goes on the wire
    (relative to the start); path_time is the time the path is sampled at."""
    rng = random.Random(seed)
    T = 1.0 / rate
    out = []
    if timing == "steady":
        k = 0
        while k * T < duration:
            out.append((k * T, k * T))
            k += 1
        return out
    # jittered: gaps (send clock) or offsets on a grid (grid clock), plus occasional stalls
    next_stall = rng.expovariate(1.0 / stall_every) if stall_every > 0 else 1e9
    t = 0.0
    prev = -1.0
    k = 0
    while True:
        if clock == "send":
            if k > 0:
                t += max(0.004, T + rng.gauss(0.0, sd_ms * 1e-3))
            st = t
            if st >= next_stall:
                st += rng.uniform(0.100, 0.182)
                t = st
                next_stall = st + rng.expovariate(1.0 / stall_every)
            pt = st
        else:
            nominal = k * T
            st = max(0.0, nominal + rng.gauss(0.0, sd_ms * 1e-3 * 0.7071))
            if nominal >= next_stall:
                st += rng.uniform(0.100, 0.182)
                next_stall = nominal + rng.expovariate(1.0 / stall_every)
            st = max(st, prev + 0.002)
            pt = nominal
        if st >= duration:
            break
        out.append((st, pt))
        prev = st
        k += 1
    return out


def wait_until(t_abs):
    """Sleep most of the way, busy-wait the last 1.5 ms (the Mac's sleep() is ~1 ms coarse)."""
    while True:
        rem = t_abs - time.perf_counter()
        if rem <= 0:
            return
        if rem > 0.003:
            time.sleep(rem - 0.0015)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port of the bus adapter (or a board's USB STS port)")
    ap.add_argument("--baud", type=int, default=1_000_000)
    ap.add_argument("--id", type=int, required=True, help="servo ID to stream to")
    ap.add_argument("--mode", choices=("off", "linear", "playout", "keep"), default="keep", help="Stream_Interp (reg 73)")
    ap.add_argument("--timing", choices=("steady", "jittered"), default="steady")
    ap.add_argument("--clock", choices=("send", "grid"), default="send")
    ap.add_argument("--rate", type=float, default=40.0, help="goals per second")
    ap.add_argument("--amp", type=float, default=140.0, help="sine amplitude, joint units (counts)")
    ap.add_argument("--freq", type=float, default=0.17, help="sine frequency, Hz")
    ap.add_argument("--duration", type=float, default=20.0, help="seconds of streaming")
    ap.add_argument("--stall-every", type=float, default=10.0, help="jittered: mean seconds between stalls (0 = none)")
    ap.add_argument("--sd-ms", type=float, default=6.0, help="jittered: gap standard deviation, ms")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--stamp", action="store_true", help="write Stream_Stamp (reg 236) before each goal")
    ap.add_argument("--accel", type=int, default=30, help="Acceleration reg (x100 counts/s^2)")
    ap.add_argument("--goal-speed", type=int, default=600, help="Goal_Speed reg (counts/s)")
    ap.add_argument("--read-every", type=int, default=8, help="read Present_Position every N goals (0 = never); reads disturb timing")
    ap.add_argument("--max-lead", type=float, default=150.0, help="abort (torque off) if |present - goal| exceeds this, counts")
    ap.add_argument("--no-limit-check", action="store_true", help="allow Min=Max=0 angle limits (no firmware clamp known)")
    ap.add_argument("--log", default=None, help="CSV: t_send, t_path, goal, present, t_read, lateness_ms")
    ap.add_argument("--dry-run", action="store_true", help="print the goal schedule statistics, touch no hardware")
    a = ap.parse_args()

    sched = gen_schedule(a.rate, a.duration, a.timing, a.clock, a.sd_ms, a.stall_every, a.seed)
    gaps = [b[0] - x[0] for x, b in zip(sched, sched[1:])]
    if gaps:
        m = sum(gaps) / len(gaps)
        sd = (sum((g - m) ** 2 for g in gaps) / len(gaps)) ** 0.5
        print(f"schedule: {len(sched)} goals, gap mean {m * 1e3:.1f} ms sd {sd * 1e3:.1f} ms "
              f"max {max(gaps) * 1e3:.0f} ms, stalls(>90 ms) {sum(1 for g in gaps if g > 0.09)}")
    if a.dry_run:
        return
    if not a.port:
        sys.exit("--port is required (or use --dry-run)")
    if a.amp <= 0 or a.freq <= 0 or a.rate <= 0 or a.duration <= 0:
        sys.exit("amp, freq, rate and duration must be positive")

    bus = Bus(a.port, a.baud)
    sid = a.id
    old_mode = None
    logf = None
    try:
        if bus.xfer(sid, PING) is None:
            sys.exit(f"ID {sid} did not answer a ping")
        lo = read_u16(bus, sid, R_MIN_LIMIT)
        hi = read_u16(bus, sid, R_MAX_LIMIT)
        raw = read_u16(bus, sid, R_POS)
        centre = sm_decode(raw, 15)
        print(f"ID {sid}: present {centre}, angle limits {lo}..{hi}")
        if lo == 0 and hi == 0 and not a.no_limit_check:
            sys.exit("Min/Max_Angle_Limit are both 0 (no clamp): refusing. Set the limits, or pass --no-limit-check")
        if (lo or hi) and not (lo <= centre - a.amp and centre + a.amp <= hi):
            sys.exit(f"path {centre - a.amp:.0f}..{centre + a.amp:.0f} is outside the limits {lo}..{hi}: refusing, nothing was moved")
        peak = 2 * math.pi * a.freq * a.amp
        print(f"path: centre {centre} +-{a.amp:.0f} counts at {a.freq} Hz (peak speed {peak:.0f} counts/s), "
              f"{a.timing}/{a.clock} clock, {a.rate:.0f} Hz, mode {a.mode}{', stamped' if a.stamp else ''}")
        if peak > a.goal_speed:
            print(f"warning: peak speed {peak:.0f} > Goal_Speed {a.goal_speed}: the board will lag the path")
        old_mode = bus.read(sid, R_STREAM_INTERP, 1)
        if a.mode != "keep":
            bus.write(sid, R_STREAM_INTERP, [MODES[a.mode]])
        bus.write(sid, R_SPEED, [a.goal_speed & 0xFF, a.goal_speed >> 8])
        bus.write(sid, R_ACCEL, [a.accel])
        # goal = present first, so the enable holds where the shaft is
        g0 = sm_encode(centre, 15)
        bus.write(sid, R_GOAL, [g0 & 0xFF, g0 >> 8])
        bus.write(sid, R_TORQUE, [1])
        time.sleep(0.6)
        if a.log:
            logf = open(a.log, "w", newline="")
            lw = csv.writer(logf)
            lw.writerow(["t_send", "t_path", "goal", "present", "t_read", "lateness_ms"])
        else:
            lw = None
        t0 = time.perf_counter() + 0.1
        present_txt = ""
        for k, (st, pt) in enumerate(sched):
            wait_until(t0 + st)
            now = time.perf_counter() - t0
            goal = int(round(path_pos(centre, a.amp, a.freq, pt)))
            if lo or hi:
                if not (lo <= goal <= hi):
                    raise RuntimeError(f"goal {goal} outside the angle limits {lo}..{hi}: aborting")
            if a.stamp:
                stamp = int(round(pt * 10000.0)) & 0xFFFF
                bus.write_noreply(BROADCAST, R_STREAM_STAMP, [stamp & 0xFF, stamp >> 8])
            gv = sm_encode(goal, 15)
            bus.write_noreply(sid, R_GOAL, [gv & 0xFF, gv >> 8])
            present = ""
            t_read = ""
            if a.read_every and k % a.read_every == a.read_every - 1:
                d = bus.read(sid, R_POS, 2)
                if d and len(d) == 2:
                    present = sm_decode(d[0] | d[1] << 8, 15)
                    t_read = f"{time.perf_counter() - t0:.4f}"
                    present_txt = present
                    if abs(present - goal) > a.max_lead:
                        raise RuntimeError(f"following error {present - goal} > {a.max_lead}: aborting")
            if lw:
                lw.writerow([f"{now:.4f}", f"{pt:.4f}", goal, present, t_read, f"{(now - st) * 1e3:.2f}"])
            if k % int(max(1, a.rate)) == 0:
                print(f"  t={now:5.1f}s goal {goal:5d}  present {present_txt}")
        print("done")
    except KeyboardInterrupt:
        print("\nstopping")
    except Exception as e:                    # any error: fall through to the torque cut
        print(f"error: {e}")
    finally:
        if logf:
            logf.close()
        for _ in range(3):                    # retried: a thrashing bus can drop one
            try:
                bus.write(sid, R_TORQUE, [0])
            except Exception:
                pass
        if old_mode:
            try:
                bus.write(sid, R_STREAM_INTERP, [old_mode[0]])
            except Exception:
                pass
        print("torque off")


if __name__ == "__main__":
    main()
