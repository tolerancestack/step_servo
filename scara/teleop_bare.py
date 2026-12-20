#!/usr/bin/env python3
"""teleop_bare.py — minimal X/Y teleop of the Push-T SCARA. No LeRobot, no camera.

Strips everything that isn't "read stick -> IK -> write two Goal_Position regs":
  - NO LeRobot / FeetechMotorsBus (raw pyserial packets, the sts_cli.py layer)
  - NO camera, NO dataset, NO preview window, NO background saver threads
  - one SYNC_WRITE of both goals per control tick; Present_Position read only
    every --read-every ticks (for the FK readout + the lead guard)

Purpose: find out how fast the control loop can actually run on this laptop, and
whether the lag/jitter is the host rate or the mechanics. Prints achieved Hz.

  # two boards, one USB STS port each:
  python teleop_bare.py --port shoulder=/dev/cu.usbmodem14103,elbow=/dev/cu.usbmodem14203
  # one bus adapter (daisy chain):
  python teleop_bare.py --port /dev/cu.usbmodemXXX
  # sim_pty (two virtual servos): see --baud note; sim is one board per pty

Controller (8BitDo Ultimate 2C, same map as the other scripts):
  left stick = move pusher     A (btn 0) = go to table centre
  btn 12 = torque on/off       Ctrl-C = quit (torque off)

This is a throwaway diagnostic. The real pipeline stays in record.py/robot.py.
"""
from __future__ import annotations

import argparse
import math
import sys
import time

import serial

from kinematics import (ScaraGeometry, angle_to_counts, counts_to_angle, fk,
                        safe_target)

# ---- controller map (copied from common.py so we don't import it -> no LeRobot) ----
AXIS_LX, AXIS_LY = 0, 1
BTN_A, BTN_TORQUE = 0, 12
DEADZONE = 0.08

# ---- STS3215 registers (from sts_cli.py) ----
PING, READ, WRITE, SYNC_WRITE = 0x01, 0x02, 0x03, 0x83
R_ID, R_TORQUE, R_ACCEL, R_GOAL, R_SPEED, R_LOCK = 5, 40, 41, 42, 46, 55
R_POS = 56
IDS = {"shoulder": 1, "elbow": 2}
JOINTS = ("shoulder", "elbow")


def sm_encode(v, bit):
    return ((-v) | (1 << bit)) if v < 0 else v


class Bus:
    """Raw STS3215 over one serial port. Minimal: no retries, short timeouts."""

    def __init__(self, port, baud):
        self.s = serial.Serial(port, baud, timeout=0.01)

    def _pkt(self, sid, inst, params=b""):
        body = bytes([sid, len(params) + 2, inst]) + bytes(params)
        return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])

    def xfer(self, sid, inst, params=b"", expect=True, timeout=0.02):
        pkt = self._pkt(sid, inst, params)
        self.s.reset_input_buffer()
        self.s.write(pkt)
        self.s.flush()
        if not expect:
            return None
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
                    return fr[0], fr[2], bytes(fr[3:-1])
        return None

    def write(self, sid, addr, data):
        self.xfer(sid, WRITE, bytes([addr]) + bytes(data))

    def write_noreply(self, sid, addr, data):
        """Fire-and-forget WRITE: don't wait for the status packet. Shaves the
        reply round-trip off every goal write (the dominant per-tick cost)."""
        self.s.write(self._pkt(sid, WRITE, bytes([addr]) + bytes(data)))
        self.s.flush()

    def read(self, sid, addr, n):
        r = self.xfer(sid, READ, bytes([addr, n]))
        return r[2] if r else None

    def ping(self, sid):
        return self.xfer(sid, PING, timeout=0.02) is not None


def build_sync_write_goal(goals_by_id):
    """One SYNC_WRITE packet setting Goal_Position (2 bytes) on several IDs.
    params = [addr, len_per_servo, id, lo, hi, id, lo, hi, ...]. Broadcast (0xFE)."""
    params = bytes([R_GOAL, 2])
    for sid, pos in goals_by_id.items():
        v = sm_encode(pos, 15)
        params += bytes([sid, v & 0xFF, (v >> 8) & 0xFF])
    body = bytes([0xFE, len(params) + 2, SYNC_WRITE]) + params
    return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True,
                    help="one port (bus adapter) or 'shoulder=PORT,elbow=PORT'")
    ap.add_argument("--baud", type=int, default=1_000_000)
    ap.add_argument("--hz", type=int, default=100, help="control rate target")
    ap.add_argument("--read-every", type=int, default=5,
                    help="read Present_Position every N ticks (0 = open-loop, never read)")
    ap.add_argument("--max-speed", type=float, default=150.0, help="pusher mm/s at full stick")
    ap.add_argument("--max-lead", type=int, default=250, help="refuse a goal this far from the joint")
    ap.add_argument("--center", type=float, nargs=2, default=(197.0, -36.0), metavar=("X", "Y"))
    ap.add_argument("--accel", type=int, default=30, help="Acceleration reg (x100 counts/s^2)")
    ap.add_argument("--goal-speed", type=int, default=600, help="Goal_Speed reg (counts/s)")
    ap.add_argument("--torque-limit", type=int, default=1000)
    ap.add_argument("--path", choices=("circle", "square"), default=None,
                    help="drive a canned path instead of the controller (no pygame; "
                         "good for the sim and for measuring loop rate + smoothness)")
    ap.add_argument("--path-radius", type=float, default=40.0, help="--path circle/square size, mm")
    ap.add_argument("--path-period", type=float, default=6.0, help="seconds per lap")
    ap.add_argument("--log", default=None, help="per-tick CSV: t, target xy, goals, measured counts, guard")
    ap.add_argument("--keep-going", action="store_true",
                    help="old behaviour: on a lead-guard trip hold and continue. Default: any trip, or "
                         "3 missed reads in a row, CUTS TORQUE on both joints and exits (2026-11-14: the "
                         "hold-and-continue path left both boards thrashing stop to stop)")
    ap.add_argument("--duration", type=float, default=0.0, help="stop after this many seconds (0 = until Ctrl-C)")
    ap.add_argument("--approach", type=float, default=3.0,
                    help="--path mode: seconds to ease from the current pose to the path start "
                         "(avoids a big first-tick jump the lead guard would refuse)")
    a = ap.parse_args()

    import json
    from pathlib import Path
    calp = Path(__file__).resolve().parent / "scara_calibration.json"
    if not calp.exists():
        sys.exit("no scara_calibration.json — run calibrate.py first")
    cal = json.loads(calp.read_text())
    sign = cal["sign"]
    g = ScaraGeometry(**{k: v for k, v in cal["geometry"].items()})

    # ---- serial: one Bus per distinct port ----
    if "=" in a.port:
        ports = dict(kv.split("=", 1) for kv in a.port.split(","))
    else:
        ports = {j: a.port for j in JOINTS}
    bus_by_port = {}
    for p in set(ports.values()):
        bus_by_port[p] = Bus(p, a.baud)
    joint_bus = {j: bus_by_port[ports[j]] for j in JOINTS}
    shared = len(bus_by_port) == 1
    print(f"ports: {ports}  ({'shared bus' if shared else 'one board each'})")

    # ---- input source: controller, or a canned path (no pygame) ----
    js = None
    if a.path is None:
        import pygame
        pygame.init()
        pygame.joystick.init()
        if pygame.joystick.get_count() == 0:
            sys.exit("no controller — pair the 8BitDo, or use --path circle")
        js = pygame.joystick.Joystick(0)
        js.init()
        print("controller:", js.get_name())
    else:
        print(f"path mode: {a.path} r={a.path_radius}mm period={a.path_period}s (no controller)")

    def deadzone(v):
        return 0.0 if abs(v) < DEADZONE else (abs(v) - DEADZONE) / (1 - DEADZONE) * (1 if v > 0 else -1)

    def read_counts():
        out = {}
        for j in JOINTS:
            d = joint_bus[j].read(IDS[j], R_POS, 2)
            if d:
                out[j] = d[0] | d[1] << 8
        return out

    def write_goals(goals):
        """Goals by joint -> wire. SYNC_WRITE if the bus is shared; else one
        fire-and-forget WRITE per board (parallel-ish, no reply wait)."""
        if shared:
            bus = next(iter(bus_by_port.values()))
            bus.s.write(build_sync_write_goal({IDS[j]: goals[j] for j in JOINTS}))
            bus.s.flush()
        else:
            for j in JOINTS:
                joint_bus[j].write_noreply(IDS[j], R_GOAL, [goals[j] & 0xFF, (goals[j] >> 8) & 0xFF])

    def present_xy(counts):
        q1 = counts_to_angle(counts["shoulder"], sign["shoulder"])
        q2 = counts_to_angle(counts["elbow"], sign["elbow"])
        return fk(g, q1, q2)

    # ---- configure both servos: torque limit, accel, speed ----
    for j in JOINTS:
        b, sid = joint_bus[j], IDS[j]
        b.write(sid, R_LOCK, [0])
        b.write(sid, R_TORQUE, [0])
        b.write(sid, R_ACCEL, [a.accel])
        b.write(sid, R_SPEED, [a.goal_speed & 0xFF, (a.goal_speed >> 8) & 0xFF])
        b.write(sid, 48, [a.torque_limit & 0xFF, (a.torque_limit >> 8) & 0xFF])  # Torque_Limit

    counts = read_counts()
    if len(counts) < 2:
        sys.exit(f"could not read both joints (got {counts}). Check ports/IDs/power.")
    # engage: keep the elbow bent the way it is now, hold current pose
    q2 = counts_to_angle(counts["elbow"], sign["elbow"])
    if abs(q2) > math.radians(3):
        g.elbow_sign = 1 if q2 > 0 else -1
    target = present_xy(counts)
    for j in JOINTS:
        joint_bus[j].write(IDS[j], R_GOAL,
                           [counts[j] & 0xFF, (counts[j] >> 8) & 0xFF])
        joint_bus[j].write(IDS[j], R_TORQUE, [1])
    torque_on = True
    print(f"engaged at x={target[0]:.1f} y={target[1]:.1f}. btn {BTN_TORQUE}=torque, "
          f"A=centre, Ctrl-C=quit. target {a.hz} Hz")

    dt = 1.0 / a.hz
    prev_t, prev_a = False, False
    tick = 0
    guard_trips = 0
    missed_reads = 0
    # rolling loop-rate meter
    win_t0, win_n = time.monotonic(), 0
    last_report = win_t0
    last_counts = counts

    t_start = time.monotonic()
    approach_from = target   # path mode eases from the engaged pose to the lap start
    logw = None
    if a.log:
        import csv
        log_f = open(a.log, "w", newline="")
        logw = csv.writer(log_f)
        logw.writerow(["t", "tx", "ty", "goal_sh", "goal_el", "pos_sh", "pos_el", "guard"])
    try:
        while True:
            t0 = time.monotonic()
            if js is not None:
                pygame.event.pump()
                bt = bool(js.get_button(BTN_TORQUE))
                ba = bool(js.get_button(BTN_A))
                if bt and not prev_t:
                    torque_on = not torque_on
                    for j in JOINTS:
                        joint_bus[j].write(IDS[j], R_TORQUE, [1 if torque_on else 0])
                    if torque_on:
                        last_counts = read_counts() or last_counts
                        target = present_xy(last_counts)
                    print("torque", "ON" if torque_on else "off")
                prev_t = bt
                lx = deadzone(js.get_axis(AXIS_LX))
                ly = deadzone(js.get_axis(AXIS_LY))
                # stick UP (-ly) = +x, stick RIGHT (lx) = -y (matches common.stick_to_table rot 0)
                vx, vy = -ly, -lx
                if torque_on and ba and not prev_a:
                    target = tuple(a.center)
                prev_a = ba
            else:
                vx = vy = 0.0   # path mode sets an absolute target below

            if torque_on:
                if js is None:
                    def path_point(phase):
                        if a.path == "circle":
                            return (a.center[0] + a.path_radius * math.cos(phase),
                                    a.center[1] + a.path_radius * math.sin(phase))
                        seg = (phase / (math.pi / 2)) % 4   # square: march corners
                        corners = [(1, 1), (-1, 1), (-1, -1), (1, -1)]
                        i0 = int(seg); i1 = (i0 + 1) % 4; f = seg - i0
                        cx = corners[i0][0] + (corners[i1][0] - corners[i0][0]) * f
                        cy = corners[i0][1] + (corners[i1][1] - corners[i0][1]) * f
                        return (a.center[0] + a.path_radius * cx, a.center[1] + a.path_radius * cy)
                    elapsed = t0 - t_start
                    p0 = path_point(0.0)              # where the lap begins
                    if elapsed < a.approach:
                        # ease from the engaged pose to the path start (cosine blend)
                        s = 0.5 - 0.5 * math.cos(math.pi * elapsed / a.approach)
                        tx = approach_from[0] + (p0[0] - approach_from[0]) * s
                        ty = approach_from[1] + (p0[1] - approach_from[1]) * s
                    else:
                        ph = 2 * math.pi * ((elapsed - a.approach) / a.path_period)
                        tx, ty = path_point(ph)
                else:
                    tx = target[0] + vx * a.max_speed * dt
                    ty = target[1] + vy * a.max_speed * dt
                x, y, q1, q2 = safe_target(g, tx, ty, target)
                goals = {"shoulder": angle_to_counts(q1, sign["shoulder"]),
                         "elbow": angle_to_counts(q2, sign["elbow"])}

                # lead guard + FK readout: only when we actually read this tick
                do_read = a.read_every and (tick % a.read_every == 0)
                if do_read:
                    now = read_counts()
                    if len(now) < 2:
                        missed_reads += 1
                        if missed_reads >= 3 and not a.keep_going:
                            print(f"ABORT: {missed_reads} missed reads in a row -> torque off"); break
                    else:
                        missed_reads = 0
                    if len(now) == 2:
                        last_counts = now
                        lead = {j: goals[j] - now[j] for j in JOINTS}
                        if any(abs(v) > a.max_lead for v in lead.values()):
                            guard_trips += 1
                            if logw is not None:
                                logw.writerow([f"{t0 - t_start:.3f}", f"{x:.1f}", f"{y:.1f}", goals["shoulder"],
                                               goals["elbow"], now["shoulder"], now["elbow"], guard_trips])
                            if not a.keep_going:
                                print(f"ABORT: lead guard {lead} > {a.max_lead} -> torque off"); break
                            # refuse: hold where the joints are, resync target
                            write_goals(now)
                            target = present_xy(now)
                            tick += 1
                            win_n += 1
                            _sleep(dt, t0)
                            continue
                write_goals(goals)
                target = (x, y)
                if logw is not None and do_read:
                    logw.writerow([f"{t0 - t_start:.3f}", f"{x:.1f}", f"{y:.1f}", goals["shoulder"],
                                   goals["elbow"], last_counts["shoulder"], last_counts["elbow"], guard_trips])

            tick += 1
            win_n += 1
            if a.duration and t0 - t_start >= a.duration:
                print("duration reached")
                break
            # report achieved loop rate + state once a second
            now_t = time.monotonic()
            if now_t - last_report >= 1.0:
                hz = win_n / (now_t - win_t0)
                px, py = present_xy(last_counts)
                print(f"loop {hz:5.1f} Hz  target x={target[0]:6.1f} y={target[1]:6.1f}  "
                      f"pos x={px:6.1f} y={py:6.1f}  guard={guard_trips}  "
                      f"torque={'on' if torque_on else 'off'}")
                win_t0, win_n, last_report = now_t, 0, now_t

            _sleep(dt, t0)
    except KeyboardInterrupt:
        print("\nstopping")
    finally:
        if logw is not None:
            log_f.close()
        for _ in range(3):                      # torque off BOTH joints, retried (a thrashing bus can drop one)
            for j in JOINTS:
                try:
                    joint_bus[j].write(IDS[j], R_TORQUE, [0])
                except Exception:
                    pass
        print("torque off (both joints)")
        if js is not None:
            import pygame
            pygame.quit()


def _sleep(dt, t0):
    slack = dt - (time.monotonic() - t0)
    if slack > 0:
        time.sleep(slack)


if __name__ == "__main__":
    main()
