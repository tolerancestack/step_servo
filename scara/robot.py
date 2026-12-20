"""robot.py — the 2-axis Push-T SCARA on step_servo boards, via LeRobot's Feetech driver.

Joints: shoulder (ID 1), elbow (ID 2). Each joint can sit on its own serial port
(two boards on their own USB "step_servo STS" ports, works before the SPOX bus
cables exist) or share one port (the daisy-chained bus through a USB-TTL adapter).

Calibration (once, torque off): put the arm STRAIGHT OUT along the table +x
direction, run `python calibrate.py`. That writes Homing_Offset so the straight
pose reads 2048 on both joints, detects each joint's direction by asking you to
turn it counter-clockwise (seen from above), sets firmware angle limits, and saves
everything to scara_calibration.json.
"""
from __future__ import annotations

import json
import os
import math
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus

from kinematics import ScaraGeometry, angle_to_counts, counts_to_angle, fk, safe_target

HERE = Path(__file__).resolve().parent
CAL_PATH = Path(os.environ["SCARA_CAL"]) if os.environ.get("SCARA_CAL") else HERE / "scara_calibration.json"   # SCARA_CAL: sim / test override
JOINTS = ("shoulder", "elbow")


FIELD_DAMP_ADDR = 74                               # step_servo vendor RAM register
STREAM_INTERP_ADDR = 73                            # step_servo vendor RAM register (see ScaraConfig.stream_interp)


@dataclass
class ScaraConfig:
    ports: dict[str, str]                          # joint -> serial port (may repeat)
    ids: dict[str, int] = field(default_factory=lambda: {"shoulder": 1, "elbow": 2})
    baud: int = 1_000_000                          # host side; use 115200 for sim_pty
    geometry: ScaraGeometry = field(default_factory=ScaraGeometry)
    torque_limit: int = 1000                       # 0..1000 -> 0..1 A RMS on step_servo
    # Per-goal motion limits. LeRobot's configure_motors() sets Acceleration 254
    # (~6 rev/s^2) and Goal_Speed 0 = max (0.75 rev/s): every 15 Hz teleop goal was
    # chased that hard and the shoulder (carrying the whole arm) slipped into a stall
    # cut-out (bench 2026-11-07). Full stick (150 mm/s) needs ~490 counts/s at the
    # shoulder, so 600 leaves headroom.
    acceleration: int = 100                        # x100 counts/s^2 -> 10000 counts/s^2; 30 (3000) was the binding limit with the 150 mm forearm: start-stop + guard trips (2026-11-29)
    goal_speed: int = 1500                         # counts/s (~130 deg/s); 600/1000 capped the joints with the 150 mm forearm (2026-11-29)
    park_xy: tuple[float, float] = (120.0, 150.0)  # out of the camera's way, mm
    # Vendor RAM reg 74 Field_Damp (kdamp = 0.0002 s x value), resets to 0 on power-up,
    # so it is written on every configure(). Elbow, 150 mm forearm (2026-11-29): ident
    # 25-28 Hz, zeta ~0.02; tap test clean at 15, severe ~155 Hz buzz + runaway at 20,
    # so 12 for margin. Shoulder (geared) runs without the damper.
    field_damp: dict[str, int] = field(default_factory=lambda: {"shoulder": 0, "elbow": 12})
    # Vendor RAM reg 73 Stream_Interp (0 off / 1 linear / 2 playout, firmware default 2 on power-up).
    # Only joints listed here are written. Policy runs set shoulder=1 to bypass the playout follower,
    # whose speed floor is 3 joint counts/s on the 10:1 shoulder -> the shoulder crawls once it lags
    # (DP runs 2026-12-13: 60-110 counts behind at 1-3 counts/s for most of the run). Workaround until
    # the firmware floor is scaled by gear ratio.
    stream_interp: dict[str, int] = field(default_factory=dict)


@dataclass
class Calibration:
    homing_offset: dict[str, int]
    sign: dict[str, int]                           # +1 if counts increase CCW (from above)


class ScaraArm:
    def __init__(self, cfg: ScaraConfig):
        self.cfg = cfg
        self.g = cfg.geometry
        self.buses: dict[str, FeetechMotorsBus] = {}
        self.joint_bus: dict[str, FeetechMotorsBus] = {}
        by_port: dict[str, list[str]] = {}
        for j in JOINTS:
            by_port.setdefault(cfg.ports[j], []).append(j)
        for port, joints in by_port.items():
            bus = FeetechMotorsBus(port, {j: Motor(cfg.ids[j], "sts3215", MotorNormMode.DEGREES)
                                          for j in joints})
            bus.port_handler.baudrate = cfg.baud
            self.buses[port] = bus
            for j in joints:
                self.joint_bus[j] = bus
        self.cal: Calibration | None = None
        self.target_xy: tuple[float, float] | None = None
        self.last_counts: dict[str, int] = {}
        self.last_goals: dict[str, int] = {}
        self.guard_trips = 0

    # ------------------------------------------------------------------ setup
    def connect(self) -> None:
        for bus in self.buses.values():
            bus.connect(handshake=True)            # ping + Model_Number 777 + fw version
        if CAL_PATH.exists():
            d = json.loads(CAL_PATH.read_text())
            self.cal = Calibration(d["homing_offset"], d["sign"])
            self._check_offsets()

    def configure(self) -> None:
        for bus in self.buses.values():
            bus.disable_torque()                   # Torque 0, Lock 0
            bus.configure_motors()                 # Return_Delay 0 (and Accel 254, overridden below)
            for j in bus.motors:
                bus.write("Torque_Limit", j, self.cfg.torque_limit, normalize=False)
                bus.write("Acceleration", j, self.cfg.acceleration, normalize=False)
                bus.write("Goal_Velocity", j, self.cfg.goal_speed, normalize=False)
                bus._write(FIELD_DAMP_ADDR, 1, self.cfg.ids[j], self.cfg.field_damp.get(j, 0))
                if j in self.cfg.stream_interp:
                    bus._write(STREAM_INTERP_ADDR, 1, self.cfg.ids[j], self.cfg.stream_interp[j])

    def disconnect(self) -> None:
        for bus in self.buses.values():
            try:
                bus.disconnect(disable_torque=True)
            except Exception:
                pass

    def _check_offsets(self) -> None:
        for j in JOINTS:
            live = self.joint_bus[j].read("Homing_Offset", j, normalize=False)
            if live != self.cal.homing_offset[j]:
                raise RuntimeError(
                    f"{j}: servo Homing_Offset {live} != calibration file {self.cal.homing_offset[j]}. "
                    "Board swapped or re-flashed? Re-run calibrate.py.")

    # ------------------------------------------------------------------ raw I/O
    # One missed reply (bench 2026-11-07: "There is no status packet!" from the elbow
    # mid-teleop) must not end a session: retry, and let callers skip a tick.
    RETRIES = 2

    def _read_counts(self) -> dict[str, int]:
        out: dict[str, int] = {}
        for bus in self.buses.values():
            out.update(bus.sync_read("Present_Position", normalize=False, num_retry=self.RETRIES))
        return out

    def _write_goals(self, counts: dict[str, int]) -> None:
        for bus in self.buses.values():
            vals = {j: counts[j] for j in bus.motors}
            bus.sync_write("Goal_Position", vals, normalize=False, num_retry=self.RETRIES)

    def torque(self, on: bool) -> None:
        for bus in self.buses.values():
            if on:
                bus.enable_torque(num_retry=self.RETRIES)
            else:
                # Ctrl-C can land mid-transaction and leave the SDK's "port in use"
                # flag set (bench: shutdown failed with "Port is in use!", torque
                # stayed on). Torque-off must always get through.
                bus.port_handler.is_using = False
                try:
                    bus.disable_torque(num_retry=self.RETRIES)
                except Exception as e:  # keep going: the other joint still needs it
                    print(f"  torque off failed on {list(bus.motors)}: {e}")

    # ------------------------------------------------------------------ joint / task space
    def joint_angles(self) -> tuple[float, float]:
        c = self._read_counts()
        return (counts_to_angle(c["shoulder"], self.cal.sign["shoulder"]),
                counts_to_angle(c["elbow"], self.cal.sign["elbow"]))

    def pusher_xy(self) -> tuple[float, float]:
        return fk(self.g, *self.joint_angles())

    # Largest allowed gap between a joint's commanded goal and where it actually is.
    # Bench 2026-11-07: twice the host drove the shoulder clockwise into the column
    # right after startup (goal ~130 deg away from the shaft). A goal this far away
    # is never a legitimate teleop step (50 Hz x 600 counts/s = 12 counts/tick), so
    # refuse it, re-sync the target to the measured pose and hold.
    MAX_LEAD_COUNTS = 250              # ~22 deg

    def command_xy(self, x: float, y: float) -> tuple[float, float]:
        """Move the pusher toward (x, y) mm; clamps to the workspace. Returns the
        target actually commanded (record THIS as the action)."""
        prev = self.target_xy if self.target_xy is not None else self.pusher_xy()
        x, y, q1, q2 = safe_target(self.g, x, y, prev)
        goals = {"shoulder": angle_to_counts(q1, self.cal.sign["shoulder"]),
                 "elbow": angle_to_counts(q2, self.cal.sign["elbow"])}
        now = self._read_counts()
        self.last_counts, self.last_goals = now, goals
        lead = {j: goals[j] - now[j] for j in JOINTS}
        if any(abs(v) > self.MAX_LEAD_COUNTS for v in lead.values()):
            print(f"  [GUARD] goal too far from the joints {lead} -> holding, target re-synced")
            self._write_goals(now)
            self.target_xy = fk(self.g, counts_to_angle(now["shoulder"], self.cal.sign["shoulder"]),
                                counts_to_angle(now["elbow"], self.cal.sign["elbow"]))
            self.guard_trips += 1
            return self.target_xy
        self._write_goals(goals)
        self.target_xy = (x, y)
        return x, y

    def engage(self) -> None:
        """Torque on, holding wherever the arm is now (no jump)."""
        c = self._read_counts()
        # IK must keep the elbow on the side it is on NOW, or the first target
        # re-solves to the mirror pose: a big shoulder swing (likely cause of the
        # 2026-11-07 column crashes). Straight-ish (|q2| < 3 deg): keep the config.
        q2 = counts_to_angle(c["elbow"], self.cal.sign["elbow"])
        if abs(q2) > math.radians(3):
            side = 1 if q2 > 0 else -1
            if side != self.g.elbow_sign:
                print(f"  elbow is bent the other way ({math.degrees(q2):+.0f} deg): IK elbow side -> {side:+d}")
            self.g.elbow_sign = side
        self._write_goals(c)
        self.torque(True)
        self.target_xy = self.pusher_xy()

    def move_to(self, x: float, y: float, speed_mm_s: float = 80.0, hz: float = 50.0) -> None:
        """Straight-line move in table space (blocking)."""
        x0, y0 = self.target_xy if self.target_xy is not None else self.pusher_xy()
        dist = math.hypot(x - x0, y - y0)
        n = max(1, int(dist / speed_mm_s * hz))
        for i in range(1, n + 1):
            t = i / n
            self.command_xy(x0 + (x - x0) * t, y0 + (y - y0) * t)
            time.sleep(1.0 / hz)

    # ------------------------------------------------------------------ calibration
    def calibrate(self, ask=input) -> Calibration:
        for bus in self.buses.values():
            bus.disable_torque()
        ask("Put the arm STRAIGHT OUT (both links in line, pointing +x across the table), "
            "torque is off. Press ENTER...")
        offsets: dict[str, int] = {}
        for bus in self.buses.values():
            offsets.update(bus.set_half_turn_homings())    # straight pose -> 2048
        time.sleep(0.05)
        c0 = self._read_counts()
        print("zeroed:", c0, "(expect ~2048 each)")
        sign: dict[str, int] = {}
        for j in JOINTS:
            ask(f"Rotate the {j.upper()} joint by hand ~30 deg COUNTER-CLOCKWISE (seen from above), "
                "hold it there, press ENTER...")
            d = self._read_counts()[j] - c0[j]
            if abs(d) < 100:
                raise RuntimeError(f"{j}: only moved {d} counts — turn it further and re-run.")
            sign[j] = 1 if d > 0 else -1
            print(f"  {j}: {d:+d} counts -> sign {sign[j]:+d}")
        self.cal = Calibration(offsets, sign)
        self._write_angle_limits()
        CAL_PATH.write_text(json.dumps({**asdict(self.cal),
                                        "geometry": asdict(self.g)}, indent=2))
        print("saved", CAL_PATH)
        return self.cal

    def _write_angle_limits(self) -> None:
        """Firmware-side clamp (Min/Max_Position_Limit) as a second safety layer."""
        lim = {"shoulder": (self.g.q1_min, self.g.q1_max),
               "elbow": (-self.g.q2_limit, self.g.q2_limit)}
        for j, (lo, hi) in lim.items():
            s = self.cal.sign[j]
            a, b = sorted((angle_to_counts(lo, s), angle_to_counts(hi, s)))
            bus = self.joint_bus[j]
            bus.write("Min_Position_Limit", j, a, normalize=False)
            bus.write("Max_Position_Limit", j, b, normalize=False)
            print(f"  {j}: firmware angle limits {a}..{b}")
