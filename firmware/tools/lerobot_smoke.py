#!/usr/bin/env python3
"""lerobot_smoke.py — check that LeRobot's own Feetech driver accepts a step_servo.

Uses lerobot.motors.feetech.FeetechMotorsBus exactly as the SO-101 code does, so a
pass here means LeRobot's handshake (ping + Model_Number 777 + firmware version),
its torque/Lock sequence, configure_motors(), and the SYNC_READ/SYNC_WRITE hot loop
all work against our firmware. Raw (unnormalized) values only: no calibration file.

Run in the lerobot env:
  ~/miniforge3/envs/lerobot12/bin/python lerobot_smoke.py PORT [--id 1] [--move 300]

PORT = the board's "step_servo STS" USB port (or a USB-TTL bus adapter).
--move N   enable torque and SYNC_WRITE goal = start+N, start-N, start (raw counts);
           omit for a read-only check. Needs motor power (driver READY).
"""
import argparse
import time

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("--id", type=int, default=1)
    ap.add_argument("--move", type=int, default=0)
    ap.add_argument("--baud", type=int, default=1000000,
                    help="host-side port speed; use 115200 for the sim_pty pseudo-terminal "
                         "(macOS ptys reject 1 Mbaud). Irrelevant over USB CDC.")
    a = ap.parse_args()

    bus = FeetechMotorsBus(a.port, {"j": Motor(a.id, "sts3215", MotorNormMode.RANGE_M100_100)})
    bus.port_handler.baudrate = a.baud
    bus.connect(handshake=True)                       # ping, model 777, firmware version
    print("handshake OK  (ping + Model_Number + firmware version)")
    print("broadcast_ping:", bus.broadcast_ping())

    bus.disable_torque()                              # Torque 0, Lock 0 (as SO-101 configure())
    bus.configure_motors()                            # Return_Delay 0, Max_Accel 254, Accel 254
    print("configure_motors OK")

    def pos():
        return bus.sync_read("Present_Position", normalize=False)["j"]

    t0 = time.perf_counter()
    for _ in range(100):
        p = pos()
    dt = (time.perf_counter() - t0) / 100
    print("SYNC_READ Present_Position = %d   (%.2f ms per read, %.0f Hz)" % (p, dt * 1e3, 1 / dt))
    for name in ("Present_Voltage", "Present_Temperature", "Status", "Torque_Limit", "Lock"):
        print("  %-20s %s" % (name, bus.read(name, "j", normalize=False)))

    if a.move:
        start = pos()
        bus.sync_write("Goal_Position", {"j": start}, normalize=False)
        bus.enable_torque()                           # Torque 1, Lock 1
        try:
            for target in (start + a.move, start - a.move, start):
                bus.sync_write("Goal_Position", {"j": target}, normalize=False)
                t_end = time.time() + 3.0
                while time.time() < t_end:
                    time.sleep(0.05)
                    if not bus.read("Moving", "j", normalize=False):
                        break
                print("goal %5d -> present %5d" % (target, pos()))
        finally:
            bus.disable_torque()

    bus.disconnect(disable_torque=True)
    print("PASS")


if __name__ == "__main__":
    main()
