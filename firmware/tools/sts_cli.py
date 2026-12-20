#!/usr/bin/env python3
"""sts_cli.py — talk STS3215 protocol to step_servo boards (or real Feetech servos)
through a USB-to-TTL bus adapter (FE-URT-1 / Waveshare board), or directly over a
board's "step_servo STS" USB port (no adapter). Only needs pyserial.

  python sts_cli.py PORT scan                      # ping IDs 0..20
  python sts_cli.py PORT status ID                 # position, goal, voltage, temp, status
  python sts_cli.py PORT torque ID 1|0
  python sts_cli.py PORT goto ID POS               # 0..4095 (enables torque first)
  python sts_cli.py PORT sweep ID A B [N]          # back and forth N times
  python sts_cli.py PORT speed ID SPEED [ACCEL]    # Goal_Speed (pos units/s), Acceleration (x100/s^2)
  python sts_cli.py PORT setid OLD NEW             # unlock EEPROM, write ID, lock
  python sts_cli.py PORT read ID ADDR LEN
  python sts_cli.py PORT write ID ADDR BYTE [BYTE...]
  python sts_cli.py PORT watch ID                  # live position until Ctrl-C
  python sts_cli.py PORT setdir ID 1|2|0           # store motor direction (1 fwd, 2 rev, 0 = probe)
  python sts_cli.py PORT learndir ID [N]           # run the probe N times (default 3), store if all agree
                                                   # (torque comes on for ~1.3 s per run; joint moves ~+-4 deg)

Options: --baud 1000000 (default)
"""
import sys
import time
import argparse
import serial

PING, READ, WRITE = 0x01, 0x02, 0x03
R_ID, R_TORQUE, R_ACCEL, R_GOAL, R_SPEED, R_LOCK = 5, 40, 41, 42, 46, 55
R_POS, R_PSPEED, R_LOAD, R_VOLT, R_TEMP, R_STATUS, R_MOVING = 56, 58, 60, 62, 63, 65, 66
R_MOTOR_DIR, R_PROBE = 39, 71          # step_servo vendor registers (see control_table.h)
DIR_NAMES = {0: "unknown", 1: "forward", 2: "reverse", 3: "inconclusive"}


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

    def xfer(self, sid, inst, params=b"", expect=True, timeout=0.05):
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
            if buf.startswith(pkt):              # adapter echoes our own bytes: drop them
                buf = buf[len(pkt):]
            i = buf.find(b"\xff\xff")
            if i >= 0 and len(buf) >= i + 4:
                ln = buf[i + 3]
                if len(buf) >= i + 4 + ln:
                    fr = buf[i + 2:i + 4 + ln]
                    if ((~sum(fr[:-1])) & 0xFF) != fr[-1]:
                        raise IOError("bad checksum in reply %s" % fr.hex())
                    return fr[0], fr[2], bytes(fr[3:-1])   # id, error, params
        return None

    def ping(self, sid):
        return self.xfer(sid, PING, timeout=0.02) is not None

    def read(self, sid, addr, n):
        r = self.xfer(sid, READ, bytes([addr, n]))
        if r is None:
            raise IOError("no reply from ID %d" % sid)
        return r[2]

    def write(self, sid, addr, data):
        r = self.xfer(sid, WRITE, bytes([addr]) + bytes(data))
        if r is None:
            raise IOError("no reply from ID %d" % sid)
        if r[1]:
            raise IOError("ID %d rejected write to %d (status 0x%02X) - locked EEPROM?" % (sid, addr, r[1]))

    def u16(self, sid, addr):
        d = self.read(sid, addr, 2)
        return d[0] | d[1] << 8

    def w16(self, sid, addr, v):
        self.write(sid, addr, [v & 0xFF, v >> 8 & 0xFF])


def status(b, sid):
    d = b.read(sid, R_POS, 11)            # 56..66
    pos = d[0] | d[1] << 8
    spd = sm_decode(d[2] | d[3] << 8, 15)
    load = sm_decode(d[4] | d[5] << 8, 10)
    goal = sm_decode(b.u16(sid, R_GOAL), 15)
    tq = b.read(sid, R_TORQUE, 1)[0]
    print("ID %d  pos=%4d goal=%4d speed=%5d load=%5d  V=%.1f  T=%dC  status=0x%02X moving=%d torque=%d"
          % (sid, pos, goal, spd, load, d[6] / 10, d[7], d[9], d[10], tq))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("cmd")
    ap.add_argument("args", nargs="*", type=int)
    ap.add_argument("--baud", type=int, default=1000000)
    a = ap.parse_args()
    b = Bus(a.port, a.baud)
    x = a.args

    if a.cmd == "scan":
        lo, hi = (x + [0, 20])[:2] if x else (0, 20)
        found = [i for i in range(lo, hi + 1) if b.ping(i)]
        for i in found:
            model = b.u16(i, 3)
            print("ID %d  model=%d%s" % (i, model, "  (STS3215 / step_servo)" if model == 777 else ""))
        if not found:
            print("nothing answered on IDs %d..%d at %d baud" % (lo, hi, a.baud))
    elif a.cmd == "status":
        status(b, x[0])
    elif a.cmd == "torque":
        b.write(x[0], R_TORQUE, [x[1]])
        status(b, x[0])
    elif a.cmd == "goto":
        b.w16(x[0], R_GOAL, sm_encode(x[1], 15))
        b.write(x[0], R_TORQUE, [1])
        while b.read(x[0], R_MOVING, 1)[0]:
            time.sleep(0.02)
        status(b, x[0])
    elif a.cmd == "sweep":
        sid, p1, p2 = x[0], x[1], x[2]
        n = x[3] if len(x) > 3 else 3
        b.write(sid, R_TORQUE, [1])
        for k in range(n):
            for p in (p1, p2):
                b.w16(sid, R_GOAL, sm_encode(p, 15))
                time.sleep(0.05)
                while b.read(sid, R_MOVING, 1)[0]:
                    time.sleep(0.02)
                status(b, sid)
    elif a.cmd == "speed":
        b.w16(x[0], R_SPEED, x[1])
        if len(x) > 2:
            b.write(x[0], R_ACCEL, [x[2]])
        status(b, x[0])
    elif a.cmd == "setid":
        old, new = x
        b.write(old, R_LOCK, [0])
        b.write(old, R_ID, [new])
        time.sleep(0.05)
        b.write(new, R_LOCK, [1])
        print("ID %d -> %d; saved to flash once torque is off (~0.3 s)" % (old, new))
    elif a.cmd == "setdir":
        sid, v = x[0], x[1]
        b.write(sid, R_TORQUE, [0])
        b.write(sid, R_LOCK, [0])
        b.write(sid, R_MOTOR_DIR, [v])
        time.sleep(0.05)
        b.write(sid, R_LOCK, [1])
        print("ID %d motor direction -> %s (saved to flash ~0.3 s after, torque off)" % (sid, DIR_NAMES.get(v, v)))
    elif a.cmd == "learndir":
        sid = x[0]
        n = x[1] if len(x) > 1 else 3
        results = []
        b.write(sid, R_TORQUE, [0])
        b.write(sid, R_LOCK, [0])
        for k in range(n):
            # force "unknown": stored -> cleared makes the firmware probe on the next enable
            b.write(sid, R_MOTOR_DIR, [1]); time.sleep(0.02)
            b.write(sid, R_MOTOR_DIR, [0]); time.sleep(0.02)
            pos = b.u16(sid, R_POS)
            b.w16(sid, R_GOAL, sm_encode(pos, 15))          # hold where it is
            b.write(sid, R_TORQUE, [1])
            t0 = time.time()
            r = 0
            while time.time() - t0 < 2.0:
                time.sleep(0.1)
                r = b.read(sid, R_PROBE, 1)[0]
                if r and time.time() - t0 > 0.3 and not b.read(sid, R_MOVING, 1)[0]:
                    break
            b.write(sid, R_TORQUE, [0])
            results.append(r)
            print("  run %d: %s" % (k + 1, DIR_NAMES.get(r, r)))
            time.sleep(0.6)                                  # let the arm settle before the next run
        if results and all(r == results[0] for r in results) and results[0] in (1, 2):
            b.write(sid, R_MOTOR_DIR, [results[0]])
            time.sleep(0.05)
            b.write(sid, R_LOCK, [1])
            print("ID %d: %d/%d agree -> stored %s" % (sid, n, n, DIR_NAMES[results[0]]))
        else:
            b.write(sid, R_LOCK, [1])
            print("ID %d: results disagree or inconclusive %s -> NOT stored" % (sid, results))
            sys.exit(2)
    elif a.cmd == "read":
        print(b.read(x[0], x[1], x[2]).hex(" "))
    elif a.cmd == "write":
        b.write(x[0], x[1], x[2:])
        print("ok")
    elif a.cmd == "watch":
        try:
            while True:
                status(b, x[0])
                time.sleep(0.1)
        except KeyboardInterrupt:
            pass
    else:
        ap.error("unknown command " + a.cmd)


if __name__ == "__main__":
    try:
        main()
    except IOError as e:
        print("error:", e)
        sys.exit(1)
