#!/usr/bin/env python3
"""perturb_watch.py — hold position and print live err/load/status so you can grab
the shaft and watch the closed loop. Demonstrates the smart-servo behaviour:

  * small shove            -> it pushes back and returns (err spikes, then ~0)
  * skip a few detents      -> it RE-SYNCS to the real shaft and keeps holding
                              (status may flash 0x20 "slipped recently", then clears)
  * BLOCK it for ~0.8 s     -> progress watchdog fires: STALL fault, torque drops
                              (a dumb stepper would keep ramming the obstacle)

Re-enable after a stall by pressing Enter (writes Torque_Enable=1 again).

  ~/miniforge3/bin/python tools/perturb_watch.py PORT [ID]
"""
import sys, time, argparse, serial, threading

READ, WRITE = 0x02, 0x03
R_TORQUE, R_GOAL, R_POS = 40, 42, 56
ST = {0x20: "OVERLOAD/stall", 0x01: "voltage", 0x02: "sensor", 0x04: "overheat", 0x08: "current"}


def sm_dec(v, b): return -(v & ((1 << b) - 1)) if v & (1 << b) else v
def sm_enc(v, b): return ((-v) | (1 << b)) if v < 0 else v


class Bus:
    def __init__(self, p, b): self.s = serial.Serial(p, b, timeout=0.02)
    def _pkt(self, i, inst, p=b""):
        bd = bytes([i, len(p) + 2, inst]) + bytes(p); return b"\xff\xff" + bd + bytes([(~sum(bd)) & 0xFF])
    def xfer(self, i, inst, p=b"", to=0.03):
        pkt = self._pkt(i, inst, p); self.s.reset_input_buffer(); self.s.write(pkt); self.s.flush()
        buf = b""; t0 = time.time()
        while time.time() - t0 < to:
            buf += self.s.read(64)
            if buf.startswith(pkt): buf = buf[len(pkt):]
            j = buf.find(b"\xff\xff")
            if j >= 0 and len(buf) >= j + 4:
                ln = buf[j + 3]
                if len(buf) >= j + 4 + ln:
                    fr = buf[j + 2:j + 4 + ln]
                    if ((~sum(fr[:-1])) & 0xFF) != fr[-1]: return None
                    return fr[0], fr[2], bytes(fr[3:-1])
        return None
    def read(self, i, a, n):
        r = self.xfer(i, READ, bytes([a, n])); return r[2] if r else None
    def write(self, i, a, d): self.xfer(i, WRITE, bytes([a]) + bytes(d))
    def w16(self, i, a, v): self.write(i, a, [v & 0xFF, v >> 8 & 0xFF])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port"); ap.add_argument("id", nargs="?", type=int, default=1)
    ap.add_argument("--baud", type=int, default=115200)
    a = ap.parse_args()
    b = Bus(a.port, a.baud); sid = a.id
    d = b.read(sid, R_POS, 11)
    if not d: print("no reply"); sys.exit(1)
    goal = d[0] | d[1] << 8
    b.w16(sid, R_GOAL, sm_enc(goal, 15)); b.write(sid, R_TORQUE, [1])
    print("holding at %d. Grab the shaft:" % goal)
    print("  shove -> returns | skip detents -> re-syncs & holds | block ~1s -> STALL")
    print("  press Enter to re-enable after a stall, Ctrl-C to quit.\n")

    stop = {"q": False}
    def keywatch():
        for _ in sys.stdin:
            b.w16(sid, R_GOAL, sm_enc(goal, 15)); b.write(sid, R_TORQUE, [1])
            print(">> re-enabled, holding at %d" % goal)
    threading.Thread(target=keywatch, daemon=True).start()

    try:
        last_fault = 0
        while not stop["q"]:
            d = b.read(sid, R_POS, 11)
            if not d: continue
            pos = sm_dec(d[0] | d[1] << 8, 15); load = sm_dec(d[4] | d[5] << 8, 10); st = d[9]
            err = pos - goal
            tag = ""
            if st & 0x20: tag = "  <- slipped/overload"
            if st & 0x2F and (st & 0x2F) != last_fault:
                names = [n for bit, n in ST.items() if st & bit]
                tag += "  [%s]" % ",".join(names)
            last_fault = st & 0x2F
            bar = "#" * min(40, abs(err) // 10)
            sys.stdout.write("\rerr=%+5d (%+5.1f deg) load=%+5d st=0x%02X %-42s%s" %
                             (err, err * 360.0 / 4096.0, load, st, bar, tag))
            sys.stdout.flush()
            time.sleep(0.03)
    except KeyboardInterrupt:
        pass
    finally:
        b.write(sid, R_TORQUE, [0])
        print("\ntorque off.")


if __name__ == "__main__":
    main()
