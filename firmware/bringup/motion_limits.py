# step_servo bring-up — MOTION LIMITS: accel / velocity / decel, encoder-measured
#
# NEEDS 12V+ bus power, board tight on the motor, nothing on the shaft that can
# fly off (tape flags!). Takes ~1-2 min. Stalls near the limit make a brief
# buzz/grind: harmless (TMC2209 regulates coil current, a stall does not raise
# supply current).
#
# How it works
#   * STEP pulses come from a PIO state machine (PIO1 SM0, 10 MHz) fed by DMA
#     from a precomputed per-step delay table -> exact, jitter-free trapezoid
#     profiles up to tens of kHz. CPU is free to sample the MT6701 at 4 kHz.
#   * Each move: take an encoder reference AFTER settle, run the profile,
#     keep sampling SETTLE_MS after the last step, then compare.
#   * PASS = final position within FAIL_COUNTS of commanded AND measured peak
#     speed >= 85% of commanded. A stall shows up as a large final error
#     (steppers slip in whole electrical cycles = 4 full steps = 328 counts).
#
# Sweeps (per chopper mode):
#   1. VELOCITY: increasing top speed at a fixed moderate accel/decel.
#   2. ACCEL:    aggressive accel, gentle decel, at a moderate top speed.
#   3. DECEL:    gentle accel, aggressive decel, same top speed.
# Each sweep stops at its first FAIL; the last PASS is the limit.
#
# Units: rev, rev/s, rev/s^2.  1 rev = 1600 steps (1/8 ustep) = 16384 counts.

import rp2
import math
import time
from machine import Pin, SPI
from array import array

# ------------------------------------------------------------------ config
IRUN = 8                       # 8 -> 0.50 A RMS ; 17 -> ~1.0 A RMS
MODES = ("stealth", "spread")  # StealthChop vs SpreadCycle
V_SWEEP = (2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 23, 26, 30, 35, 40)  # rev/s
A_VSWEEP = 300                 # rev/s^2 accel+decel used during the velocity sweep
A_SWEEP = (200, 500, 1000, 2000, 4000, 8000, 16000, 32000)          # rev/s^2
A_GENTLE = 200                 # rev/s^2, the "other" ramp in accel/decel sweeps
V_ACCEL_TEST_CAP = 10          # rev/s, top speed for accel/decel sweeps (or 50% of vmax)
V0 = 0.2                       # rev/s start/stop speed
CRUISE_S = 0.1                 # cruise duration at top speed
CRUISE_MIN = 0.25              # rev, min cruise distance
SAMPLE_US = 250                # encoder sample period (4 kHz)
SETTLE_MS = 150
PAUSE_MS = 300
FAIL_COUNTS = 150
DUMP = True                    # print CSV of a showcase move at the end

SPR = 1600
CPR = 16384
CPS = CPR / SPR                # 10.24 counts per step
FS_CNT = CPR / 200             # 81.92 counts per full step
PIO_HZ = 10_000_000
OVH = 12                       # PIO cycles of overhead per step
MAXSTEPS = 16000
MAXS = 4000

# ------------------------------------------------------------------ TMC2209 UART (PIO0 SM0/1)
BAUD = 115200


@rp2.asm_pio(sideset_init=rp2.PIO.OUT_HIGH, out_init=rp2.PIO.OUT_HIGH,
             out_shiftdir=rp2.PIO.SHIFT_RIGHT)
def uart_tx():
    pull()
    set(x, 7).side(0)[7]
    label("bitloop")
    out(pins, 1)[6]
    jmp(x_dec, "bitloop")
    nop().side(1)[6]


@rp2.asm_pio(autopush=True, push_thresh=8, in_shiftdir=rp2.PIO.SHIFT_RIGHT,
             fifo_join=rp2.PIO.JOIN_RX)
def uart_rx():
    label("start")
    wait(0, pin, 0)
    set(x, 7)[10]
    label("bitloop")
    in_(pins, 1)
    jmp(x_dec, "bitloop")[6]


sm_tx = rp2.StateMachine(0, uart_tx, freq=8 * BAUD, sideset_base=Pin(6), out_base=Pin(6))
sm_rx = rp2.StateMachine(1, uart_rx, freq=8 * BAUD, in_base=Pin(7, Pin.IN, Pin.PULL_UP))
sm_tx.active(1)
sm_rx.active(1)
time.sleep_ms(5)


def crc8(d):
    c = 0
    for b in d:
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if ((c >> 7) ^ (b & 1)) else (c << 1) & 0xFF
            b >>= 1
    return c


def flush():
    while sm_rx.rx_fifo():
        sm_rx.get()


def rreg(r):
    q = bytearray([0x05, 0, r]); q.append(crc8(q)); flush()
    for b in q:
        sm_tx.put(b)
    g = []; t0 = time.ticks_ms()
    while len(g) < 12 and time.ticks_diff(time.ticks_ms(), t0) < 60:
        if sm_rx.rx_fifo():
            g.append(sm_rx.get() >> 24)
    for i in range(len(g) - 7):
        if g[i] == 0x05 and g[i + 1] == 0xFF and g[i + 2] == r and crc8(g[i:i + 7]) == g[i + 7]:
            return (g[i + 3] << 24) | (g[i + 4] << 16) | (g[i + 5] << 8) | g[i + 6]
    return None


def wreg(r, v):
    q = bytearray([0x05, 0, r | 0x80, v >> 24 & 0xFF, v >> 16 & 0xFF, v >> 8 & 0xFF, v & 0xFF])
    q.append(crc8(q)); flush()
    for b in q:
        sm_tx.put(b)
    time.sleep_ms(5); flush()


# ------------------------------------------------------------------ STEP generator (PIO1 SM0 + DMA)
@rp2.asm_pio(set_init=rp2.PIO.OUT_LOW, out_shiftdir=rp2.PIO.SHIFT_RIGHT)
def stepgen():
    pull()
    out(x, 16)          # low 16 bits = delay (works for zero-extended or replicated halfwords)
    set(pins, 1)[7]     # 0.8 us STEP high (TMC2209 needs >100 ns)
    set(pins, 0)
    label("d")
    jmp(x_dec, "d")     # per-step period = x + OVH cycles


sm_step = rp2.StateMachine(4, stepgen, freq=PIO_HZ, set_base=Pin(3))
sm_step.active(1)
PIO1_TXF0 = 0x50300010
DREQ_PIO1_TX0 = 8

dly = array('H', (0 for _ in range(MAXSTEPS)))
ts = array('I', (0 for _ in range(MAXS)))
ps = array('i', (0 for _ in range(MAXS)))
vel = array('f', (0 for _ in range(MAXS)))

dr = Pin(4, Pin.OUT, value=0)
en = Pin(5, Pin.OUT, value=1)   # active low; start disabled

# ------------------------------------------------------------------ encoder (MT6701, SPI1 mode 1)
cs = Pin(9, Pin.OUT, value=1)
spi = SPI(1, baudrate=1_000_000, polarity=0, phase=1, sck=Pin(10), mosi=Pin(11), miso=Pin(8))
eb = bytearray(3)


def raw():
    cs(0); spi.readinto(eb); cs(1)
    return (((eb[0] << 16) | (eb[1] << 8) | eb[2]) >> 10) & 0x3FFF


# ------------------------------------------------------------------ profile + move
def build(n, vmax, acc, dec):
    vm = vmax * SPR
    a2 = 2 * acc * SPR
    d2 = 2 * dec * SPR
    v0s = (V0 * SPR) ** 2
    sq = math.sqrt
    for i in range(n):
        s = i + 0.5
        v = vm
        va = sq(v0s + a2 * s)
        if va < v:
            v = va
        vd = sq(v0s + d2 * (n - s))
        if vd < v:
            v = vd
        p = int(PIO_HZ / v) - OVH
        if p < 1:
            p = 1
        elif p > 65535:
            p = 65535
        dly[i] = p


def run(n, direction):
    dr.value(direction)
    time.sleep_us(20)
    last = raw()
    pos = 0
    m = 0
    dma = rp2.DMA()
    ctrl = dma.pack_ctrl(size=1, inc_read=True, inc_write=False, treq_sel=DREQ_PIO1_TX0)
    t0 = time.ticks_us()
    dma.config(read=dly, write=PIO1_TXF0, count=n, ctrl=ctrl, trigger=True)
    nxt = t0
    done = None
    settle_us = SETTLE_MS * 1000
    while True:
        now = time.ticks_us()
        if time.ticks_diff(now, nxt) >= 0:
            nxt = time.ticks_add(nxt, SAMPLE_US)
            if time.ticks_diff(now, nxt) > 0:      # fell behind; resync
                nxt = time.ticks_add(now, SAMPLE_US)
            r = raw()
            d = (r - last) & 0x3FFF
            if d > 8192:
                d -= 16384
            pos += d
            last = r
            if m < MAXS:
                ts[m] = time.ticks_diff(now, t0)
                ps[m] = pos
                m += 1
        if done is None:
            if not dma.active() and sm_step.tx_fifo() == 0:
                done = now
        elif time.ticks_diff(now, done) > settle_us:
            break
    dma.close()
    return m


def analyze(m, n, direction):
    sg = 1 if direction == 0 else -1     # DIR=0 -> encoder angle increases (measured)
    W = 4
    vpk = 0.0
    for k in range(m):
        a = k - W if k >= W else 0
        b = k + W if k + W < m else m - 1
        dt = ts[b] - ts[a]
        v = sg * (ps[b] - ps[a]) / dt * 1e6 / CPR if dt > 0 else 0.0
        vel[k] = v
        if v > vpk:
            vpk = v
    apk = 0.0
    dpk = 0.0
    for k in range(W, m - W):
        dt = ts[k + W] - ts[k - W]
        if dt > 0:
            a = (vel[k + W] - vel[k - W]) / dt * 1e6
            if a > apk:
                apk = a
            if a < dpk:
                dpk = a
    lag = 0.0
    kk = 0
    T = 0.0
    us_per_cyc = 1e6 / PIO_HZ
    for k in range(m):
        t = ts[k]
        while kk < n and T <= t:
            T += (dly[kk] + OVH) * us_per_cyc
            kk += 1
        e = sg * ps[k] - kk * CPS
        if abs(e) > abs(lag):
            lag = e
    final = sg * ps[m - 1] - n * CPS
    return vpk, apk, -dpk, lag, final


_dir = [0]


def move(vcmd, acc, dec, tag):
    ramp = (vcmd ** 2 - V0 ** 2) / (2 * acc) + (vcmd ** 2 - V0 ** 2) / (2 * dec)
    cruise = max(CRUISE_MIN, vcmd * CRUISE_S)
    n = int((ramp + cruise) * SPR)
    if n > MAXSTEPS:
        n = MAXSTEPS
    build(n, vcmd, acc, dec)
    time.sleep_ms(PAUSE_MS)
    d = _dir[0]
    _dir[0] ^= 1
    m = run(n, d)
    vpk, apk, dpk, lag, final = analyze(m, n, d)
    ok = abs(final) < FAIL_COUNTS and vpk >= 0.85 * vcmd and m < MAXS
    print("  %-5s v=%4.1f a=%5d d=%5d | meas v=%5.1f a=%6.0f d=%6.0f | lag=%5.2f fs | end=%+6d cnt | %s"
          % (tag, vcmd, acc, dec, vpk, apk, dpk, lag / FS_CNT, int(final), "PASS" if ok else "FAIL"))
    return ok, d, m, n


def configure(mode):
    en.value(1)
    wreg(0x00, 0x140 if mode == "stealth" else 0x144)   # bit2 en_SpreadCycle
    wreg(0x10, (2 << 16) | (IRUN << 8) | (IRUN // 2))   # IHOLDDELAY=2, IRUN, IHOLD=IRUN/2
    en.value(0)
    time.sleep_ms(500)    # standstill at run current (StealthChop AT#1)


# ------------------------------------------------------------------ main
irms = (IRUN + 1) / 32 * 0.325 / 0.13 / 1.4142
v = rreg(0x06)
if v is None or (v >> 24) != 0x21:
    print("TMC2209 not responding - bus powered?")
    raise SystemExit
print("=" * 96)
print("MOTION LIMITS  IRUN=%d (%.2f A RMS)  encoder sample=%d us" % (IRUN, irms, SAMPLE_US))
print("=" * 96)

summary = []
best = None
try:
    for mode in MODES:
        configure(mode)
        print("\n[%s]  velocity sweep (accel=decel=%d rev/s^2)" % (mode.upper(), A_VSWEEP))
        vok = 0
        for vc in V_SWEEP:
            ok = move(vc, A_VSWEEP, A_VSWEEP, "vel")[0]
            if not ok:
                break
            vok = vc
        va = min(V_ACCEL_TEST_CAP, max(2, 0.5 * vok))
        print("[%s]  accel sweep (top speed %.1f rev/s, decel %d)" % (mode.upper(), va, A_GENTLE))
        aok = 0
        for ac in A_SWEEP:
            if not move(va, ac, A_GENTLE, "acc")[0]:
                break
            aok = ac
        print("[%s]  decel sweep (top speed %.1f rev/s, accel %d)" % (mode.upper(), va, A_GENTLE))
        dok = 0
        for dc in A_SWEEP:
            if not move(va, A_GENTLE, dc, "dec")[0]:
                break
            dok = dc
        ds = rreg(0x6F) or 0
        flags = []
        for bit, name in ((0, "otpw"), (1, "ot"), (2, "s2ga"), (3, "s2gb"), (6, "ola"), (7, "olb")):
            if ds >> bit & 1:
                flags.append(name)
        summary.append((mode, vok, va, aok, dok, ",".join(flags) or "none"))
        if best is None or vok > best[1]:
            best = (mode, vok)
        en.value(1)
        time.sleep_ms(300)

    print("\n" + "=" * 96)
    print("SUMMARY (last PASS before first FAIL; 0 = failed the first point)")
    print("  mode     Vmax rev/s (RPM)   Amax rev/s^2   Dmax rev/s^2   (accel tests @ v)   driver flags")
    for mode, vok, va, aok, dok, fl in summary:
        print("  %-7s  %5.1f (%5d)       %6d         %6d          (@ %.1f rev/s)      %s"
              % (mode, vok, int(vok * 60), aok, dok, va, fl))
    for mode, vok, va, aok, dok, fl in summary:
        if vok == V_SWEEP[-1] or aok == A_SWEEP[-1] or dok == A_SWEEP[-1]:
            print("  note (%s): a sweep passed its LAST point -> real limit is above the test range." % mode)

    if DUMP and best and best[1] > 0:
        configure(best[0])
        vc = best[1]
        print("\nSHOWCASE: %s, %.1f rev/s, %d rev/s^2 -- CSV t_ms,pos_rev,vel_rev_s,cmd_rev" % (best[0], vc, A_VSWEEP))
        ok, d, m, n = move(vc, A_VSWEEP, A_VSWEEP, "show")
        sg = 1 if d == 0 else -1
        kk = 0
        T = 0.0
        us_per_cyc = 1e6 / PIO_HZ
        for k in range(m):
            t = ts[k]
            while kk < n and T <= t:
                T += (dly[kk] + OVH) * us_per_cyc
                kk += 1
            if k % 2 == 0:
                print("CSV,%.3f,%.4f,%.2f,%.4f" % (t / 1000, sg * ps[k] / CPR, vel[k], kk / SPR))
finally:
    en.value(1)
    sm_step.active(0)
    Pin(3, Pin.OUT, value=0)
    print("\ndriver DISABLED")
print("DONE")
