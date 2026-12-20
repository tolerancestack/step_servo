# step_servo bring-up — MOTION LIMITS run 2: current sweep 0.5 A -> 1.66 A
#
# NEEDS 12V+ bus power, board tight on the motor, nothing on the shaft.
# Runtime ~6-10 min. Stalls near each limit = brief buzz/grind (harmless).
#
# Changes vs run 1:
#   * Current sweep (SpreadCycle): IRUN 8,13,17,22,26,29 = 0.50 .. 1.66 A RMS
#     (motor rated 1.7 A). Each sweep starts at ~75% of the previous level's limit.
#   * StealthChop re-tested at 0.5 A and full current WITH warm-up moves
#     (autotune), so its first real move isn't a throwaway.
#   * Real measurements: cruise speed = linear fit of position over the cruise;
#     accel / decel = parabola fit of position over each commanded ramp
#     (immune to per-full-step velocity ripple and to a constant time offset).
#     Shown as "-" when the ramp is too short to sample (< 6 points).
#   * Thermal guard: DRV_STATUS read after every move. otpw/t120 -> cool down
#     and stop raising current. ot / short flags -> abort everything.
#   * Fan output (GP14) driven ON for the run (harmless if no fan fitted).
#   * Hold current between moves cut to IRUN/3 with a short TPOWERDOWN.
#
# PASS = final position within FAIL_COUNTS of commanded AND fitted cruise
# speed >= 95% of commanded.

import rp2
import math
import time
from machine import Pin, SPI
from array import array

# ------------------------------------------------------------------ config
LEVELS = (8, 13, 17, 22, 26, 29)          # SpreadCycle current sweep (IRUN)
STEALTH_LEVELS = (8, 29)
V_SWEEP = (3, 5, 8, 10, 15, 20, 25, 28, 31, 34, 36, 38, 40, 42, 45, 48, 52, 56, 60)
A_VSWEEP = 300                            # rev/s^2 for the velocity sweep
V_ACC = 10                                # rev/s top speed for accel/decel sweeps
A_SWEEP = (300, 500, 1000, 1500, 2000, 2500, 3000, 3500, 4000, 5000, 6000, 7000, 8000,
           10000, 12000, 14000, 16000, 20000, 25000, 32000)
A_GENTLE = 300
V0 = 0.2
CRUISE_S = 0.04
CRUISE_MIN = 0.25
SAMPLE_US = 200
SETTLE_MS = 150
PAUSE_MS = 300
FAIL_COUNTS = 150
START_FRAC = 0.75
COOL_MAX_S = 90

SPR = 1600
CPR = 16384
CPS = CPR / SPR
PIO_HZ = 10_000_000
OVH = 12
MAXSTEPS = 24000
MAXS = 5000


def amps(irun):
    return (irun + 1) / 32 * 0.325 / 0.13 / 1.4142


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


# DRV_STATUS bits (TMC2209): 0 otpw, 1 ot, 2 s2ga, 3 s2gb, 4 s2vsa, 5 s2vsb,
# 6 ola, 7 olb, 8 t120, 9 t143, 10 t150, 11 t157, 16-20 CS_ACTUAL, 30 stealth, 31 stst
FATAL = (1 << 1) | (1 << 2) | (1 << 3) | (1 << 4) | (1 << 5) | (1 << 9) | (1 << 10) | (1 << 11)
WARM = (1 << 0) | (1 << 8)


def drv():
    return rreg(0x6F)


def flagstr(ds):
    if ds is None:
        return "?"
    out = []
    for bit, nm in ((0, "otpw"), (1, "OT"), (2, "s2ga"), (3, "s2gb"), (4, "s2vsa"),
                    (5, "s2vsb"), (8, "t120"), (9, "t143")):
        if ds >> bit & 1:
            out.append(nm)
    return ",".join(out) or "ok"


# ------------------------------------------------------------------ STEP generator (PIO1 SM0 + DMA)
@rp2.asm_pio(set_init=rp2.PIO.OUT_LOW, out_shiftdir=rp2.PIO.SHIFT_RIGHT)
def stepgen():
    pull()
    out(x, 16)
    set(pins, 1)[7]
    set(pins, 0)
    label("d")
    jmp(x_dec, "d")


sm_step = rp2.StateMachine(4, stepgen, freq=PIO_HZ, set_base=Pin(3))
sm_step.active(1)
PIO1_TXF0 = 0x50300010
DREQ_PIO1_TX0 = 8

dly = array('H', (0 for _ in range(MAXSTEPS)))
ts = array('I', (0 for _ in range(MAXS)))
ps = array('i', (0 for _ in range(MAXS)))

dr = Pin(4, Pin.OUT, value=0)
en = Pin(5, Pin.OUT, value=1)
fan = Pin(14, Pin.OUT, value=0)

cs = Pin(9, Pin.OUT, value=1)
spi = SPI(1, baudrate=1_000_000, polarity=0, phase=1, sck=Pin(10), mosi=Pin(11), miso=Pin(8))
eb = bytearray(3)


def raw():
    cs(0); spi.readinto(eb); cs(1)
    return (((eb[0] << 16) | (eb[1] << 8) | eb[2]) >> 10) & 0x3FFF


# ------------------------------------------------------------------ profile
def build(n, vmax, acc, dec):
    """Fill dly[0:n]; return phase times (us): accel end, decel start, last step."""
    vm = vmax * SPR
    a2 = 2 * acc * SPR
    d2 = 2 * dec * SPR
    v0s = (V0 * SPR) ** 2
    n_acc = int((vmax * vmax - V0 * V0) / (2 * acc) * SPR)
    n_dec = n - int((vmax * vmax - V0 * V0) / (2 * dec) * SPR)
    sq = math.sqrt
    cyc = 0
    ta = td = 0
    for i in range(n):
        if i == n_acc:
            ta = cyc
        if i == n_dec:
            td = cyc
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
        cyc += p + OVH
    k = 1e6 / PIO_HZ
    return ta * k, td * k, cyc * k


def run(n, direction):
    dr.value(direction)
    time.sleep_us(20)
    last = raw()
    pos = 0
    m = 0
    dma = rp2.DMA()
    ctrl = dma.pack_ctrl(size=1, inc_read=True, inc_write=False, treq_sel=DREQ_PIO1_TX0)
    dma.config(read=dly, write=PIO1_TXF0, count=n, ctrl=ctrl, trigger=True)
    t0 = time.ticks_us()
    nxt = t0
    done = None
    settle_us = SETTLE_MS * 1000
    while True:
        now = time.ticks_us()
        if time.ticks_diff(now, nxt) >= 0:
            nxt = time.ticks_add(nxt, SAMPLE_US)
            if time.ticks_diff(now, nxt) > 0:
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


# ------------------------------------------------------------------ fits
def window(m, t_lo, t_hi):
    i0 = 0
    while i0 < m and ts[i0] < t_lo:
        i0 += 1
    i1 = i0
    while i1 < m and ts[i1] <= t_hi:
        i1 += 1
    return i0, i1


# MicroPython on RP2040 uses 32-bit floats: normalize time to [-1, 1] and
# position to counts relative to the window centre so the sums stay well
# conditioned, then rescale the coefficient to physical units.
def _norm(i0, i1):
    tc = (ts[i0] + ts[i1 - 1]) / 2
    hs = (ts[i1 - 1] - ts[i0]) / 2
    pc = ps[(i0 + i1) // 2]
    return tc, hs, pc


def fit_lin(i0, i1, sg):
    n = i1 - i0
    if n < 4:
        return None
    tc, hs, pc = _norm(i0, i1)
    if hs <= 0:
        return None
    sx = sy = sxx = sxy = 0.0
    for k in range(i0, i1):
        x = (ts[k] - tc) / hs
        y = ps[k] - pc
        sx += x; sy += y; sxx += x * x; sxy += x * y
    den = n * sxx - sx * sx
    if not den:
        return None
    slope = (n * sxy - sx * sy) / den              # counts per normalized time
    return sg * slope / hs * 1e6 / CPR              # rev/s


def fit_quad(i0, i1, sg):
    n = i1 - i0
    if n < 6:
        return None
    tc, hs, pc = _norm(i0, i1)
    if hs <= 0:
        return None
    s1 = s2 = s3 = s4 = 0.0
    y0 = y1 = y2 = 0.0
    for k in range(i0, i1):
        x = (ts[k] - tc) / hs
        y = ps[k] - pc
        x2 = x * x
        s1 += x; s2 += x2; s3 += x2 * x; s4 += x2 * x2
        y0 += y; y1 += y * x; y2 += y * x2
    a, b, c = n, s1, s2
    d, e, f = s1, s2, s3
    g, h, i = s2, s3, s4
    det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    if not det:
        return None
    det3 = a * (e * y2 - y1 * h) - b * (d * y2 - y1 * g) + y0 * (d * h - e * g)
    c2 = det3 / det                                 # counts per normalized time^2
    return sg * 2 * c2 / (hs * hs) * 1e12 / CPR     # rev/s^2


_dir = [0]


def move(vcmd, acc, dec, tag, quiet=False, cruise_rev=None):
    ramp = (vcmd ** 2 - V0 ** 2) / (2 * acc) + (vcmd ** 2 - V0 ** 2) / (2 * dec)
    cruise = cruise_rev if cruise_rev is not None else max(CRUISE_MIN, vcmd * CRUISE_S)
    n = int((ramp + cruise) * SPR)
    if n > MAXSTEPS:
        n = MAXSTEPS
    ta, td, te = build(n, vcmd, acc, dec)
    time.sleep_ms(PAUSE_MS)
    d = _dir[0]
    _dir[0] ^= 1
    m = run(n, d)
    sg = 1 if d == 0 else -1
    vc = fit_lin(*window(m, ta + 0.2 * (td - ta), td - 0.2 * (td - ta)), sg)
    am = fit_quad(*window(m, 0.15 * ta, 0.9 * ta), sg)
    dm = fit_quad(*window(m, td + 0.1 * (te - td), td + 0.85 * (te - td)), sg)
    final = sg * ps[m - 1] - n * CPS
    ds = drv()
    ok = abs(final) < FAIL_COUNTS and vc is not None and vc >= 0.95 * vcmd and m < MAXS
    if not quiet:
        print("  %-4s v=%4.0f a=%5d d=%5d | fit v=%5s a=%6s d=%6s | end=%+7d | %-9s | %s"
              % (tag, vcmd, acc, dec,
                 "%.1f" % vc if vc is not None else "-",
                 "%.0f" % am if am is not None else "-",
                 "%.0f" % -dm if dm is not None else "-",
                 int(final), flagstr(ds), "PASS" if ok else "FAIL"))
    return ok, ds, d, m, n


class Abort(Exception):
    pass


def guard(ds):
    """Return True if we should stop raising current (warm)."""
    if ds is not None and ds & FATAL:
        en.value(1)
        raise Abort("driver fault flags: " + flagstr(ds))
    return ds is not None and bool(ds & WARM)


def cool_down():
    en.value(1)
    print("  ...driver warm (otpw/t120) -> disabled, cooling")
    t0 = time.time()
    while time.time() - t0 < COOL_MAX_S:
        time.sleep(2)
        ds = drv()
        if ds is not None and not ds & WARM:
            print("  ...cooled after %d s" % (time.time() - t0))
            return
    print("  ...still warm after %d s" % COOL_MAX_S)


def sweep(points, start_val, fn, tag):
    """Walk up `points` from ~start_val until first FAIL. Returns (last_pass, warm)."""
    idx = 0
    if start_val:
        for i, p in enumerate(points):
            if p <= START_FRAC * start_val:
                idx = i
    best = 0
    warm = False
    first = True
    while idx < len(points):
        ok, ds, *_ = fn(points[idx], tag)
        warm = warm or guard(ds)
        if not ok:
            if first and idx > 0:        # start point failed: step down to find a pass
                idx -= 1
                continue
            break
        first = False
        best = points[idx]
        if warm:
            break
        idx += 1
    return best, warm


def configure(mode, irun):
    en.value(1)
    wreg(0x00, 0x140 if mode == "stealth" else 0x144)   # bit2 en_SpreadCycle
    wreg(0x11, 2)                                       # TPOWERDOWN short (~44 ms)
    ih = irun if mode == "stealth" else max(1, irun // 3)
    wreg(0x10, (2 << 16) | (irun << 8) | ih)
    en.value(0)
    time.sleep_ms(400)
    if mode == "stealth":
        print("  stealth warm-up (autotune) ...")
        for _ in range(3):                      # AT#2 wants ~60-300 RPM motion; 3 x 2 rev @ 180 RPM
            move(3, 100, 100, "wu", quiet=True, cruise_rev=2.0)
        wreg(0x10, (2 << 16) | (irun << 8) | max(1, irun // 3))


def level(mode, irun, prev):
    print("\n[%s  IRUN=%d  %.2f A RMS]" % (mode.upper(), irun, amps(irun)))
    configure(mode, irun)
    pv = prev[0] if prev else 0
    pa = prev[1] if prev else 0
    pd = prev[2] if prev else 0
    vmax, w1 = sweep(V_SWEEP, pv, lambda v, t: move(v, A_VSWEEP, A_VSWEEP, t), "vel")
    if w1:
        cool_down(); configure(mode, irun)
    amax, w2 = sweep(A_SWEEP, pa, lambda a, t: move(V_ACC, a, A_GENTLE, t), "acc")
    if w2:
        cool_down(); configure(mode, irun)
    dmax, w3 = sweep(A_SWEEP, pd, lambda a, t: move(V_ACC, A_GENTLE, a, t), "dec")
    warm = w1 or w2 or w3
    en.value(1)
    print("SUM,%s,%d,%.2f,%d,%d,%d,%s" % (mode, irun, amps(irun), vmax, amax, dmax, "warm" if warm else "ok"))
    return (vmax, amax, dmax, warm)


# ------------------------------------------------------------------ main
v = rreg(0x06)
if v is None or (v >> 24) != 0x21:
    print("TMC2209 not responding - bus powered?")
    raise SystemExit
print("=" * 100)
print("MOTION LIMITS run 2: current sweep, encoder sample %d us" % SAMPLE_US)
print("=" * 100)
results = []
try:
    fan.value(1)
    prev = None
    for irun in LEVELS:
        r = level("spread", irun, prev)
        results.append(("spread", irun) + r)
        prev = r
        if r[3]:
            print("  thermal prewarning at this level -> not raising current further")
            break
        time.sleep(3)          # driver off between levels
    for irun in STEALTH_LEVELS:
        r = level("stealth", irun, None)
        results.append(("stealth", irun) + r)
        time.sleep(3)

    print("\n" + "=" * 100)
    print("SUMMARY  (Vmax at %d rev/s^2;  Amax/Dmax at %d rev/s top speed)" % (A_VSWEEP, V_ACC))
    print("  mode     IRUN   A RMS   Vmax rev/s (RPM)   Amax rev/s^2   Dmax rev/s^2   thermal")
    for mode, irun, vmax, amax, dmax, warm in results:
        print("  %-7s  %4d   %5.2f   %5d (%5d)       %6d         %6d        %s"
              % (mode, irun, amps(irun), vmax, vmax * 60, amax, dmax, "WARM" if warm else "ok"))
    for mode, irun, vmax, amax, dmax, warm in results:
        if vmax == V_SWEEP[-1] or amax == A_SWEEP[-1] or dmax == A_SWEEP[-1]:
            print("  note (%s %d): a sweep passed its LAST point -> real limit is above the range" % (mode, irun))

    # showcase: best spread level, top speed with a hard ramp; fall back to gentle
    sp = [r for r in results if r[0] == "spread" and r[2] > 0]
    if sp:
        mode, irun, vmax, amax, dmax, warm = sp[-1]
        configure("spread", irun)
        a_show = max(A_VSWEEP, int(0.5 * min(amax, dmax)))
        print("\nSHOWCASE try: IRUN=%d  v=%d  a=d=%d" % (irun, vmax, a_show))
        ok, ds, d, m, n = move(vmax, a_show, a_show, "show")
        if not ok:
            a_show = A_VSWEEP
            print("SHOWCASE fallback: a=d=%d" % a_show)
            ok, ds, d, m, n = move(vmax, a_show, a_show, "show")
        sg = 1 if d == 0 else -1
        print("SHOWHDR,%d,%.2f,%d,%d,%s" % (irun, amps(irun), vmax, a_show, "PASS" if ok else "FAIL"))
        kk = 0
        Tc = 0                                  # integer PIO cycles (no float drift)
        cyc_per_us = PIO_HZ // 1_000_000
        for k in range(m):
            tcyc = ts[k] * cyc_per_us
            while kk < n and Tc <= tcyc:
                Tc += dly[kk] + OVH
                kk += 1
            print("CSV,%.3f,%.4f,%.4f" % (t / 1000, sg * ps[k] / CPR, kk / SPR))
except Abort as e:
    print("\n*** ABORT: %s" % e)
finally:
    en.value(1)
    fan.value(0)
    sm_step.active(0)
    Pin(3, Pin.OUT, value=0)
    print("\ndriver DISABLED")
print("DONE")
