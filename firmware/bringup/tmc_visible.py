# step_servo bring-up — ANNOUNCED, VISIBLE motion re-test
#
# Timeline (run only once the operator is watching the shaft):
#   t=0..3 s   nothing (get eyes on the shaft)
#   t=3 s      driver ENABLED, held still 3 s  -> shaft should LOCK (try turning it
#              by hand: it should resist) and you may hear a faint hiss
#   t=6 s      ONE FULL REVOLUTION, slow (1600 steps @ 400 steps/s = 4 s), one direction
#   t=10 s     hold 1 s, then driver DISABLED (shaft goes limp again)
#
# Logs encoder angle every 100 steps and VSYS before/while enabled (a VSYS
# drop on enable = bench supply in current-limit, i.e. driver starved).

import rp2
from machine import Pin, SPI, ADC
import time

BAUD = 115200
SLAVE = 0
GCONF_VAL = 0x00000140        # pdn_disable=1, multistep_filt=1, I_scale_analog=0
IHOLD_IRUN_VAL = 0x00020808   # IHOLDDELAY=2, IRUN=8, IHOLD=8 (full hold torque for the feel test)
STEPS = 1600                  # 1 rev at 1/8 microstep
RATE = 400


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
    q = bytearray([0x05, SLAVE, r]); q.append(crc8(q)); flush()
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
    q = bytearray([0x05, SLAVE, r | 0x80, v >> 24 & 0xFF, v >> 16 & 0xFF, v >> 8 & 0xFF, v & 0xFF])
    q.append(crc8(q)); flush()
    for b in q:
        sm_tx.put(b)
    time.sleep_ms(5); flush()


cs = Pin(9, Pin.OUT, value=1)
spi = SPI(1, baudrate=1_000_000, polarity=0, phase=1, sck=Pin(10), mosi=Pin(11), miso=Pin(8))
eb = bytearray(3)


def ang():
    cs.value(0); spi.readinto(eb); cs.value(1)
    raw = eb[0] << 16 | eb[1] << 8 | eb[2]
    return (raw >> 10) & 0x3FFF, (raw >> 6) & 0xF


adc = ADC(28)


def vsys():
    return sum(adc.read_u16() for _ in range(32)) / 32 / 65535 * 3.3 * 4.92


step = Pin(3, Pin.OUT, value=0)
dr = Pin(4, Pin.OUT, value=0)
en = Pin(5, Pin.OUT, value=1)
half = 1_000_000 // (2 * RATE)

print("config TMC2209 ...")
wreg(0x00, GCONF_VAL)
wreg(0x10, IHOLD_IRUN_VAL)
print("  GCONF=0x%08X  IFCNT=%s  IOIN=0x%08X" % (rreg(0x00) or 0, rreg(0x02), rreg(0x06) or 0))
chop = rreg(0x6C) or 0
toff = chop & 0xF
vsense = (chop >> 17) & 1
mres = (chop >> 24) & 0xF
irms = 9 / 32 * (0.180 if vsense else 0.325) / 0.13 / 1.4142
print("  CHOPCONF=0x%08X  TOFF=%d%s  vsense=%d  MRES=%d"
      % (chop, toff, "  <-- TOFF=0 DISABLES THE DRIVER" if toff == 0 else "", vsense, mres))
print("  -> IRUN=8 = %.2f A RMS per coil" % irms)
a0, st0 = ang()
v0 = vsys()
print("  encoder=%d status=0x%X   VSYS(disabled)=%.2f V" % (a0, st0, v0))

print("t=0  watch the shaft ...")
time.sleep(3)
try:
    print("t=3  ENABLE + hold 3 s (shaft should lock)")
    en.value(0)
    time.sleep_ms(300)
    v1 = vsys()
    ioin = rreg(0x06) or 0
    print("  VSYS(enabled)=%.2f V  (drop vs disabled: %.2f V)  IOIN=0x%08X ENN=%d"
          % (v1, v0 - v1, ioin, ioin & 1))
    drv = rreg(0x6F)   # DRV_STATUS
    print("  DRV_STATUS=%s" % ("0x%08X" % drv if drv is not None else "no reply"))
    time.sleep_ms(2700)

    print("t=6  ONE FULL REV, slow")
    log = []
    for i in range(STEPS):
        step.value(1); time.sleep_us(half); step.value(0); time.sleep_us(half)
        if i % 100 == 99:
            log.append(ang()[0])
    time.sleep(1)
    a1, st1 = ang()
finally:
    en.value(1)
    print("t=11 DISABLED")

print("encoder every 100 steps:", log)
tot = 0
prev = a0
for a in log:
    d = (a - prev) & 0x3FFF
    tot += d - 16384 if d > 8192 else d
    prev = a
print("total encoder travel = %+d counts (%.3f rev; expect ~+/-1.000)" % (tot, tot / 16384))
print("end encoder=%d status=0x%X" % (a1, st1))
print("DONE")
