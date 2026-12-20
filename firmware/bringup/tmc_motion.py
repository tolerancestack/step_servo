# step_servo bring-up — FIRST MOTION (gentle, UART-configured, encoder-verified)
#
# NEEDS 12V(+) bus power. EN is released only during the move and forced back
# to disabled on exit. Current set LOW (IRUN=8, ~0.5 A RMS) so nothing heats up
# and an unloaded motor turns smoothly.
#
# Sequence:
#   1. PIO UART config of TMC2209: GCONF I_scale_analog=0 + pdn_disable=1,
#      IHOLD_IRUN with conservative IRUN. Verify via IFCNT + GCONF readback.
#   2. Read MT6701 angle (start).
#   3. Enable driver (EN=GP5 low), step ~1/4 rev forward, read angle.
#   4. Step ~1/4 rev back, read angle, disable driver.
#
# Microstepping = MS1/MS2 pin default (both GND = 1/8) -> 200*8 = 1600 steps/rev.
# 400 steps = 1/4 rev -> encoder (14-bit, 16384/rev, direct drive) should move
# ~4096 counts. A near-zero encoder delta = motor isn't actually turning
# (bad cable coil-pairing / no current); a ~4096 delta = real closed-loop motion.

import rp2
from machine import Pin, SPI
import time

BAUD = 115200
TX_PIN, RX_PIN = 6, 7
SLAVE = 0

STEP_PIN, DIR_PIN, EN_PIN = 3, 4, 5
STEPS_PER_REV = 1600          # 200 full * 1/8 microstep
MOVE_STEPS = 400              # 1/4 rev
STEP_RATE = 500               # steps/s (gentle)

# TMC2209 registers
R_GCONF, R_GSTAT, R_IFCNT, R_IOIN = 0x00, 0x01, 0x02, 0x06
R_IHOLD_IRUN = 0x10
GCONF_VAL = 0x00000140        # pdn_disable=1(bit6), multistep_filt=1(bit8), I_scale_analog=0
IHOLD_IRUN_VAL = 0x00020804   # IHOLDDELAY=2, IRUN=8, IHOLD=4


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


sm_tx = rp2.StateMachine(0, uart_tx, freq=8 * BAUD,
                         sideset_base=Pin(TX_PIN), out_base=Pin(TX_PIN))
sm_rx = rp2.StateMachine(1, uart_rx, freq=8 * BAUD,
                         in_base=Pin(RX_PIN, Pin.IN, Pin.PULL_UP))
sm_tx.active(1)
sm_rx.active(1)
time.sleep_ms(5)


def tmc_crc(data):
    crc = 0
    for b in data:
        for _ in range(8):
            if (crc >> 7) ^ (b & 1):
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
            b >>= 1
    return crc


def flush_rx():
    while sm_rx.rx_fifo():
        sm_rx.get()


def read_reg(reg):
    req = bytearray([0x05, SLAVE, reg & 0x7F])
    req.append(tmc_crc(req))
    flush_rx()
    for b in req:
        sm_tx.put(b)
    got = []
    t0 = time.ticks_ms()
    while len(got) < 12 and time.ticks_diff(time.ticks_ms(), t0) < 60:
        if sm_rx.rx_fifo():
            got.append(sm_rx.get() >> 24)
    for i in range(len(got) - 7):
        if got[i] == 0x05 and got[i + 1] == 0xFF and got[i + 2] == (reg & 0x7F):
            f = got[i:i + 8]
            if tmc_crc(f[:7]) == f[7]:
                return (f[3] << 24) | (f[4] << 16) | (f[5] << 8) | f[6]
    return None


def write_reg(reg, val):
    dg = bytearray([0x05, SLAVE, reg | 0x80,
                    (val >> 24) & 0xFF, (val >> 16) & 0xFF,
                    (val >> 8) & 0xFF, val & 0xFF])
    dg.append(tmc_crc(dg))
    flush_rx()
    for b in dg:
        sm_tx.put(b)
    time.sleep_ms(5)
    flush_rx()  # discard our own echo


# --- encoder (MT6701 SSI, SPI1 mode 1) ---
enc_cs = Pin(9, Pin.OUT, value=1)
spi = SPI(1, baudrate=1_000_000, polarity=0, phase=1,
          sck=Pin(10), mosi=Pin(11), miso=Pin(8))
_ebuf = bytearray(3)


def read_angle():
    enc_cs.value(0)
    spi.readinto(_ebuf)
    enc_cs.value(1)
    return ((_ebuf[0] << 16 | _ebuf[1] << 8 | _ebuf[2]) >> 10) & 0x3FFF


def adelta(a, b):
    d = (b - a) & 0x3FFF
    return d - 16384 if d > 8192 else d


# --- step/dir/en ---
step = Pin(STEP_PIN, Pin.OUT, value=0)
dir_ = Pin(DIR_PIN, Pin.OUT, value=0)
en = Pin(EN_PIN, Pin.OUT, value=1)   # start disabled (active low)

_half = 1_000_000 // (2 * STEP_RATE)


def move(n, direction):
    dir_.value(direction)
    time.sleep_us(5)
    for _ in range(n):
        step.value(1)
        time.sleep_us(_half)
        step.value(0)
        time.sleep_us(_half)


print("=" * 52)
print("FIRST MOTION  (IRUN=8 ~0.5A RMS, 1/4 rev each way)")
print("=" * 52)

ver = read_reg(R_IOIN)
if ver is None or ((ver >> 24) & 0xFF) != 0x21:
    print("  TMC2209 not responding (IOIN=%s). Is the bus powered?"
          % ("None" if ver is None else "0x%08X" % ver))
    raise SystemExit

print("  configuring GCONF + IHOLD_IRUN ...")
write_reg(R_GCONF, GCONF_VAL)
write_reg(R_IHOLD_IRUN, IHOLD_IRUN_VAL)
gconf = read_reg(R_GCONF)
ifcnt = read_reg(R_IFCNT)
print("    GCONF readback = 0x%08X  (want 0x%08X)" % (gconf or 0, GCONF_VAL))
print("    IFCNT = %s  (2 writes -> expect 2)" % (ifcnt if ifcnt is not None else "?"))

try:
    a0 = read_angle()
    print("  encoder start : %d" % a0)
    print("  ENABLE driver, step %d fwd ..." % MOVE_STEPS)
    en.value(0)
    time.sleep_ms(50)
    move(MOVE_STEPS, 0)
    time.sleep_ms(150)
    a1 = read_angle()
    print("  encoder after fwd : %d   (delta %+d, expect ~+/-4096)"
          % (a1, adelta(a0, a1)))

    print("  step %d back ..." % MOVE_STEPS)
    move(MOVE_STEPS, 1)
    time.sleep_ms(150)
    a2 = read_angle()
    print("  encoder after back: %d   (delta %+d vs start)"
          % (a2, adelta(a0, a2)))
finally:
    en.value(1)          # ALWAYS leave the driver disabled
    step.value(0)
    print("  driver DISABLED (EN high).")

print()
d_fwd = adelta(a0, a1)
if abs(d_fwd) > 2000:
    print("  RESULT: shaft MOVED ~%.2f rev fwd -> closed-loop motion CONFIRMED."
          % (abs(d_fwd) / 16384))
    print("          (delta sign shows DIR vs encoder polarity; flip DIR or the")
    print("           motor cable pairing later if the direction is wrong.)")
else:
    print("  RESULT: encoder barely moved (delta %+d). Motor likely not turning:" % d_fwd)
    print("          check motor cable coil pairing (mirrored?), current, or EN.")
print("DONE")
