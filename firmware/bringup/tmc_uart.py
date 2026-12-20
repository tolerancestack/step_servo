# step_servo bring-up — TMC2209 UART check (NEEDS 12V BUS POWER)
#
# The TMC2209's digital core/UART is powered from VS (motor rail) via its
# internal 5VOUT, so this ONLY works with the 12V bus connected. On USB-only
# the chip is off and you'll get no reply (timeout) — that's expected.
#
# Wiring (single-wire half-duplex): GP6 --1k--> PDN_UART, GP7 --> PDN_UART direct.
# GP6/GP7 are NOT HW-UART pins on RP2040, so we run a PIO UART at 115200.
# Slave address 0 (MS1/MS2 both grounded).
#
# What it proves: the TMC2209 answers over UART. Reads IOIN (version byte must
# be 0x21 for a TMC2209) + GCONF + IFCNT. Also re-reads VSYS (expect ~12V now).
# EN is pulled high on this board => driver disabled => NO motor current. Safe
# to run with the motor plugged in; a mirrored motor cable does not matter here.

import rp2
from machine import Pin, ADC
import time

BAUD = 115200
TX_PIN = 6
RX_PIN = 7
SLAVE = 0  # MS1/MS2 = GND

# ---- PIO UART TX (8N1), canonical MicroPython program ----
@rp2.asm_pio(sideset_init=rp2.PIO.OUT_HIGH, out_init=rp2.PIO.OUT_HIGH,
             out_shiftdir=rp2.PIO.SHIFT_RIGHT)
def uart_tx():
    pull()
    set(x, 7).side(0)[7]        # start bit
    label("bitloop")
    out(pins, 1)[6]
    jmp(x_dec, "bitloop")
    nop().side(1)[6]            # stop bit

# ---- PIO UART RX (8N1), autopush 8 bits ----
@rp2.asm_pio(autopush=True, push_thresh=8, in_shiftdir=rp2.PIO.SHIFT_RIGHT,
             fifo_join=rp2.PIO.JOIN_RX)
def uart_rx():
    label("start")
    wait(0, pin, 0)            # wait for start bit
    set(x, 7)[10]              # center in first data bit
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
    """Return (ok, value32, raw_bytes). reg bit7=0 for a read access."""
    req = bytearray([0x05, SLAVE, reg & 0x7F])
    req.append(tmc_crc(req))
    flush_rx()
    for b in req:
        sm_tx.put(b)
    # Collect echo (4) + reply (8) = 12 bytes, with timeout.
    got = []
    t0 = time.ticks_ms()
    while len(got) < 12 and time.ticks_diff(time.ticks_ms(), t0) < 60:
        if sm_rx.rx_fifo():
            got.append(sm_rx.get() >> 24)
    # Locate reply frame: 0x05, 0xFF, reg, d3,d2,d1,d0, crc
    for i in range(len(got) - 7):
        if got[i] == 0x05 and got[i + 1] == 0xFF and got[i + 2] == (reg & 0x7F):
            frame = got[i:i + 8]
            val = (frame[3] << 24) | (frame[4] << 16) | (frame[5] << 8) | frame[6]
            ok = (tmc_crc(frame[:7]) == frame[7])
            return ok, val, got
    return False, None, got


REGS = {0x06: "IOIN", 0x00: "GCONF", 0x01: "GSTAT", 0x02: "IFCNT"}

print("=" * 52)
print("TMC2209 UART CHECK  (slave 0, 115200, PIO)")
print("=" * 52)

ok, ioin, raw = read_reg(0x06)
if not ok:
    print("  IOIN   : NO VALID REPLY  raw=%s" % (bytes(raw).hex() if raw else "(none)"))
    print("  -> If raw is empty: chip not powered (is the 12V bus ON?) or no echo.")
    print("  -> If raw has bytes but no frame: check GP6/GP7 wiring + 1k series R.")
else:
    ver = (ioin >> 24) & 0xFF
    print("  IOIN   : 0x%08X   VERSION=0x%02X  %s"
          % (ioin, ver, "<-- 0x21 = TMC2209 ALIVE" if ver == 0x21 else "<-- UNEXPECTED"))

for reg in (0x00, 0x01, 0x02):
    ok, val, _ = read_reg(reg)
    if ok:
        print("  %-7s: 0x%08X" % (REGS[reg], val))
    else:
        print("  %-7s: no reply" % REGS[reg])

print()
print("-" * 52)
print("VSYS SENSE  (GP28/ADC2, /4.92)")
print("-" * 52)
adc = ADC(28)
r = sum(adc.read_u16() for _ in range(64)) // 64
v = r / 65535 * 3.3 * 4.92
print("  VSYS = %.2f V   (expect ~12 V on bus power)" % v)

sm_tx.active(0)
sm_rx.active(0)
print()
print("DONE")
