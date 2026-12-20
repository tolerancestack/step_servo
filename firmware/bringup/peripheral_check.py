# step_servo bring-up — USB-only peripheral comms check
# Tests doable with only 3V3 up (no 12V bus):
#   1. MT6701 encoder SPI1 link       (SCK=GP10, CS=GP9, MISO=GP8, MOSI=GP11 unused)
#   2. SN74LVC1G126 bus transceiver   (A=GP0, OE=GP2 active-HIGH, Y->DATA->GP1)
#   3. VSYS sense ADC                 (GP28/ADC2, divider /4.92)
# NOTE: TMC2209 UART is NOT testable here (needs VS / 12V bus).
from machine import Pin, SPI, ADC
import time

def frame_live(b):
    v = (b[0] << 16) | (b[1] << 8) | b[2]
    return v not in (0x000000, 0xFFFFFF)

print("=" * 48)
print("1) MT6701 ENCODER  (SPI1, no magnet mounted yet)")
print("=" * 48)
cs = Pin(9, Pin.OUT, value=1)
# MT6701 SSI is nominally SPI mode 1; dump a couple modes to be sure.
for mode in (1, 0):
    pol, pha = (0, 1) if mode == 1 else (0, 0)
    spi = SPI(1, baudrate=1_000_000, polarity=pol, phase=pha,
              sck=Pin(10), mosi=Pin(11), miso=Pin(8))
    buf = bytearray(3)
    angles = []
    live = True
    sample = None
    for _ in range(8):
        cs.value(0)
        spi.readinto(buf)
        cs.value(1)
        if sample is None:
            sample = bytes(buf)
        raw = (buf[0] << 16) | (buf[1] << 8) | buf[2]
        angle14 = (raw >> 10) & 0x3FFF
        angles.append(angle14)
        if not frame_live(buf):
            live = False
        time.sleep_ms(5)
    status = (((sample[1] << 8) | sample[2]) >> 6) & 0xF
    print("  mode %d: first=%02X %02X %02X  angle14=%d  status=0x%X  live=%s"
          % (mode, sample[0], sample[1], sample[2], angles[0], status, live))
    print("           angle span over 8 reads: %d..%d" % (min(angles), max(angles)))
    spi.deinit()
print("  -> link OK if 'live=True' (MISO not stuck 0x000000/0xFFFFFF).")
print("  -> real angle verification waits for the shaft magnet.")

print()
print("=" * 48)
print("2) SN74LVC1G126 BUS TRANSCEIVER  (loopback A->Y)")
print("=" * 48)
a  = Pin(0, Pin.OUT)          # BUS_TX  -> '126 A input
oe = Pin(2, Pin.OUT)          # BUS_DIR -> '126 OE (active HIGH)
y  = Pin(1, Pin.IN, Pin.PULL_DOWN)  # BUS_RX tied to DATA (Y output)

def rd(a_val, oe_val):
    oe.value(oe_val)
    a.value(a_val)
    time.sleep_ms(1)
    return y.value()

t1 = rd(1, 1)   # enabled, drive high  -> expect 1 (buffer beats pulldown)
t2 = rd(0, 1)   # enabled, drive low   -> expect 0
t3 = rd(1, 0)   # disabled (Hi-Z)      -> expect 0 (pulldown wins)
print("  OE=1 A=1 -> Y=%d  (expect 1: buffer drives high)" % t1)
print("  OE=1 A=0 -> Y=%d  (expect 0: buffer drives low)"  % t2)
print("  OE=0 A=1 -> Y=%d  (expect 0: output released)"    % t3)
ok = (t1 == 1 and t2 == 0 and t3 == 0)
print("  -> transceiver %s" % ("PASS" if ok else "CHECK WIRING"))
oe.value(0)  # leave bus released

print()
print("=" * 48)
print("3) VSYS SENSE  (GP28/ADC2, /4.92)")
print("=" * 48)
adc = ADC(28)
raw = sum(adc.read_u16() for _ in range(64)) // 64
v_adc = raw / 65535 * 3.3
v_sys = v_adc * 4.92
print("  raw=%d  V_adc=%.3f V  ->  VSYS=%.2f V" % (raw, v_adc, v_sys))
print("  -> on USB-only expect ~4.3-4.7 V (USB 5V minus D3 Schottky).")
print("  -> connect 12V bus later: expect ~12 V.")
print()
print("DONE")
