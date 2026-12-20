# MT6701 live angle visual. Auto-detects SSI SPI mode, then shows a live dial.
# Run:  mpremote connect /dev/cu.usbmodem<N> run encoder_live.py
# Rotate the shaft; the marker sweeps 0-360 deg. Ctrl-C to stop.
from machine import Pin, SPI
import time, sys

def crc6(data, nbits=18):
    crc = 0
    for i in range(nbits - 1, -1, -1):
        inbit = (data >> i) & 1
        topbit = (crc >> 5) & 1
        crc = (crc << 1) & 0x3F
        if topbit ^ inbit:
            crc ^= 0x03
    return crc

cs = Pin(9, Pin.OUT, value=1)
buf = bytearray(3)

def make_spi(mode):
    pol = 0 if mode < 2 else 1
    pha = mode & 1
    return SPI(1, baudrate=1_000_000, polarity=pol, phase=pha,
               sck=Pin(10), mosi=Pin(11), miso=Pin(8))

def read(spi):
    cs.value(0)
    spi.readinto(buf)
    cs.value(1)
    return (buf[0] << 16) | (buf[1] << 8) | buf[2]

# --- auto-detect the SSI mode via CRC ---
best, best_pass = 1, -1
for mode in (0, 1, 2, 3):
    spi = make_spi(mode)
    p = 0
    for _ in range(16):
        raw = read(spi)
        if crc6(raw >> 6) == (raw & 0x3F):
            p += 1
        time.sleep_ms(2)
    spi.deinit()
    if p > best_pass:
        best_pass, best = p, mode

print("MT6701 SPI mode %d (CRC %d/16). Rotate the shaft -- Ctrl-C to stop.\n"
      % (best, best_pass))
spi = make_spi(best)

W = 50
while True:
    raw = read(spi)
    ang = (raw >> 10) & 0x3FFF
    deg = ang * 360.0 / 16384
    pos = int(ang * W / 16384)
    if pos >= W:
        pos = W - 1
    bar = "." * pos + "O" + "." * (W - 1 - pos)
    sys.stdout.write("\r%6.1f deg  [%s] raw=%5d " % (deg, bar, ang))
    time.sleep_ms(40)
