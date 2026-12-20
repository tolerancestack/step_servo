# MT6701 SSI SPI-mode finder (magnet mounted, shaft static).
# The correct mode = 12/12 CRC pass + low jitter + plausible angle.
from machine import Pin, SPI
import time

def crc6(data, nbits=18):
    # MT6701 CRC-6: poly x^6+x+1 (0x03), init 0, MSB first, over the 18 data bits.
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

def read(spi):
    cs.value(0)
    spi.readinto(buf)
    cs.value(1)
    return (buf[0] << 16) | (buf[1] << 8) | buf[2]

print("MT6701 SPI-mode scan (magnet static):")
print(" mode  crcpass   raw       angle14   deg     jitter  status")
for mode in (0, 1, 2, 3):
    pol = 0 if mode < 2 else 1
    pha = mode & 1
    spi = SPI(1, baudrate=1_000_000, polarity=pol, phase=pha,
              sck=Pin(10), mosi=Pin(11), miso=Pin(8))
    angles = []
    passes = 0
    sample = None
    status = 0
    for _ in range(12):
        raw = read(spi)
        if crc6(raw >> 6) == (raw & 0x3F):
            passes += 1
        ang = (raw >> 10) & 0x3FFF
        angles.append(ang)
        if sample is None:
            sample = raw
            status = (raw >> 6) & 0xF
        time.sleep_ms(5)
    jit = max(angles) - min(angles)
    deg = angles[0] * 360.0 / 16384
    print("  %d    %2d/12    0x%06X   %5d   %6.1f   %5d   0x%X"
          % (mode, passes, sample, angles[0], deg, jit, status))
    spi.deinit()
print("-> pick the mode with 12/12 crcpass and low jitter.")
