# MT6701 motion-triggered rotation capture + analysis (SPI mode 1, confirmed).
# Arms, waits for the shaft to move, records the rotation, then reports:
#   range covered, total travel, direction, reversals, 16-bin coverage map.
from machine import Pin, SPI
import time

cs = Pin(9, Pin.OUT, value=1)
buf = bytearray(3)
spi = SPI(1, baudrate=1_000_000, polarity=0, phase=1,
          sck=Pin(10), mosi=Pin(11), miso=Pin(8))

def read():
    cs.value(0)
    spi.readinto(buf)
    cs.value(1)
    raw = (buf[0] << 16) | (buf[1] << 8) | buf[2]
    return (raw >> 10) & 0x3FFF

def cdelta(a, b):
    # shortest circular distance a-b on a 16384 ring
    return (a - b + 8192) % 16384 - 8192

base = read()
print("armed (angle=%.1f deg). Turn the shaft now..." % (base * 360 / 16384))
t0 = time.ticks_ms()
while abs(cdelta(read(), base)) < 120:
    if time.ticks_diff(time.ticks_ms(), t0) > 30000:
        print("no motion in 30 s - exiting.")
        raise SystemExit
    time.sleep_ms(5)

print("motion detected - capturing (stops after 2 s still or 12 s max)...")
samples = []
prev = read()
start = time.ticks_ms()
last_move = start
while True:
    a = read()
    samples.append(a)
    if abs(cdelta(a, prev)) > 20:
        last_move = time.ticks_ms()
    prev = a
    now = time.ticks_ms()
    if time.ticks_diff(now, start) > 12000:
        break
    if time.ticks_diff(now, last_move) > 2000:
        break
    time.sleep_ms(15)

n = len(samples)
dur = time.ticks_diff(time.ticks_ms(), start) / 1000
mn, mx = min(samples), max(samples)
travel = 0
rev = 0
pd = 0
for i in range(1, n):
    d = cdelta(samples[i], samples[i - 1])
    travel += d
    if d != 0:
        sd = 1 if d > 0 else -1
        if pd != 0 and sd != pd:
            rev += 1
        pd = sd
bins = [0] * 16
for a in samples:
    bins[a * 16 // 16384] += 1
cov = "".join("#" if b else "." for b in bins)
ncov = sum(1 for b in bins if b)

print("samples=%d  dur=%.1fs" % (n, dur))
print("angle range : %.1f .. %.1f deg  (raw %d..%d)"
      % (mn * 360 / 16384, mx * 360 / 16384, mn, mx))
print("total travel: %.0f deg   net: %s   reversals: %d"
      % (abs(travel) * 360 / 16384, "CW" if travel > 0 else "CCW", rev))
print("coverage    : [%s] %d/16 bins" % (cov, ncov))
print("DONE")
