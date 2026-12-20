# GP25 LED diagnostic — prints each step so execution is visible over serial.
from machine import Pin
import time

print("LED_TEST start")
led = Pin(25, Pin.OUT)

print("phase 1: SOLID ON for 3s (watch the board)")
led.on()
print("  GP25 value =", led.value())
time.sleep(3)

print("phase 2: SOLID OFF for 2s")
led.off()
print("  GP25 value =", led.value())
time.sleep(2)

print("phase 3: 6 slow blinks (0.5s on / 0.5s off)")
for i in range(6):
    led.on()
    time.sleep_ms(500)
    led.off()
    time.sleep_ms(500)
    print("  blink", i + 1)

print("LED_TEST done")
