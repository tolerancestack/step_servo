# step_servo bring-up — GP25 status LED heartbeat
# MicroPython (RPI_PICO build). LED is active-high on GP25 per gpio_allocation.md
# (confirmed on board #1, 2026-11-05: GP25=1 lights the LED).
# Proves CPU execution from flash + GPIO drive. Ctrl-C at the REPL to stop.
from machine import Pin
import time

led = Pin(25, Pin.OUT)

# Clear 1 Hz heartbeat: 400 ms on, 600 ms off.
while True:
    led.on()
    time.sleep_ms(400)
    led.off()
    time.sleep_ms(600)
