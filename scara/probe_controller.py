#!/usr/bin/env python3
"""probe_controller.py — list game controllers as pygame sees them (name, axes, buttons)."""
import os

os.environ["SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS"] = "1"
import pygame  # noqa: E402

pygame.init()
pygame.joystick.init()
n = pygame.joystick.get_count()
print("controllers:", n)
for i in range(n):
    j = pygame.joystick.Joystick(i)
    j.init()
    print("  %d: %s  axes=%d buttons=%d" % (i, j.get_name(), j.get_numaxes(), j.get_numbuttons()))
