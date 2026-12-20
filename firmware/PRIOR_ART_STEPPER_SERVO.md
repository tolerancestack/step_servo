# Prior art: closed-loop stepper servos — what to reuse (2026-11-08)

Investigation prompted by three failed hardware fixes of our own closed-loop hold
(the standstill buzz, BENCH_HOLD_BUZZ_2026-11-08.md). Question: how do the proven
stepper-servo projects structure the loop, and how much can we reuse?

All sources web-verified this session; content rephrased for licensing compliance.

## The projects

| Project | HW | Encoder | Driver path | Control output |
|---|---|---|---|---|
| Mechaduino / Misfittech nano_stepper | SAMD21 | AS5047 (14-bit) | direct phase-current PWM (no TMC) | torque magnitude + commutation angle (FOC-like) |
| MKS SERVO42 | STM32 | magnetic | direct phase current | (nano_stepper-derived) |
| SimpleFOC (library) | many MCUs | many | voltage or current (FOC) | cascade angle->velocity->torque PID |
| **curiousscientist "TMC2209 + AS5600 PID"** | **Arduino** | **AS5600 (12-bit)** | **TMC2209** | **PID output = VELOCITY (step rate)** |

The curiousscientist build is **our exact hardware stack** (TMC2209 + magnetic
encoder + 1/8 microstep). The others differ in actuation but agree on structure.

## The one architectural lesson (why they don't buzz and we do)

**Their position PID outputs a VELOCITY (or a torque/current magnitude through a
velocity loop). Near a hold the error -> 0, so the commanded velocity -> 0, so the
motor is simply told "stop." There is no discrete "at-rest" mode switch and no
field/load-angle that must be deadbanded.**

- [curiousscientist, our stack, VERIFIED]: PID signal is proportional to
  (target - position); it is turned into a direction + speed and the TMC2209 is
  driven by its UART **velocity** command (VACTUAL), updated once per loop — not by
  toggling STEP. Explicitly notes you must allow a **position tolerance** (the
  encoder's ~0.088 deg resolution and the microstep grid mean an exact target is
  unreachable) — a tolerance ON THE TARGET, not a mode-switching deadband.
- [SimpleFOC, VERIFIED]: recommended structure is **cascade** angle -> velocity ->
  torque, each a continuous PID + optional low-pass filter, no gate. Their own docs
  flag our exact failure: the **non-cascade** (angle->torque directly) structure —
  which is what WE built (u = field-advance = torque command) — has cons
  "no internal velocity damping; can vibrate" and "runaway risk," while cascade
  gives "dual-loop damping ... robust against high-inertia loads." That is a
  textbook description of both our buzz AND the session-7/8 shoulder runaway.

Our loop is a **non-cascade angle->torque (field advance) controller with a
discrete at_rest gate** switching a deadband on/off. The buzz is that the gate
never engages on the real (undamped, quantized) plant, so it runs full +-1/4-cycle
field authority at standstill. Every proven design avoids this class of bug
structurally by outputting velocity/torque-magnitude through a continuous loop.

## How much code can we reuse? Honestly: the STRUCTURE, not the code.

Reasons literal code reuse is poor value here:
1. **Our real asset is the STS3215 emulation** (protocol, 256-reg control table,
   SYNC_READ/WRITE, Model=777, EEPROM-lock, direction store, telemetry — 61+ tests,
   all passing). None of these projects have any of it; we keep 100% of ours.
2. **Platform mismatch:** Mechaduino/nano_stepper = SAMD21 + direct phase-current
   FOC (no TMC, needs current sense we don't have). SimpleFOC = Arduino C++ around
   FOC/current-sensing. MKS = STM32. We are RP2040 + PIO + TMC2209 STEP/DIR + UART.
3. **Licensing/IP:** nano_stepper is GPL; MKS reportedly took it without returning
   source (noted in the nano_stepper README) — not a clean base to copy from.

So the reuse is the **proven control architecture**, which happens to also be the
SIMPLEST thing that works:

## Recommended direction (next session — NOT done tonight)

Replace our non-cascade field-advance law + at_rest-gated deadband with the
**curiousscientist / SimpleFOC-style velocity-output structure**, which matches our
hardware and is the simplest fix:

- **Position PID outputs a target VELOCITY** (step rate), not a field advance.
  v_cmd = PID(target - j_meas), clamped to vmax. Feed that to the existing step
  generator (steps this tick = v_cmd * dt). At a hold v_cmd -> 0 -> no steps -> no
  buzz, with no mode switch.
- **Tolerance on the target** (~1 microstep / encoder resolution): inside it, v_cmd
  is just ~0 naturally; no separate deadband flag needed.
- Optionally exploit what curiousscientist found on OUR driver: the TMC2209 can be
  driven by **UART velocity (VACTUAL)** instead of STEP pulses — smoother, less MCU
  load. We already have the PIO UART to the TMC2209. (Evaluate; STEP/DIR via PIO
  also works and we have it.)
- Keep: the STS3215 emulation layer (untouched), slip/stall supervision, direction
  store, the Torque_Limit -> IRUN mapping, telemetry. Keep the bench finding +
  live_hold.py as the verification rig.

This is a motion-core rewrite (motion.c), but to a SIMPLER and proven structure,
and it directly removes the buzz-prone mechanism rather than patching it a 4th
time. Verify on the bench with live_hold.py (quiet hold = v~0, no load slam) — the
sim cannot be trusted for this (it never reproduced the buzz).

## Sources
- curiousscientist.tech "Stepper motor PID control using a TMC2209 and AS5600"
- docs.simplefoc.com/angle_loop (cascade vs non-cascade position control)
- docs.simplefoc.com/motion_control, /steppermotor
- github.com/Misfittech/nano_stepper (Mechaduino firmware; GPL; MKS fork note)
