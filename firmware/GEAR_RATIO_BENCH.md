# Gear ratio + multi-turn: bench plan (geared 10:1 board)

Nothing here has run on hardware. Flash `firmware/build/step_servo.uf2` (cat to RPI-RP2). Use `sts_cli.py` / the console status line (`tn=` Turn_State, `M=` motor count). Lock (reg 55) = 0 before EEPROM writes. Keep torque off and the arm clear until step 9.

1. Flash, boot. Expect `tn=0` (ratio 1 default, direct-drive behaviour unchanged).
2. Write Gear_Ratio (reg 37, 2 bytes) = 1000, Lock back to 1, power-cycle. Expect `tn=2` (no turn block yet).
3. Torque off, turn the output by hand through one full joint rev (about 10 motor revs). Present (reg 56) must sweep 0..4095 once over the whole joint rev, not 36 deg.
4. At the calibration pose write Homing_Offset (reg 31). Expect `tn=1` at once, Present re-based.
5. Small moves (< 1/8 motor rev, about 4.5 deg joint): no flash writes (watch for a stall in the loop).
6. A large move (torque on, 3000-count goal): ARMED record before it starts, CLEAN about 1 s after it stops (status `tn` stays 1).
7. Power-cycle at rest. Expect Present equal to before (+-1) and `tn=1`. Repeat after nudging the output by hand a few degrees while unpowered (< 18 deg joint).
8. Cut power mid-move. Expect `tn=2` on boot with a plausible Present (may be a whole motor rev = 36 deg off if the move was longer than half a motor rev); write 1 to reg 67 after checking the pose.
9. Motion (torque on): Goal_Speed 0 (about 70 deg/s), Goal_Speed 500, and Acceleration 254 (254000 motor J/s^2, about 62 rev/s^2 motor). Check overshoot and no slips on a 3000-count move. Goal_Speed 0 / Accel 0 are the new geared defaults: confirm they are not too aggressive for the arm.
10. Change Gear_Ratio while limp: expect `tn=2`. Change Motor_Direction: `tn` unchanged.
11. Enable with the arm loaded: no snap (Present within 1 of the pre-enable value).
12. Angle limits (reg 9/11) in joint units: a goal past Max_Angle_Limit stops at the limit.
13. Output backlash: hand-measure it (the encoder is motor-side and cannot see it).

## Results 2026-11-21 (fe7953b, 10:1 planetary, bare output + coupling, 12.6 V) [VERIFIED — on hardware]

Joint is not backdrivable by hand, so hand-turn steps were replaced by powered moves, and "power cycles" are
RP2040 resets (1200-baud touch → BOOTSEL → `picotool reboot`; the 1200 touch mid-move stands in for a power cut).

| Step | Result |
|---|---|
| 1 ratio 1 boot | PASS — reg 37 = 0, `tn=0`, stored dir intact |
| 2 ratio 1000 + reboot | PASS — persists, `tn=2`, Present in joint units (motor 296 → joint 30) |
| 4 Homing_Offset write | PASS — Present re-based to 2048, `tn=1` immediately |
| 3/9 moves at geared defaults (Goal_Speed 0 / Accel 0) | PASS — 400 and 1000 joint units (35°/88°, 1-2.4 motor revs) at ~800 units/s (70°/s): overshoot 0, error 0 |
| 5 small moves (30 units) | PASS — settle 0.17 s, error 0 |
| 7 reboot at rest after a 2.4-motor-rev move | PASS — Present 3047 → 3047, `tn=1`, M intact |
| 8 reset mid-move (0.6 motor rev into a 2.4-rev move) | AS DESIGNED — `tn=2`, Present exactly one motor rev (409.6 joint units = 36°) off: travel since the ARMED record > 1/2 motor rev |
| 10 ratio change while limp | PASS — `tn=2`, M re-zeroed to the in-rev count |
| 10 Motor_Direction change | PASS — `tn` unchanged |
| 12 Max_Angle_Limit 2448, goal 2800 | PASS — stops at 2448 |
| 11 enable snap | not separately tested (no-snap seen on every enable above) |
| 13 backlash | small, normal, same torque on/off (Taylor, by hand) |

Follow-up idea (step 8): store the move TARGET in the ARMED record; at boot pick the turn that lies on the
start→target path instead of the turn nearest the start. Would have resolved this case correctly.
