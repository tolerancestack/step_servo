# step_servo firmware

C firmware for the RP2040 that makes a stepper emulate a Feetech STS3215 serial
bus servo. See `../.kiro/specs/stepper-serial-servo/` for the full spec.

## Status (2026-11-06)

- **Host-tested:** protocol, control table, dispatch, MT6701 decode, TMC2209
  datagrams, trajectory + slip supervision, EEPROM store, and the full servo
  model against a simulated stepper. `make test`: 26 + 35 + 62 checks pass.
- **RP2040 image builds** (`./build_rp2040.sh` → `build/step_servo.uf2`, ~52 KB).
- **NOT yet run on hardware.** The register values, SPI mode, PIO UART, and
  step timing are the ones proven with the MicroPython bench scripts, but this
  C build has never been flashed. Bring-up checklist below.

## Layout

```
firmware/
  core/            portable C, host-testable, no hardware deps
    sts_protocol     packet encode/decode, checksum, LE + sign-magnitude
    control_table    STS3215 register model, defaults, EEPROM lock gating
    dispatch         PING/READ/WRITE/REG_WRITE/ACTION/SYNC_READ/SYNC_WRITE
    mt6701           SSI frame decode + CRC-6 + field status
    tmc2209          UART datagrams, CRC8, IHOLD_IRUN, current <-> CS
    servo_units      baud map, speed/accel/goal limits, revolution base, load
    motion           bounded trajectory, encoder-supervised step issuing
    nvstore          brownout-safe EEPROM records on NOR flash
    servo            the emulated servo: registers <-> motion <-> telemetry
  rp2040/          Pico SDK target
    main.c           core0 bus + EEPROM + LED + USB status; core1 2 kHz loop
    bus.c            UART0 half-duplex bus, '126 OE, echo flush, SYNC_READ queueing
    usb.c            USB composite: CDC0 console + CDC1 raw STS protocol
    tusb_config.h    TinyUSB config (2 CDC ports)
    drv.c            TMC2209 init + monitoring over PIO UART (non-blocking)
    enc.c            MT6701 over hardware SPI1, Mode 1, 4 MHz
    stepgen.c        STEP bursts from PIO1 + DIR
    nv_flash.c       nvstore backend on the last 2 flash sectors
    step_servo.pio   stepburst, uart_tx, uart_rx
  test/            host unit tests + sim_pty.c (firmware core as a virtual servo on a pty)
  tools/sts_cli.py bench CLI (scan/goto/sweep/setid...) — bus adapter OR the USB STS port
  tools/lerobot_smoke.py  LeRobot's own FeetechMotorsBus against one board
  bringup/         MicroPython bench scripts (known-good register values + tests)
  pins.h           GPIO map — MUST match hardware/gpio_allocation.md
```

## Build

```
make test            # host tests (plain cc)
make sim             # build/sim_pty: virtual servo on a pseudo-terminal
./build_rp2040.sh    # RP2040 UF2 -> build/step_servo.uf2
```

Virtual servo (no hardware): run `build/sim_pty 1`, then point the tools at the
printed `/dev/ttysNNN` with `--baud 115200` (macOS ptys reject 1 Mbaud). Verified
2026-11-07: `lerobot_smoke.py --move 300` passes against it (handshake, broadcast
ping, configure_motors, SYNC_READ ~0.4 ms, SYNC_WRITE moves land within 1 count).

The CMake tree goes to `~/.cache/step_servo_build`, not Google Drive. The Pico
SDK 2.1.1 + toolchain come from the VS Code Pico extension install (`~/.pico-sdk`).

## How it behaves

- **Boot:** limp (EN high). Goal_Position is set to wherever the shaft is, so
  the first torque-enable doesn't jump.
- **Torque enable:** holds the current position unless the host wrote a goal
  first. After enabling there is a 50 ms settle while the rotor snaps to the
  field (a stepper can jump up to ±2 full steps ≈ ±3.6° on enable).
- **Motion:** speed limit from Goal_Speed (0 → default 0.4 rev/s), accel from
  Acceleration (×100 units/s², 0 → 1 rev/s²; geared joints: 70°/s and 2540
  joint units/s² at the output). Wheel mode (Mode = 1) supported;
  PWM/step modes are not.
- **Closed loop:** the encoder is the position reference. An integral term moves
  the field so the shaft (not the field) sits on target; a slip (whole
  electrical cycle) is detected, re-labelled, and the move continues from where
  the shaft really is. 3 slips within 1 s → stall fault: torque off, overload
  bit set. Writing Torque_Enable = 1 again clears it.
- **Current:** Torque_Limit 1000 = 1.0 A RMS (bench: full dynamics at 0.8–1 A on
  15 V). SpreadCycle always (StealthChop can't accelerate, bench run 2).
- **Telemetry:** Present Position/Speed from the encoder; Load = following error
  (1 full step = 100%); Current = commanded; Temperature = RP2040 die, raised to
  120/143/150/157 °C by the TMC2209 thresholds; Voltage = VSYS.
- **EEPROM:** registers 0–39 persist to flash ~0.3 s after they change, only
  while torque is off. Lock always boots as 1.
- **USB:** composite device with two serial ports.
  - **"step_servo console"** (CDC0): 1 Hz status line (pos/goal/fault/VSYS/driver/
    bus + usb packet counts/loop timing). Setting it to 1200 baud reboots into
    BOOTSEL (`stty -f PORT 1200`), or hold BOOTSEL while plugging in.
  - **"step_servo STS"** (CDC1): raw STS3215 protocol through the same dispatcher
    as the Feetech bus. sts_cli.py, the Feetech SDK and LeRobot can drive this one
    board with no bus adapter. Point-to-point: packets for other IDs are ignored
    (not forwarded to the bus); baud setting is ignored; 1200 baud does NOT reset.
  - On macOS they show up as `/dev/cu.usbmodem<serial>1` (console) and
    `…3` (STS) [INFERRED from macOS interface-number naming — confirm on first
    plug-in: the console is the one printing text].

## Register semantics — checked 2026-11-07

| Item | Real STS3215 | Ours | Source |
|---|---|---|---|
| Servo_Status / reply error bits | 1 voltage, 2 angle sensor, 4 overheat, 8 current, 32 overload | same | [VERIFIED — Feetech SDK `protocol_packet_handler.py` ERRBIT_*] |
| Homing_Offset | Present = Actual − Offset, sign bit 11 | same; now visible on the very next read | [VERIFIED — lerobot `feetech.py` + `lerobot_homing_check.py` on hardware] |
| Return_Delay | 2 µs/unit, factory default 250 | 2 µs/unit, default **0** | [VERIFIED — lerobot comment]; LeRobot writes 0 anyway |
| Goal_Speed | counts/s, 0 = max (~270°/s no-load) | counts/s, 0 = 0.4 rev/s (geared: 70°/s at the output) | [secondary — commanderfun REGISTER_REFERENCE + zeroth-01 manual] |
| Acceleration | 100 counts/s² per unit, 0 = no ramp | 100 counts/s² per unit; **0 = 1 rev/s²** (geared: 2540 joint units/s²) | [secondary — zeroth-01 manual; clean-room fw shows 0 skips the profile] |

Vendor registers (step_servo only; addresses unused in the STS3215 map):

| Reg | Name | Access | Meaning |
|---|---|---|---|
| 37-38 | Gear_Ratio | R/W, EEPROM (Lock-gated, persisted) | motor:output ratio x100 (1000 = 10:1). <= 100 (incl. 0) = direct drive, behaviour unchanged. N > 1: see "Gear ratio + multi-turn" below. Latched only while the motor is not running; a change while limp makes the turn count untrusted. |
| 39 | Motor_Direction | R/W, EEPROM (Lock-gated, persisted) | 0 = unknown → probe on first torque enable; 1 = forward; 2 = reverse. Stored value skips the probe and survives stall faults. Applied only while limp. |
| 71 | Probe_Result | R, RAM | last probe: 0 none, 1 forward, 2 reverse, 3 inconclusive |
| 67 | Turn_State | R/W, RAM | 0 = not geared, 1 = turn count trusted, 2 = untrusted. Only a write of 1 (while geared) acts: re-trust. (Address 67, not 76: 75-76 is Raw_Angle.) |
| 72 | Field_Lead_ms | R/W, RAM | field lead vs planned speed, 0..60 ms |
| 73 | Stream_Interp | R/W, RAM | streamed Goal_Position writes: 0 = plan-and-stop each goal, 1 = linear segments (the old behaviour), 2 = jitter-buffered playout (default, so stock hosts get it). See `STREAM_PLAYOUT.md` |
| 236-237 | Stream_Stamp | R/W, RAM | OPT-IN: host sample time, 100 us units, 16-bit free running. Write (broadcast 0xFE is fine) before each Goal_Position; only Stream_Interp = 2 reads it, which then spaces goals by stamp differences. A goal without a stamp falls back to the learned period. Stock hosts never write it |
| 74 | Field_Damp | R/W, RAM | field-angle damping gain (kdamp = 0.0002 s x value), 0 = off; velocity is a 12-tick least-squares slope (delay 2.75 ms), deadband = reg 233 |
| 75-76 | Raw_Angle | R, RAM | last CRC-good MT6701 angle 0..16383 |

### Torque-feasibility test mode (vendor RAM, 77-128, 224, 226, 227-231)

Only for the go/no-go study in `TORQUE_FEASIBILITY.md`. All reset at power-up, never
persisted. **Test_Mode (77) = 0 is the power-up default and leaves the STS servo path
unchanged** (host test `test_torque_off_unchanged` hashes a 26 000-tick STS scenario against
the pre-change firmware, with and without every test register scrambled). Entry needs torque
already ON (host-enabled), the STS loop settled, and a known direction; faults drop to limp
(torque off, `SERVO_FAULT_TEST`, cleared by the next torque enable). 2-byte registers are
little-endian; "i16" = two's complement, not sign-magnitude. "ustep" = 1/256 microstep,
1024 = one electrical cycle. Code: `core/torque_test.{h,c}`.

| Reg | Name | Access | Default | Meaning |
|---|---|---|---|---|
| 77 | Test_Mode | R/W 1B | 0 | 0 off · 1 ALIGN · 2 TORQUE (field = rotor + Test_Delta) · 3 DAMP (field = rotor − (B/4)·ω − Ks·pos) · 4 SPIN (open-loop field rotation) · 5 CASCADE (scaffold) · 6 IDENT (field-angle log chirp, see `IDENT_AND_DAMPER.md`). Firmware writes 0 back when a test ends |
| 78 | Test_Delta | R/W i16 | 0 | field lead over the rotor, ustep (mode 2; offset in mode 3) |
| 80 | Test_B | R/W 2B | 0 | damping gain: δ = −(B/4)·ω[rev/s] ustep. Physical damping c = B·Tmax/4096 N·m·s/rad |
| 82 | Test_Dmax | R/W 2B | 96 | \|δ\| clamp, ustep (hard cap 256 = 90°) |
| 84 | Test_Spin | R/W i16 | 0 | mode 4 field speed, 0.01 rev/s (ramped at 5 rev/s²) |
| 86 | Test_VelMode | R/W 1B | 0 | ω estimator: 0 windowed difference, 1 least-squares over the burst samples, 2 alpha-beta observer (+ optional torque feed-forward) |
| 87 | Test_Win | R/W 1B | 4 | estimator window, ticks (1..16) |
| 88 | Test_Burst | R/W 1B | 1 | encoder frames used per tick (1..24); >1 makes core 1 read the MT6701 continuously while the loop idles (~12 µs per frame) |
| 89 | Test_Fast | R/W 1B | 1 | 1 = bunch the tick's STEP pulses at 500 kHz (lowest latency) |
| 90 | Align_Status | R/W 1B | 0 | 0 none · 1 running · 2 done · 3 failed · 4 host-provided (write 92/91 first) |
| 91 | Align_Sign | R/W 1B | 0 | 1 MSCNT rises with the encoder angle, 2 falls |
| 92 | Align_Off | R/W 2B | 0 | MSCNT at zero torque minus sign·θe, 0..1023 |
| 94 | Test_Fault | R 1B | 0 | last end/fault code (`TT_F_*` in torque_test.h; 20 = done, 22 = align done) |
| 95 | Test_State | R 1B | 0 | 0 idle · 1 aligning · 2 entering · 3 running · 4 exiting |
| 96 | Test_MSCNT | R 2B | 0xFFFF | last TMC2209 MSCNT (0x6A) read |
| 98 | Test_MSErr | R 2B | 0 | worst \|MSCNT expected − read\| (after ALIGN: worst hold-point spread) |
| 100 | Obs_G | R/W 2B | 0 | observer torque feed-forward, 0.25 rev/s² per unit sin δ |
| 102 / 103 | Obs_L1 / Obs_L2 | R/W 1B | 64 / 20 | observer gains (/255 per tick; ×10 1/s) |
| 104 | Test_LP | R/W 1B | 0 | extra ω low-pass, α = v/255 per tick |
| 105 | Test_Vabort | R/W 1B | 10 | overspeed → limp, rev/s |
| 106 | Test_Travel | R/W 2B | 300 | runaway → limp, encoder counts from entry (modes 2, 3, 5) |
| 108 | Test_Dur | R/W 2B | 300 | run time, ms (modes 2/4 capped at 5000; 0 = unlimited in modes 3/5) |
| 110 | Cap_Thr | R/W 2B | 50 | velocity trigger, 0.001 rev/s |
| 112 / 114 / 116 | Casc_Kp / Casc_Vmax / Casc_Target | R/W 2B | 300 / 8000 / 0 | mode 5: 0.01 1/s; counts/s; i16 counts from entry |
| 118 | Cap_Ctl | R/W 1B | 0 | 1 arm (trigger on a δ step) · 2 arm + trigger now · 3 arm (trigger on \|ω\| > Cap_Thr) · 0 clear |
| 119 | Cap_State | R 1B | 0 | 0 idle · 1 armed · 2 triggered · 3 done (readable) |
| 120 / 122 | Cap_Count / Cap_Trig | R 2B | 0 | records captured / index of the first record of the trigger tick |
| 124 | Cap_Idx | R/W 2B | 0 | write = copy records idx..idx+7 into the window |
| 126 | Test_Ks | R/W i16 | 0 | mode 3 virtual spring, ustep per 100 counts from entry |
| 128-223 | Cap_Win | R 96B | — | 8 records × 12 B: u32 t_us, u16 raw encoder, i16 δ in force, i16 ω (0.001 rev/s), u16 flags (bits 0-9 expected MSCNT, 14 δ stepped, 15 last sample before the trigger command) |
| 224 | Test_Step_ms | R/W 2B | 0 | mode 2: hold δ = 0 this long after RUN starts, then step to Test_Delta (device-timed latency step) |
| 226 | Cap_Decim | R/W 1B | 0 | 1 = capture only the last encoder sample of each tick |
| 227 | Id_Amp | R/W 1B | 10 | mode 6 chirp amplitude, ustep (clamp 1..48) |
| 228 | Id_F0 | R/W 1B | 10 | mode 6 start frequency, 0.1 Hz (0 refused) |
| 229 | Id_F1 | R/W 1B | 30 | mode 6 end frequency, Hz (> F0, max 200) |
| 230 | Id_Decim | R/W 1B | 4 | mode 6 capture decimation, 0.5 ms ticks per record (1..16) |
| 231 | Id_Win | R/W 1B | 90 | mode 6 abort window, encoder counts from the chirp start (breach = limp, Test_Fault 6) |

Capture buffer: 3072 records (36 KB RAM), 256 pre-trigger. Host tools: `tools/torque_*.py`.

Plant identification, the damper estimator and the bench procedure: `IDENT_AND_DAMPER.md`.

#### Tuning registers (232, 233)

Vendor RAM, 1 byte, reset at power-up, not part of the test mode.

| Reg | Name | Default | Meaning |
|---|---|---|---|
| 232 | KP_Range | 0 | kp = 0.0625 * 2^r * P (reg 21); r = 0/1/2, higher acts as 2. Needed when the stability bound asks for P above 254 |
| 233 | Damp_DB | 12 | field-damper deadband, 5 J/s per count (12 = 60 J/s, the old fixed value; 0 = none) |

Set it once per board after wiring the motor: `tools/sts_cli.py PORT learndir ID 5`
(runs the probe 5 times, stores only if all agree) or `setdir ID 1|2|0`. Added
2026-11-08 after the shoulder probe read reverse on a forward motor while the arm
rang on its compliant coupling, so the loop drove the joint the wrong way into a
stall. Both SCARA boards are stored forward (5/5 and 3/3 agreeing probes).

Deliberate deviations:
- **Acceleration 0:** a real servo jumps with no ramp; an open-loop stepper asked
  to do that stalls, so 0 means a gentle 1 rev/s² default (the low-inertia bare motor
  oscillates on a faster default ramp, bench 2026-11-08). LeRobot sets 254 =
  6.2 rev/s², the same physical ramp a real STS3215 uses.
- **Reply error byte is always 0** (except 0x40 instruction error). Real servos put
  the status bits there, and LeRobot raises on any nonzero reply error, so a
  bench supply above Max_Voltage_Limit (14.0 V default) would break every
  read/write. The bits are still reported in register 65.
- Multi-node SYNC_READ queueing and broadcast-PING staggering are designed by
  analogy with Dynamixel; not checked against a real STS3215 chain.
- MT6701 datasheet text describes CLK idling high, but on our board only SPI
  Mode 1 passes CRC. The firmware uses Mode 1 (hardware wins).

## Bring-up checklist (C firmware, next bench session)

Steps 1–6 need no SPOX cables (STS over USB). `STS` = the "step_servo STS" port.

1. Flash `build/step_servo.uf2` (BOOTSEL), USB only. Two ports appear. Open the
   console: expect the status line, `drv=0` (no motor power), `fault=0`, sensible `pos`.
2. Turn the shaft by hand: `pos` follows.
3. Add 12 V: `drv=2` (READY), `vsys≈15000`, `ds` = no fault bits.
4. `python tools/sts_cli.py STS scan` → ID 1, model 777. Console `usb=` counts rise.
5. `status 1`, `torque 1 1` (should hold, not jump), `goto 1 3000`, `sweep 1 1000 3000`.
6. `setid 1 2`, power-cycle, `scan` → ID 2 (EEPROM persistence). Then LeRobot:
   `~/miniforge3/envs/lerobot12/bin/python tools/lerobot_smoke.py STS --id 2 --move 300`.
7. (cables) Bus adapter on CN3/CN4: repeat 4–5 through the adapter port — proves
   UART0, the '126 OE and echo flush.
8. (cables) Two boards on one chain: `scan`, broadcast ping, SYNC_READ loop.


## Gear ratio + multi-turn (Gear_Ratio reg 37, Turn_State reg 67)

For a stepper behind a gearbox (the SCARA shoulder: 10:1). Ratio 1 (default) is today's behaviour, bit for bit.

With N = Gear_Ratio/100 > 1 the host sees **joint units** (4096 per OUTPUT rev), like a real STS3215 reports its output shaft: Present/Goal_Position, Min/Max_Angle_Limit, Homing_Offset, Present_Speed, Goal_Speed (joint units/s) and Acceleration (x100 joint units/s^2). The loop still runs in motor units (motor J = joint x N); Goal_Speed/Acceleration are capped at the motor ceilings (20 rev/s, 2000 rev/s^2). Goal_Speed 0 / Acceleration 0 default to 800 joint units/s (70 deg/s) and 2540 joint units/s^2, scaled by N. Present_Load, the direction probe, slip/stall detection and Moving stay motor-side (Present_Load is the motor following error). Present = wrap4096(joint - Homing_Offset - rev_base) as before, with the joint angle multi-turn and absolute; Goal maps into the same 4096 window. When the firmware writes Goal = present (boot, torque enable, power return) it remembers the exact motor angle so enabling never snaps by up to N/2 motor J.

**Persistence.** The motor encoder is absolute within one motor rev only, so the firmware counts motor revs and saves the absolute count M (16384 counts per motor rev) in flash: 52-byte record = 40 EEPROM bytes + a 12-byte turn block. At boot the angle gives M mod 1 rev and the turn nearest the saved M is picked: **correct while the joint moved less than half a motor rev (18 deg of joint at 10:1) while unpowered.** Writes (no brownout detect on this board):
- ARMED record before the shaft may leave +-512 motor J (1/8 rev) of the last clean M. The move is held (target clamped to +-256 J) until the write is acknowledged. A hand-turn past the band requests it at once.
- CLEAN record once the shaft has been still for 1 s. No writes during motion or while holding inside the band.
A boot over an ARMED record (power lost mid-move), a Gear_Ratio that differs from the record, or no turn block while geared gives **Turn_State = 2** (untrusted): Present is still the nearest-turn estimate, nothing is locked out. Also untrusted: an encoder fault while geared. Re-trust: write 1 to reg 67, or write Homing_Offset (LeRobot calibration does, at a known pose). Changing Gear_Ratio re-zeroes the count (untrusted); Motor_Direction changes do not. The status line prints `tn=` (Turn_State) and `M=` (count).

Bench plan: `GEAR_RATIO_BENCH.md`.
