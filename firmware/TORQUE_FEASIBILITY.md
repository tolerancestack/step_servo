# Torque-control feasibility study (T1–T4, T5 scaffold)

**Question.** Can the step_servo board (RP2040 + TMC2209 STEP/DIR + MT6701) do
*commutated torque control* of the stepper well enough to damp the direct-drive SCARA
shoulder **without gearing**?
**Decision it feeds (≈ 2026-11-24).** GO → keep the direct-drive servo direction.
NO-GO → pivot (1-D stage / "7th-axis" integrated driver with step-loss reporting).

Status when written: firmware built (`build/step_servo.uf2`) and host-tested; **nothing has
been flashed or run on hardware.** Every number below the "Results" headings is for you to
fill in at the bench.

---

## 1. Pass bar (Taylor-approved, single source)

The same block is the `PASS_BAR` constant at the top of `tools/torque_analyze.py`. Change
both together or neither.

| Item | Value |
|---|---|
| Minimum damping ratio ζ for GO | **0.30** |
| Target damping ratio ζ | **0.50** |
| Minimum gain margin of the damping loop | **6 dB** |
| Open-loop reference: shoulder ring | **5.6 Hz**, ζ ≈ **0.05** (session 10, 2026-11-14) |

T1–T3 have *proposed* gates in the analysis output (`T1_GATES`, `T2_GATES`, `T3_GATES`).
They are mine, not approved; they only flag whether the building blocks look healthy.

---

## 2. What the hypothesis says, in this firmware's units

- The TMC2209 in SpreadCycle regulates coil current. The STEP count sets the field
  angle; IRUN (from Torque_Limit) sets its magnitude.
- 1/256 microstepping → **1024 ustep per electrical cycle**, 50 pole pairs → 51 200 ustep/rev.
- Encoder: 16 384 counts/rev → 327.68 counts per electrical cycle →
  **θe [ustep] = 3.125 × counts exactly**, so the firmware does this in integer math.
- Torque ≈ Tmax · sin(2π·δ/1024) with **δ = field − rotor** in ustep. δ = ±256 is ±90°,
  peak torque. The firmware never exceeds |δ| = 256.
- The TMC2209's MSCNT register (0x6A) tells where the driver's sine table is. ALIGN (mode 1)
  measures `Align_Sign` and `Align_Off` so that
  `MSCNT = Align_Off + sign·Φ (mod 1024)` with Φ = θe at zero torque.
- Damping (mode 3): **δ = −(B/4) · ω[rev/s]**. In physical units the small-δ damping is
  **c = B · Tmax / 4096 N·m·s/rad** [derived].
- Two consequences to expect at the bench [INFERRED, from the algebra, not measured]:
  1. **Latency is damping.** With δ = 0 commanded, the field still trails a moving rotor by
     ω × latency, which brakes it. Equivalent B_latency ≈ 205 per ms of latency. So B = 0
     is not "no damping" in this scheme; T4 logs the B = 0 decay so it can be subtracted.
  2. **How big B must be.** If the 5.6 Hz ring is the stepper's magnetic spring
     (k = 50·Tmax at the hold current) against the arm inertia, then for the same current
     **ζ_eq ≈ B · ω_n / 409 600 ≈ 8.6e-5 · B** at ω_n = 2π·5.6. That puts ζ = 0.3 near
     **B ≈ 3500** and ζ = 0.5 near **B ≈ 5800**. The default T4 sweep (0…16 000) brackets
     this. Run T4 at the same Torque_Limit as the ring measurement (session 10 circle: 500;
     re-check what the ring test used) or re-measure the ring.

---

## 3. Safety rules (built into every script)

- Every motion test prints what will move, how far, at what current, then asks
  **"Type YES"**. Nothing moves before that. `--sim-autoconfirm` only works on a
  pseudo-terminal (the simulator) and is refused on a real port before the port is opened.
- **Torque off on every exit**: `finally` blocks, Ctrl-C/SIGTERM handler, and `atexit` write
  Test_Mode = 0 and Torque_Enable = 0 to the shoulder, and Torque_Enable = 0 to the elbow
  when `--elbow-id` is given (bus adapter only — a board's USB port only reaches that board).
- **Runaway**: firmware limp on travel > `Test_Travel` (default 300 counts), overspeed
  (`Test_Vabort`), MSCNT disagreeing with the STEP count, or a rotor still moving 300 ms after
  a test ends. The host independently cuts torque on > `--abort-counts` (default 300; T4 2500
  because a flick *is* travel, with the firmware limit at 2000 acting first).
- **Bare motor first.** T1–T3 refuse `--rig arm`. T4 refuses to run until a real bare-motor
  T1 record exists (`media/bringup/torque_bare_ok.json`; simulator runs write theirs to
  `media/bringup/sim_check/` and never count).
- Conservative defaults: Torque_Limit 300 (0.3 A RMS) for bare tests, 150 (0.15 A) for the
  free-rotor pulses, durations 3 ms – 3 s. Test mode cannot turn torque on by itself; the
  script enables it after your YES.
- T4 on the arm requires `--elbow-id 2` (bus adapter) or `--elbow-unreachable` (you confirm
  the elbow is limp or unpowered).

---

## 4. Setup

1. **Flash** `firmware/build/step_servo.uf2` to the **shoulder board (ID 1)** only
   (BOOTSEL or `stty -f <console port> 1200`). EEPROM (direction, calibration) survives.
   The elbow (ID 2) keeps its old firmware; the scripts only ever send it Torque_Enable = 0.
2. Confirm the STS behaviour is unchanged before testing anything new: hold + one small
   `sts_cli.py PORT goto 1 …` move, as in earlier sessions.
3. Ports. Re-check with `python tools/sts_cli.py PORT scan`:
   - board USB STS port `/dev/cu.usbmodem14x03`, `--baud 115200` (bare-motor tests);
   - bus adapter `/dev/cu.usbmodem5B910313081`, `--baud 1000000` (needed for `--elbow-id`).
4. Console (`…14x01`) open in a second terminal: watch `tick_max` and `ovr` (loop overruns)
   during every test. Any `ovr` growth with `Test_Burst` 24 → rerun with `--burst 8`.
5. Motor_Direction (reg 39) must be stored (`sts_cli.py PORT learndir 1 5`) — it already is
   on the shoulder (forward).
6. Bench PSU 15 V, current limit ~1 A for bare tests.
7. Python: `~/miniforge3/bin/python` (numpy, scipy, matplotlib present).

Simulator dry run (optional, any time, no hardware):
`make sim && build/sim_pty 1 --dyn --tl 300` prints a `/dev/ttysNNN`; point any script at it
with `--sim-autoconfirm`. `kill -USR1 <pid>` toggles a simulated lever (blocked rotor).
`--a-full 300 --flick` makes a slow, arm-like rotor and injects a flick in every DAMP run.
**The simulator has disagreed with hardware before. It screens for crashes and logic
errors only; it is not the verdict.**

---

## 5. Procedure

All commands from `firmware/`. Outputs go to `media/bringup/torque_<test>_<timestamp>/`
(CSV per run, `*_summary.txt`) and plots to `media/bringup/torque_<test>_<dir>.png`.

### T0 — alignment (bare motor, rotor free)

```
python tools/torque_align.py --port PORT --rig bare --verify
```
Steps the field +64/+128/+192 ustep and back (≤ 1.2° of shaft), reads MSCNT at each hold.
**Pass:** status 2 both runs, Align_Off repeats within 12 ustep, spread ≤ 8 ustep. Saved to
`media/bringup/torque_align_1.json`. After any power cycle, restore without motion:
`python tools/torque_align.py --port PORT --rig bare --restore media/bringup/torque_align_1.json`.
The offset depends on the magnet, not the load, so the bare-motor numbers carry over to the
arm unless the magnet moves. Failure codes: ALIGN_DIR = rotor did not follow (wrong stored
direction, blocked rotor); ALIGN_STEP = MSCNT did not advance by 64 (driver UART or STEP
wiring); ALIGN_NOISY = rotor not still.

| Run | Status | Sign | Align_Off | Spread | Notes |
|---|---|---|---|---|---|
| 1 | | | | | |
| 2 | | | | | |

### T1 — torque vs δ (bare motor)

**Static (lever + scale, you hold it).** Align with the rotor free first, then fit the
lever. Measure the lever length from the shaft axis to the scale contact.
```
python tools/torque_t1.py --port PORT --rig bare --method static --lever-mm 50 --tare-g 0
```
Each δ in −256…+256 is announced; press Enter to apply it (held `--hold-ms`, default 3 s),
read the scale, type the grams with sign (+ = same direction as +δ). The order goes up
then down to show hysteresis. If you ease off the lever the rotor accelerates and the
firmware limps at 300 counts.

**Dynamic (free rotor).** 3 ms pulses at 0.15 A, encoder at ~48–80 kHz, then the firmware
brakes the rotor:
```
python tools/torque_t1.py --port PORT --rig bare --method accel
```
Torque = J·α with `--j-gcm2` (default 54 g·cm², the 17HS15-1704S catalogue rotor inertia,
**unverified**); the sine shape and phase do not depend on J. Run both methods if you can;
the analysis prints the static/accel ratio (= J correction).

```
python tools/torque_analyze.py t1 media/bringup/torque_t1_<stamp>
```
**Look for:** R² of a sine fit, the zero-crossing offset (ustep; an offset means the
alignment is off), third harmonic (detent/saturation), repeat spread. Proposed gates:
R² ≥ 0.98, |offset| ≤ 16 ustep, repeat ≤ 5 % of Tmax, 3rd harmonic ≤ 10 %.

| Method | Current | Tmax (N·cm) | Offset (ustep) | R² | 3rd harm % | Repeat % | Pass? |
|---|---|---|---|---|---|---|---|
| static | 0.30 A | | | | | | |
| accel | 0.15 A | | | | | | |

### T2 — torque latency (bare motor)

```
python tools/torque_t2.py --port PORT --rig bare --delta 16 --repeats 10 --burst 24
```
The firmware holds δ = 0 for 10 ms, then steps δ to ±16 on its own clock (no USB jitter in
the measurement) and captures with pre-trigger history. Time zero is the last encoder
sample taken before the command was computed. Optionally repeat with `--fast 0` (STEP
spread over the tick, the STS-path behaviour) and `--burst 1`.

```
python tools/torque_analyze.py t2 media/bringup/torque_t2_<stamp>
```
Reports two numbers: first-motion time (threshold) and the start time of a
constant-acceleration fit. Proposed gate ≤ 1.5 ms. Convert the result to B_latency
(≈ 205 per ms) for T4.

| Config | First motion (ms) | Fit start (ms) | sd (ms) | n |
|---|---|---|---|---|
| fast 1, burst 24 | | | | |
| fast 0, burst 24 | | | | |

### T3 — velocity estimation (bare motor)

```
python tools/torque_t3.py --port PORT --rig bare --speeds 1,3
```
For each estimator config the field holds (rest) or rotates open-loop at a known speed.
Configs: A 1-tick difference · B 4-tick difference (the old damper) · C 4-tick regression ·
D 4-tick regression with 24 frames/tick · E 8-tick · F observer.
The analysis also recomputes sliding regressions offline from the raw frames, and prints
the δ noise each estimator would inject at B = 400 and 1600.

```
python tools/torque_analyze.py t3 media/bringup/torque_t3_<stamp>
```
Proposed gate: σ at rest ≤ 0.01 rev/s for the config T4 will use. If the burst configs
raise `ovr` on the console, note it and use the best config without.

| Config | σ rest (rev/s) | σ 1 rev/s | σ 3 rev/s | Mean error 1 rev/s | ovr? |
|---|---|---|---|---|---|
| A | | | | | |
| B | | | | | |
| C | | | | | |
| D | | | | | |
| E | | | | | |
| F | | | | | |

### T4 — GO / NO-GO (shoulder on the arm)

Prerequisites: T1 bare done (record file), alignment restored, elbow arranged and noted,
arm parked mid-range away from the clamps (± 44° travel is allowed per flick).
```
python tools/torque_t4.py --port /dev/cu.usbmodem5B910313081 --baud 1000000 --rig arm \
    --elbow-id 2 --tl 500 --note "elbow limp, arm straight out"
```
Pure damping, **no position loop**: the arm is free except for −c·ω. For each B (default
0, 500, 1000, 2000, 4000, 8000, 16000) and each of 3 flicks: press Enter, flick the shoulder
when told; capture starts at |ω| > 0.05 rev/s and lasts 1.5 s. **Stop the sweep yourself at
the first buzz or chatter** (Ctrl-C); a limp fault stops it automatically and is itself the
stability data point. Optional second sweep with a virtual spring `--ks 20` (rings the arm
on purpose so ζ comes from a real log decrement instead of the equivalent-ζ conversion).

```
python tools/torque_analyze.py t4 media/bringup/torque_t4_<stamp>
```
Analysis per flick, from the raw encoder (independent of the firmware's estimator):
- monotone decay → τ from an exponential fit of |ω| → **ζ_eq = 1/(2 τ ω_n)** at 5.6 Hz;
- ringing → log decrement of successive half-cycle peaks (reads ~10–15 % low at ζ 0.2–0.35
  in the self-test: conservative);
- unstable = limp fault, sustained oscillation, growth, or ringing with ζ < 0.02.

**Gain margin** = 20·log10(B_first_unstable / B_pass), where B_pass is the lowest B > 0 with
ζ ≥ 0.30. If nothing goes unstable the script reports a lower bound (largest stable B /
B_pass) and still calls GO if that bound is ≥ 6 dB; if it is not, extend `--bs` upward
rather than calling NO-GO. If B = 0 already decays fast, the script flags it: check it
really coasts (friction, cable drag) before trusting the sweep.

| B | ζ flick 1 | ζ flick 2 | ζ flick 3 | Kind | Unstable? | Notes |
|---|---|---|---|---|---|---|
| 0 | | | | | | |
| 500 | | | | | | |
| 1000 | | | | | | |
| 2000 | | | | | | |
| 4000 | | | | | | |
| 8000 | | | | | | |
| 16000 | | | | | | |

**Verdict line (copy from the analysis):** B_pass ___ · B_target ___ · first unstable B ___ ·
gain margin ___ dB · **VERDICT ___**

### T5 — cascade (scaffold only, after a GO)

```
python tools/torque_t5.py --port PORT --rig arm --b 800 --kp 200 --step 200 --elbow-id 2
python tools/torque_analyze.py t5 media/bringup/torque_t5_<stamp>
```
v_ref = clamp(Kp·(target − pos)), δ = (B/4)·(v_ref − ω)/16384 … no integrator, so expect a
static error against friction. No pass bar defined; this only proves the plumbing.

---

## 6. Interpreting the outcome

- **T1 sine clean, T2 ≲ 1 ms, T3 quiet, T4 GO** → torque control works on this board;
  next is a real cascade (position → velocity → torque) replacing the step-rate servo.
- **T1 not sinusoidal or phase drifts** → alignment or MSCNT tracking problem; T4 results
  are not meaningful until fixed (check `Test_MSErr`, re-align).
- **T4: ζ rises with B but goes unstable before ζ = 0.3** → latency-limited (compare with
  T2). Levers inside this hardware: lower latency (fast STEP is already on), better ω
  estimate (T3), higher current (Tmax). If none closes the gap: NO-GO.
- **T4: δ saturates** (|δ| pinned at Test_Dmax for most of the decay) → torque-limited,
  not loop-limited; repeat at a higher Torque_Limit before deciding.

## 7. Known limits of this tooling

- MSCNT tracking assumes every STEP pulse moves MSCNT by exactly one count (MRES = 256,
  verified at init by the CHOPCONF readback). The drift check only runs when the field has
  been still for 8 ticks, so it rarely runs during DAMP with a moving arm.
- Commutation is updated at 2 kHz. Above ~3 rev/s the field moves > 30° electrical per tick,
  so the torque law degrades; the free-rotor tests are sized to stay below that.
- `Test_Burst` > 1 keeps core 1 reading the encoder whenever it is idle; this has not been
  timed on hardware. Watch `tick_max`/`ovr`.
- Velocity units: firmware ω is captured in 0.001 rev/s; the analysis prefers ω recomputed
  from the raw encoder frames.
- J for the T1 accel method is a catalogue value; the static method is the reference.

## 8. Files

Firmware: `core/torque_test.{h,c}` (test mode), hooks in `core/servo.{h,c}`, registers in
`core/control_table.{h,c}`, RP2040 glue in `rp2040/{main,drv,enc,stepgen}.c`
(MSCNT reads, encoder bursts, bunched STEP). Host tests: `test/test_servo.c`
(`test_torque_off_unchanged`, `test_tt_*`), `test/golden_scenario.h`, `test/dyn_plant.h`.
Tools: `tools/torque_lib.py`, `torque_align.py`, `torque_t1.py` … `torque_t5.py`,
`torque_analyze.py` (`selftest` checks every analysis on synthetic data).

See also `IDENT_AND_DAMPER.md` for Test_Mode 6 (plant identification) and the LS-slope damper bench procedure.
