# Plant identification (Test_Mode 6) and the LS-slope damper

Bench procedure for the shoulder tuning work. Nothing here has run on hardware yet: all
numbers below that come from the sim or the research report say so. Source of the design:
`.agents/tasks/stepper_servo_tuning_research.md` (sections 4.2, 4.3, 4.4, 5).

## 1. What changed and why

**Stability bound (report §4.2/§5).** The position law is velocity-output (kp in 1/s). With the
direct-drive shoulder ringing at ~5.7 Hz and zeta ~0.05 [INFERRED, session 10 ring test], the
loop is stable only while `kp < 2*zeta_eff*wn`, with `zeta_eff = zeta0 + kdamp*wn/2`. Until now
P was tuned blind. `scara/ident.py` now measures wn, zeta and the loop delay of the real joint
(Test_Mode 6, a field-angle chirp), and `scara/tune.py` uses `kp_limit_per_s = 2*zeta*wn` to
bound the P grid per Damp setting (it takes half of the limit as margin, caps zeta_eff at 0.7).

**LS-slope damper estimate (report §4.3/§4.4).** The field-angle damper (reg 74) used a 4-tick
difference of the quantized encoder: one count in 2 ms = 125 J/s of quantization, so the
velocity it fed back was mostly noise. It now fits a least-squares slope over `MOTION_DAMP_N`
= 12 ticks (6 ms). That cuts the quantization noise to roughly sigma ~12 J/s [INFERRED from the
report; measured in the host test as an rms ratio of 0.47-0.60 against the old estimate on
quantized sinusoids, not the 0.4 the report hoped for, because quantization error is
correlated]. The estimator delay is (N-1)/2 ticks = 5.5 x 0.5 ms = 2.75 ms, and the reference
velocity is read at the window centre so a steady ramp gives no damping force. The old 100 Hz
low-pass is a pass-through now (`MOTION_DAMP_LP` = 1.0). Deadband is register 233.

**Defaults are unchanged.** Field_Damp (74) still powers up at 0 (damper off), P (21) at 32,
KP_Range (232) at 0 (x1), Damp_DB (233) at 12 (= 60 J/s, the old fixed value), and
Test_Mode (77) = 0 leaves the STS path as before. Proof in the host tests: the damper-off
scenario hash (`golden_run(2)`) is bit-identical to the pre-change firmware (0x459126E1).
Only the damper-ON scenario hash changed (see section 6).

## 2. Registers and Test_Mode 6

All RAM, not persisted, one byte, reset at power-up. Code: `core/control_table.h`,
`core/torque_test.c`, `core/motion.c`, `core/servo.c`.

| Reg | Name | Units | Default | Clamp / rule | Read by |
|---|---|---|---|---|---|
| 227 | Id_Amp | ustep of field angle (1024 = one electrical cycle) | 10 | 1..48 | torque_test (mode 6) |
| 228 | Id_F0 | 0.1 Hz | 10 (1.0 Hz) | 0 refused (Test_Fault 1) | torque_test |
| 229 | Id_F1 | Hz | 30 | must be > F0, max 200, else refused | torque_test |
| 230 | Id_Decim | 0.5 ms ticks per record | 4 | 1..16 | torque_test capture |
| 231 | Id_Win | encoder counts (16384/rev) | 90 (about 2 deg) | abort window | torque_test |
| 232 | KP_Range | shift | 0 | 0/1/2 give kp = 0.0625 * 2^r * P; above 2 acts as 2 | servo.c |
| 233 | Damp_DB | 5 J/s per count | 12 (= 60 J/s) | 0 = no deadband | servo.c / motion.c |

Reg 74 Field_Damp is unchanged in meaning (kdamp = 0.0002 s x value) but now uses the LS slope.

**Mode 6 (IDENT).** Entry needs the same preconditions as modes 2-5: torque on, STS loop
settled, direction known, electrical alignment known. While it runs the STS position loop is
off (the test owns the output). The field is held at its entry angle `phi_hold` and a log
chirp is added to it as an absolute target:

- `T` = Test_Dur (reg 108), clamped to [1000, 12000] ms; `k = F1/F0`
- phase = `2*pi*F0*T/ln(k) * (exp(ln(k)*t/T) - 1)`
- envelope: raised-cosine taper of `min(0.25 s, 0.2*T)` at both ends
- target = `phi_hold + round(Id_Amp * env * sin(phase))` (ustep)

Abort: if the rotor moves more than Id_Win counts from where the chirp started, the joint is
limped and Test_Fault = 6 (RUNAWAY). If the commanded target ever gets more than 128 ustep
from the MSCNT-tracked field, Test_Fault = 15 (LOST_SYNC).

**Capture records** (12 bytes, same buffer and Cap_Idx/Cap_Win window as the torque tests; use
`Cap_Ctl = 2`): `t_us` u32 device clock (spacing = Id_Decim x 500 us), `enc` u16 raw encoder
(16384/rev), `delta` i16 = injected offset in ustep in force *before* that tick's command,
`omega` i16 in 0.001 rev/s, `flags` u16. About 3000 records, so 6 s needs decimation 4.

## 3. Bench procedure (you run this; the agent run had no hardware)

Safety first: forearm **off**, elbow motor **limp or unpowered**, clear the arm's swing area.
The arm free-wheels after torque off (about 75 deg of coast at speed). A window abort limps
the joint. Every script announces and waits for a typed YES.

**a. Build and flash.**
`cd firmware && STEP_SERVO_BUILD_DIR=$HOME/.cache/step_servo_build_ident ./build_rp2040.sh`
(from the main repo with the default cache dir the variable is not needed).
Expected: `firmware/build/step_servo.uf2` exists (about 138 KB). Enter BOOTSEL with a
1200-baud touch on the board's CONSOLE port (the `...x1` device), or hold the button while
plugging in. Then `cat firmware/build/step_servo.uf2 > /Volumes/RPI-RP2/fw.uf2`
(plain `cp` fails with "Permission denied"). The board reboots; check the console status line
and `python firmware/tools/sts_cli.py STS_PORT scan` lists ID 1, model 777.

**b. Preconditions.**
- Shoulder motor direction stored: `python firmware/tools/sts_cli.py STS_PORT learndir 1 5`
  (stored only if all 5 probes agree).
- Electrical alignment (a magnet property, so once is enough):
  `python firmware/tools/torque_align.py --port STS_PORT --rig arm --tl 800`.
  Expected: Align_Off about 755 on the shoulder (session 11: 755/757), saved to
  `media/bringup/torque_align_1.json`. `ident.py` restores that file, or runs ALIGN itself if
  it is missing.

**c. Identify.**
`python scara/ident.py --port STS_PORT --baud 115200 --rig arm --tls 500,1000 --amp 10 --f0 1 --f1 30 --dur 6`
Use `--baud 1000000` through the bus adapter. Expected output per Torque_Limit: wn (rad/s and
Hz), zeta, delay, fit quality, warnings; files in `scara/ident_runs/<stamp>_id1/`
(`capture_tl*.csv`, `fit_tl*.json`, `bode_tl*.png`) and the summary
`scara/ident_latest_id1.json`. The summary prints the `wn^2` vs Torque_Limit check
(`k_scaling_ok`, ratio within 0.7..1.3: wn^2 should roughly double from TL 500 to 1000).
Repeat once with `--amp 6` and once with `--amp 16`; wn and zeta should agree within a few
percent, otherwise the plant is amplitude-dependent and the fit warns about nonlinear
excursion. Numbers to compare against (report estimates, not targets): about 5.7 Hz,
zeta about 0.05, delay 3-5 ms. The fitted delay includes the half-tick zero-order hold
(about 0.25 ms). A resonance above `--f1` produces a warning: raise `--f1` (max 200).
Use `python scara/ident.py --replay CAPTURE.csv` to re-fit a saved capture offline.

**d. Damper sweep.** From the ident result compute
`kdamp = 2*(0.5 - zeta0)/wn` seconds and `Damp reg = kdamp / 0.0002`.
Worked example: zeta0 0.05, wn 35.8 rad/s gives 0.0251 s, reg about 126.
Tap-test with `python scara/ring_test.py STS_PORT 1 --damp 0,60,126,190 --stage 6 --say`
(it also writes reg 74 back to 0 on exit). Watch for chatter or buzz at the higher gains.
Expected from the host sim only: settle time falls with gain (1.15 s at 0, 0.30 s at 70,
0.065 s at 190 on the sim arm). If it chatters, back off. Then lower Damp_DB (reg 233) from 12
to 5 (60 J/s to 25 J/s) and repeat the tap test; keep it only if there is no chatter at rest.

**e. Raise P.** Only up to the bound `tune.py` shows: `P_max = 0.5*2*zeta_eff*wn / (0.0625*2^shift)`.
If the bound needs P above 254, set reg 232 = 1 (kp = 0.125*P) or 2 (0.25*P). `tune.py` does
this itself when an ident file exists: it sets KpRange, runs the bounded grid lowest P first,
and restores KpRange when auto-tune ends or is aborted. Without an ident file it runs the old
grid and says UNBOUNDED. Start `python scara/tune.py STS_PORT --id 1`; the **Ident (chirp)**
button runs the same identification from the GUI (confirm dialog, Esc aborts).

**f. Success criterion.** A +-20 deg step lands within +-3 counts (+-0.26 deg) within 0.5 s and
stays there. `tune.py` shows `band X.XXs` in the summary row (time to enter the band and stay),
with `OK` when it is at most 0.5 s on a step of at least 19.5 deg.

**g. Troubleshooting.**

| Test_Fault (reg 94) | Meaning | What to do |
|---|---|---|
| 1 | REFUSED (preconditions, or F0 = 0 / F1 <= F0 / bad registers) | torque on, wait until still, check regs 228/229, direction stored |
| 2 | NOT_ALIGNED | run `torque_align.py` or restore the JSON |
| 6 | RUNAWAY: rotor left the Id_Win window, joint limped | lower `--amp` or raise `--win` a little; check the arm is not against a stop |
| 9 | BAD_MODE | firmware does not know the mode: reflash the new image |
| 15 | LOST_SYNC | lower `--amp`; check MSCNT reads (cable/driver) |
| 20 / 21 | done (timer / host) | normal end |

`ident.py` warns when the peak excursion is large (nonlinear: sin torque is compressed above
about 0.6 rad electrical); repeat with a smaller `--amp`. After an abort the joint is limp
with `SERVO_FAULT_TEST`: a fresh torque enable clears it.

## 4. What is not done

- Observer / velocity estimator stage 2 (the report's alpha-beta observer on the damper path).
- Input shaper on the goal path.
- Mechanics (shorter bicep, belt gearing, rigid coupling).
- Elbow identification (elbow ident needs its own rig step and firmware on the elbow board).
- Two-joint Cartesian tuning.

## 5. Safety notes

- Window abort (Test_Fault 6) and host abort both limp the joint, and a limp arm coasts.
- Keep the forearm off and the elbow limp so the shoulder sees the load that the fit assumes.
- Do not run `ident.py` while `tune.py` holds the port (one process per port). Use the Ident
  button inside tune.py instead.
- `--sim-autoconfirm` works only on a `build/sim_pty` pty; never on a real port.

## 6. Test status at hand-off

All host tests: `cd firmware && make test 2>&1 | grep -E '^FAIL|checks passed'`.

| Point | Result |
|---|---|
| Baseline (before this work) | 113/120 |
| FEAT-001 (Test_Mode 6, regs 227-231) | 128/135 (+15 checks) |
| FEAT-002 (LS slope, regs 232/233) | 141/148 (+13 checks) |
| FEAT-003/004/005 (Python, docs) | 141/148, no firmware change |

The failing set is the same 7 stale old-contract tests in every row: goal beyond
Max_Angle_Limit; Present_Position wraps while limp; homing offset frame; inverted motor
reaches goal; inverted stored REVERSE; arm closed loop stable; Present_Load signed. They are
not regressions and must not be fixed by retuning the loop.

Golden hash: `GOLDEN_HASH` re-recorded 0x7968A047 -> 0x596CED4F because the damper-on
scenario now uses the LS slope. `golden_run(2)` (damper never enabled) is 0x459126E1, recorded
before the change and still equal after, which proves the damper-off path is unchanged.

Python scripts: `~/miniforge3/bin/python scara/test_ident_fit.py` (synthetic plants, wn/zeta
within 5%), `scara/test_tune_model.py` (5 tests). Sim end-to-end ident on `build/sim_pty`
agreed with the plant formula within 1.4%.
