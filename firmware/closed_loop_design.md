# Closed-Loop Motion Core — Design Document

**Scope:** rewrite `firmware/core/motion.c` + `firmware/core/motion.h` so the step_servo
is a *true continuous closed-loop stepper servo* (Mechaduino / MKS SERVO42 class):
every control tick reads the rotor angle from the encoder, runs a position/velocity
loop, and commands torque continuously with the encoder always in the loop. Validated
entirely in host simulation (`make test`). No hardware flashing. The RP2040 image must
still compile at the end but is not flashed.

**Status:** design only. Confidence tags per the global hardware-verification protocol.
Everything here is `[VERIFIED — source read]` against the files named, `[INFERRED]` where
it is a control-theory argument, or flagged `[FROM MEMORY]` where a register unit is not
yet datasheet-confirmed (carried over unchanged from the existing code).

**Revision note (post-review, rev 2):** revision 1 resolved the first review's 3 HIGH / 5 MEDIUM
/ 4 NIT. Revision 2 resolves the second review's remaining finding (`design_review.md`, verdict
CHANGES_REQUESTED, 1 HIGH / 2 NIT): the slip detector is re-driven from the **reference**
(`slip_err_j = cmd_pos − j_meas`, with `cmd_pos` integrating `vref`) rather than the `u`-emitted
`step_pos`, because under the rotor-referenced step law `step_pos` reaches a fixed point on a
sustained stall and could not trip (H1'); the jam and stuck-encoder walk-throughs (§7, §9.1) are
redone by substituting the actual update equations; the `< 1/3 rev` bound is re-derived on the
corrected detector (N5); and `lead_max` is stated inert (N6). The quantitative loop gains (§3.1.1)
and resonance numbers (§3.3) remain derived and tagged `[INFERRED — refine in sim]`; the
per-finding responses are in §13.

---

## 1. Why the current core is not a servo (the problem, confirmed against source)

`motion.c` today is a **trapezoidal trajectory generator feeding an open-loop step issuer**,
with the encoder used only as a supervisor. Reading the code:

- `follow_position` / `follow_stream` / `follow_velocity` advance an internal trajectory
  point `p` (and its velocity `v`) under velocity/acceleration limits. This is a *planner*,
  not a feedback law — `j_meas` never enters it.
- Steps are then issued so the **driver field** `field0_j + (step_pos-step0)*j_per_ustep`
  tracks `p + corr + lead`. The rotor is assumed to follow the field open-loop
  ("Bench runs showed the stepper follows to within ~1 deg when it isn't overloaded").
- The **only** places `j_meas` is consumed:
  1. *Slip supervision* — if `|j_meas - field|` exceeds `slip_thresh_j` (0.75 cycle), relabel
     the field by whole electrical cycles and restart the plan from `j_meas` at zero speed.
  2. *Integral correction* `corr` — integrates `p - j_meas` into a field offset, but **gated
     off during motion** (`at_rest || corr_in_motion`, and `corr_in_motion` defaults `false`).

So during a move the loop is **open** on the encoder. On the heavy direct-drive SCARA
shoulder (with its compliant coupling) this produces exactly the three failures the user
reported: **lag** (field runs ahead of a dead-reckoned plan, rotor trails with no feedback
to pull it back), **stalls** (when the open-loop field outruns the overloaded rotor by >3
full steps the supervisor relabels and the move "costs time"), and **runaway** (the one
time the integrator *was* enabled in motion, `corr` integrated the acceleration lag of the
heavy arm, pushed the field further ahead, threw the arm harder, and diverged at ~3× the
speed limit into slips — the `corr_in_motion` comment and `test_coupler` document this).

The fix is to make the field command a **continuous function of the measured encoder
error every tick**, structured so it is provably stable on the compliant plant, and to
retire the "plan open-loop, supervise with the encoder" split.

---

## 2. Chosen architecture (overview)

A **cascade of a reference generator feeding a PD + feed-forward torque law**, where
"torque" is realized as a bounded **field-advance ahead of the measured rotor**:

```
          goal / vcmd           ┌─────────────────────────┐
  host ─────────────▶ reference │ trapezoid / stream /     │  pref, vref, aref
                      generator  │ velocity ramp (planner) │ ───────────┐
                     └───────────┴─────────────────────────┘            │
                                                                        ▼
   encoder j_meas ──┬────────────────────────────▶  e = pref - j_meas   │
                    │                                 ev = vref - vmeas  │
                    │                            ┌──────────────────────┴───────┐
                    └──────── vmeas (filtered) ─▶│  u = Kp·e + Kd·ev             │
                                                 │    + Kff_v·vref + Kff_a·aref  │ (torque, J)
                                                 └──────────────┬───────────────┘
                                                                ▼
                                         field_adv = clamp(u, ±QUARTER_CYCLE·tl/1000)   (torque sat / IRUN)
                                                                ▼
                        desired field = j_meas + field_adv   ← rotor-referenced, continuous
                                                                ▼
                               steps this tick = round(desired_field/jpu) − step_pos    (bounded)
```

Key idea that makes this a real closed-loop stepper and not a planner: **the commanded
field is referenced to the *measured rotor* `j_meas`, not to an internally integrated
field counter.** The control output `u` is the *load angle* (field − rotor) we want to
hold, and load angle is proportional to torque (`torque ∝ sin(2π·load_angle/cycle)`). So
`u` is literally a torque command, bounded to the near-linear region.

This is the Mechaduino/SERVO42 structure: position error → PD (+ FF) → desired electrical
lead → microsteps. The reference generator keeps the STS3215 velocity/acceleration-limited
"move to a goal and stop" semantics the host expects (and the streamed-goal interpolation
that `servo.c` already builds); the feedback law is new.

### Position vs velocity: one loop, branched reference (OPEN DECISION (c) — decided)

**Decision: position and velocity modes share ONE feedback law and differ only in the
reference generator.** Rationale:

- The actuator and the stability problem are identical in both modes — a bounded
  field-advance against a measured rotor on a compliant plant. Duplicating the PD law
  for velocity mode would double the code that has to be proven stable and would drift.
- In **position mode** the reference generator produces `(pref, vref, aref)` from the
  trapezoid/stream planner, and the feedback law uses the full `Kp·e + Kd·ev + FF`.
- In **velocity mode** there is no absolute position the host commanded, but `Kp` stays
  **active** against a `pref` that **free-runs by integrating `vref`**. (The earlier draft said
  both "`Kp` disabled" and "`pref` free-runs correcting drift" — those are contradictory; the
  resolution is: `Kp` is **kept on**, and `pref` is made to track `vref` so the position error
  `e = pref − j_meas` is only ever *bounded drift*, never an absolute-position command.)
  Concretely, each tick in velocity mode: `pref += vref·tick_s` (the reference generator ramps
  `vref` from `vcmd` under the accel limit, exactly as `follow_velocity` does today), and the
  loop runs the full `u = Kp·e + Kd·ev + Kff_v·vref + Kff_a·aref` with `e = pref − j_meas`.
  Because `pref` advances at the same rate the rotor is asked to turn, `e` stays near zero and
  the active `Kp·e` term only pulls back the slow drift between commanded and achieved angle;
  the dominant steady-state terms are still `Kff_v·vref` (load angle to sustain the speed) and
  `Kd·ev` (damping). This holds speed (what `test_motion`'s velocity sub-test asserts, `v →
  commanded`) *and* rejects drift, with no separate controller and no position-hold promise —
  absolute position is not held in velocity mode, only velocity is. `i_hold` is active only when
  `vcmd == 0` and the rotor is stopped (the degenerate at-rest case).

Concretely: one `motion_tick`, one `compute_field_advance(e, ev, vref, aref)` helper, and a
`mode` switch that only selects how `pref/vref/aref` are produced — the position-error term is
**active in both modes**; the only difference is that velocity mode seeds `pref` by integrating
`vref` instead of planning toward a fixed `target`. This keeps `MOTION_POSITION` /
`MOTION_VELOCITY` exactly as the enum is today.

---

## 3. The control law in detail (OPEN DECISION (a) — decided)

### 3.1 Loop form: PD + velocity/accel feed-forward, NO free integrator

**Decision: PD on (position error, velocity error) plus velocity and acceleration
feed-forward. NO unconditional integral term in the motion path.** Reasoning:

- The old runaway was an **integrator that wound up on acceleration lag**. A free integral
  term on a lightly-damped compliant plant is the single most dangerous element — it adds
  −90° of phase exactly where the resonance needs phase margin, and it has no natural bound
  (the field-advance clamp bounds it, but only *after* it has already thrown the arm). We do
  not reintroduce that.
- A well-tuned **PD with feed-forward** eliminates the *need* for an integrator during
  motion: `Kff_v·vref` supplies the steady load-angle a moving rotor requires (this is what
  the existing `lead_s` feed-forward approximated, now folded into the loop), and `Kff_a·aref`
  supplies the extra load-angle to accelerate the inertia. With good FF, the PD only has to
  reject disturbance, so `e` stays small and bounded.
- **Static load (gravity on a tilted arm, friction)** is the one place an integrator is
  genuinely useful — a PD alone holds with a small steady offset. We keep a **tightly
  constrained integral term that is active ONLY at rest**, exactly the surviving behavior of
  the current `corr` (`at_rest`), with the same deadband and `corr_max` clamp. It is a
  *holding* integrator, not a *tracking* integrator: it is frozen and its state is bled
  toward zero whenever the reference is moving (`|vref| > 0`), so it can never accumulate
  acceleration lag. This preserves the `test_motion` "integral correction pulls a lagging
  shaft onto target" behavior and the real-arm static-hold need, without the in-motion
  runaway path.

So the law is:

```
u = Kp·e  +  Kd·ev  +  Kff_v·vref  +  Kff_a·aref  +  i_hold
```

where `e = pref − j_meas`, `ev = vref − vmeas`, `vmeas` is the filtered encoder velocity
(see §3.1.2), and `i_hold` is the rest-only holding integrator (see §3.4). All terms are in
**J** (STS position units); `u` is the desired field-advance (load angle) in J.

#### 3.1.1 Gain values, units, and the derivation that sets them `[INFERRED — refine in sim]`

The loop constants must have concrete starting values so the stability claim can be checked
and the "defaults 32/32/0 pass every §9 test with zero host tuning" requirement has a defined
entry point. These are derived from the modeled plant, tagged `[INFERRED]`, and the host-sim
tuning pass (§3.1.3) refines them — it does **not** start from nothing.

**Plant small-signal torque gain.** The step/dir actuator produces rotor acceleration
`a_rotor = Kt·u` for a small commanded load angle `u` (J), where `Kt = Km·2π/cycle_j`. From the
modeled constants (`Km = 60000` rotor-accel units per unit of `sin()`, `cycle_j = jpu·32 =
2.56·32 = 81.92 J`): `Kt = 60000·6.2832/81.92 ≈ 4.6e3 s⁻²` per J of load angle. (On the
rigid `arm_t` plant the same `A` plays the role of `Km`; `Kt` scales with `A`, so the gains
below are referenced to the mid-grid `A = 60000` and are intentionally conservative at the
`A = 160000` corner — a stiffer actuator only raises the achieved bandwidth.)

**Target bandwidth → Kp.** Treat the motor-side position loop as `a_rotor = Kt·Kp·e`, a
second-order system with natural frequency `ωn = √(Kt·Kp)`, so `Kp = (2π·f_bw)²/Kt`. For the
target `f_bw ≈ 20 Hz` (mid of the 15–30 Hz band, well above the 1.3–2.3 Hz arm mode):
`Kp = (2π·20)²/4.6e3 = 1.58e4/4.6e3 ≈ 3.4` J field-advance per J of position error.

**Damping → Kd.** For a well-damped loop (`ζ ≈ 0.7`, so it does not ring):
`Kd = 2·ζ·ωn/Kt = 2·0.7·125.7/4.6e3 ≈ 0.038` J field-advance per (J/s) of velocity error.

**Realizing these at the default registers (reg 21/22 = 32/32).** With the §5 mapping
`Kp = KP_SCALE·P_Coef`, `Kd = KD_SCALE·D_Coef`:

| constant | value | gives at reg = 32 | meaning |
|---|---|---|---|
| `KP_SCALE` | `0.10` | `Kp = 3.2` (`f_bw ≈ 19 Hz`) | J field-advance per J position error |
| `KD_SCALE` | `0.0012` | `Kd = 0.038` (`ζ ≈ 0.7`) | J field-advance per (J/s) velocity error |
| `KI_SCALE` | `6.25e-5` | `ki = 0.002` at reg = 32 (see N2/§3.4) | rest-only holding-integrator gain per tick |
| `Kff_v` | `0.030 s` (= `lead_s`, reg 72 trim) | load angle `= 0.030·vref` | ≈ the measured ~39 ms arm load angle, under-compensated |
| `Kff_a` | `1/Kt = 2.2e-4 s²` | load angle `= aref/Kt` | exact inertia feed-forward: the load angle that produces `aref` |

All values are in the loop's native J-units and are consistent with `tick_s = 0.0005 s`,
`jpu = 2.56 J`, `cycle_j = 81.92 J`. `Kff_a = 1/Kt` is not a free parameter: it is the load
angle that, through the plant gain `Kt`, produces exactly the reference acceleration `aref`, so
with perfect feed-forward the PD only has to reject modeling error and disturbance. `Kff_v`
reuses the existing `lead_s` plumbing (reg 72) so the bench trim knob still works (§8.2).

Sanity check against the saturation (§4): at `A = 60000`, `Kp·e` reaches the ¼-cycle clamp
(`±0.25·81.92 = ±20.5 J`) at `|e| ≈ 20.5/3.2 ≈ 6.4 J ≈ 2.5 microsteps` — i.e. the loop
commands full torque once it is ~2.5 microsteps behind, which is the intended "stiff but
saturating" behavior and keeps `e` small in normal operation.

#### 3.1.2 `vmeas` source and filter (derivative-path stability)

`vmeas` is **not** a new filter. It reuses `servo.c`'s existing `v_filt` — the single-pole IIR
`v_filt += 0.02·(v_inst − v_filt)` on the per-tick encoder difference, time constant
`τ = tick_s/0.02 = 0.025 s` (~25 ms, −3 dB at ~6.4 Hz). `servo.c` already computes it every
tick for Present_Speed; it now also writes it into `mo->vmeas` (added to the §8.2 list) *before*
`motion_tick`, so the loop and the telemetry use one consistent velocity estimate. Using the
existing estimate (rather than a second filter inside `motion_tick`) avoids two filters with
different phase and keeps the velocity the loop damps identical to the velocity the host reads.

**Phase-lag note for the stability argument.** A 25 ms single-pole filter contributes about
`arctan(2π·20·0.025) ≈ arctan(3.14) ≈ 72°` of lag at the 20 Hz crossover — large enough that
the `Kd` derivative term is the net phase lead, not the filter. This is why `KD_SCALE` is sized
for `ζ ≈ 0.7` (generous damping) rather than a marginal value: it buys back the filter lag. If
sim shows insufficient phase margin, the first lever is to shorten the filter (raise the 0.02
coefficient toward ~0.05, τ ≈ 10 ms) *for the loop copy only* while keeping Present_Speed at 25
ms; §3.1.3 names this as the tuning fallback. The filter constant is called out here because the
closed-loop phase margin depends on it as much as on `Kd`.

#### 3.1.3 Tuning procedure (reproducible, not ad hoc)

The sim pass starts from the §3.1.1 numbers and refines them against a fixed metric:

1. **Fix the gate.** The pass metric is: `test_arm` (all 9 grid points) and `test_coupler`
   (1.3/1.8/2.3 Hz) PASS — no slip, no fault, `worst_err < 3 J` (arm) / `< 30 J` (coupler),
   `hold-excursion < 35 J`, `peak speed < 400 J/s` — **at the default registers 32/32/0.**
2. **Sweep `KP_SCALE`** over ±2× of 0.10 (0.05 … 0.20) with `KD_SCALE` held, and record the
   `test_arm` worst-case end-error and peak speed and the `test_coupler` hold-swing. Pick the
   `Kp` that minimizes end-error without the peak speed or hold-swing climbing (the onset of
   climb is the resonance re-excitation ceiling — this is the empirical form of the §3.3
   gain-margin guard).
3. **Sweep `KD_SCALE`** over 0.5×…2× of 0.0012 at the chosen `Kp`; pick the smallest `Kd` that
   holds the coupler hold-swing bounded and keeps `test_arm` ring-down monotone (no overshoot
   growth across the 1.3→2.3 Hz band).
4. **Phase-margin fallback:** if no `(Kp, Kd)` pair clears both gates, shorten the loop's
   `vmeas` filter (§3.1.2) and repeat — the 25 ms lag is the most likely culprit.
5. **Freeze** `KP_SCALE/KD_SCALE/KI_SCALE/Kff_a` as compile-time constants and record the final
   numbers (replacing the `[INFERRED]` values above) with the `make test` summary line.

The `[INFERRED]` tag stays on the numeric values until this pass has run; the *structure*,
*units*, and *derivation method* are fixed by this document and are not a tuning degree of
freedom.

### 3.2 Why PD, not PID, is stable where the old loop ran away (STABILITY ARGUMENT)

Model the motor-side plant as the encoder (`j_meas = thm`, motor rotor) driven by stepper
torque `T ≈ Kmotor·sin(2π·(field−thm)/cycle)`, with `field = thm + u`, so for small `u`,
`T ≈ (2π·Kmotor/cycle)·u`. The rotor has inertia and light damping. Our law sets
`u = Kp·e + Kd·ev + FF`. Substituting `e = pref − thm`, `ev = vref − ẇthm`:

- `Kp` acts as a **spring** pulling the rotor toward `pref` → raises stiffness.
- `Kd` acts as a **damper** on the error velocity → adds the phase lead that stabilizes the
  closed loop. A pure `Kp` (proportional-only) servo on an under-damped plant rings; the
  `Kd` term is what buys the phase margin. This is the structural reason the loop is stable.
- Feed-forward does not affect the characteristic equation (it is an exogenous input), so it
  improves tracking without touching stability.

**Contrast with the old in-motion integrator.** The old `corr` integrated `p − j_meas`
(plan minus measured) *continuously during the move*. During acceleration the rotor lags the
plan by a load angle proportional to `aref` (the inertia reaction). The integrator sees that
lag as a persistent error and keeps adding field-advance. More field-advance = more torque =
the arm accelerates harder = overshoots = the integrator (now wound up) drives it past the
speed limit, slips a cycle, and the supervisor restarts — the observed ~3× runaway. In
transfer-function terms, the integrator added a pole at the origin (−90° phase) to a plant
that already had a lightly-damped resonance; the phase margin went negative at the resonance
and the loop became unstable. **Our PD has no integrator in the motion path, adds *positive*
phase via `Kd`, and the only integral (`i_hold`) is frozen whenever `vref ≠ 0`** — so the
"integrate the acceleration lag" mechanism is structurally absent.

### 3.3 Rejecting the compliant shoulder coupling (1.3–2.3 Hz resonance)

The encoder is on the **motor side** of a torsional spring+damper to the arm inertia
(confirmed by `coupler_t` in `test_servo.c`: `coupler_in` reads `thm`, the motor rotor; the
arm `tha` swings behind the spring `k`). The coupling resonance is `f_res = (1/2π)√(k/Ja) ≈
1.3–2.3 Hz`. Two facts make this rejectable without runaway:

1. **We servo the quantity we measure.** The loop closes on `thm` (the motor rotor /
   encoder), *not* on the arm. The arm's resonance reflects a torque back onto the motor
   that perturbs `thm`, but it appears to the loop as a **disturbance at 1.3–2.3 Hz**, and
   our job is only to keep `thm` on its reference and let the spring settle the arm. We do
   **not** try to actively damp the arm mode through the spring (that would require the arm
   state, which we cannot see, and is what invites instability).
2. **The loop bandwidth is kept well above the resonance, and the resonance is well inside
   the loop's roll-off.** At 2 kHz tick the loop can comfortably run a position-loop
   bandwidth of ~15–30 Hz. The 1.3–2.3 Hz arm mode is **below** the loop bandwidth, so the
   PD simply holds the motor rotor stiff against it — the spring reaction is a slow, bounded
   disturbance the stiff motor loop rejects, and the arm rings down on its own `zeta≈0.08`.
   Crucially, because there is **no in-motion integrator**, a 1.3–2.3 Hz oscillation in `e`
   cannot accumulate; it is a zero-mean disturbance that the bounded PD output tracks and
   releases each cycle.

**The resonance/anti-resonance pair, in numbers, for the modeled plant `[INFERRED]`.** The
`coupler_t` constants are `Jm = 1, Ja = 8, zeta = 0.08`, with `k_phys = Ja·(2π·f_res)²` chosen
so the bare arm-on-spring resonance is `f_res`. The two-inertia pair the *motor loop* sees is:

- **Anti-resonance** (arm absorbs, motor rotor is a node): `ω_ar = √(k_phys/Ja) = 2π·f_res`,
  i.e. the anti-resonance sits exactly at `f_res` (1.3 / 1.8 / 2.3 Hz) by construction.
- **Resonance** (both inertias swing against the spring):
  `ω_r = √(k_phys·(Jm+Ja)/(Jm·Ja)) = 2π·f_res·√((Jm+Ja)/Jm) = 2π·f_res·√9 = 3·2π·f_res`.
  For the 1.8 Hz case: anti-resonance 1.8 Hz, resonance **5.4 Hz**; for 1.3 Hz → 3.9 Hz;
  for 2.3 Hz → 6.9 Hz.

**Where the default-gain crossover lands.** The §3.1.1 default is `f_bw ≈ 19 Hz` (`Kp = 3.2`),
which is **above** the whole resonant pair (the highest resonance in the band is 6.9 Hz). This
is the *stiff* regime: the motor loop is high-bandwidth relative to the compliant mode, so the
rotor is held rigidly and the arm's reflected spring torque is a slow (≤6.9 Hz), bounded
disturbance that the loop rejects while the arm rings down on `zeta ≈ 0.08`. Running the
crossover *above* rather than *below* the pair is the correct and safer choice here because we
servo the **measured** (motor) side and do not attempt to damp the arm through the spring; the
hazard a notch/anti-resonance would pose only appears if the loop tried to control the arm
state, which it does not. The invariant the tuning pass must preserve (§3.1.3 step 2) is that
raising `Kp` does **not** make the `test_coupler` hold-swing or peak motor speed climb — the
onset of climb is the empirical anti-resonance re-excitation ceiling and bounds `Kp` from above.

**Hard limiter as the final guarantee.** Independent of gain, the field-advance saturation (§4)
clamps the output to ±¼ cycle, so the torque injected per tick is bounded and cannot build an
unbounded oscillation. The existing slip supervisor (§7) remains the final backstop: if the
loop ever did lose sync, it relabels by whole cycles and restarts rather than running away.

The host-sim A/B (`test_coupler`, §9) is the proof obligation: the new loop must **settle**
(no slip, no fault, arm within tolerance of each goal) across 1.3 / 1.8 / 2.3 Hz, where the
old continuous-correction loop was "unstable."

### 3.4 Rest-only holding integrator (keeps static-load correction, kills runaway)

Identical in spirit to the surviving `corr` term:

- Active only when the reference is at rest: `mode == POSITION && vref == 0 && pref == target`
  (and in velocity mode when `vcmd == 0` and the rotor is stopped).
- Deadband ~0.6 microstep (prevents one-microstep dither — the `test_motion`
  "holds still when the target is between microsteps" check depends on this).
- Clamped to `i_max` (keep `0.375·cycle` = 1.5 full steps, below the slip threshold).
- Gain `ki` per tick, default `0.002` (≈250 ms time constant at 2 kHz), host-trimmable via
  reg 23 by the exact formula in §5 (`ki = (I_Coef==0) ? 0.002 : 6.25e-5·I_Coef`).
- **Frozen and decayed when moving:** on any tick with `|vref| > ε`, do not integrate; bleed
  `i_hold *= 0.999` toward zero so a stale rest offset doesn't kick the start of the next move.

This is the *only* integral anywhere in the core, and it is provably bounded (clamped) and
provably cannot wind up on motion (frozen while moving).

---

## 4. Torque limit / IRUN mapping (the ¼-cycle saturation)

Torque is `T ∝ sin(2π·load_angle/cycle)`, maximal at `load_angle = cycle/4` = 8 microsteps =
1 full step of lead. Beyond ¼ cycle the torque *falls* and the motor is about to slip, so
**¼ cycle is the natural, hard saturation** of the control output:

```
QUARTER_CYCLE = 0.25 · cycle_j                      (= 8 microsteps = 1 full step)
field_adv_max = QUARTER_CYCLE · (tl / 1000)         (tl = effective Torque_Limit, 0..1000)
u = clamp(Kp·e + Kd·ev + Kff_v·vref + Kff_a·aref + i_hold, −field_adv_max, +field_adv_max)
```

- The **near-linear** region is `|load_angle| ≲ ¼ cycle`; we saturate exactly there, so the
  `T ∝ sin(·) ≈ linear` assumption used in the stability argument holds across the whole
  operating range. (The old `lead_max = 0.25·cycle` encoded the same "1 full step = max-torque
  load angle" fact; we now make it the *controller saturation*, not just a feed-forward clamp.)
- **IRUN** (coil current, set over UART from `Torque_Limit`/`Max_Torque_Limit` in `servo.c`)
  sets the *physical* torque available at a given load angle. It stays exactly where it is in
  `servo.c` (`out->irun_cs = tmc_cs_from_ma(...)`). The field-advance clamp additionally
  scales with `tl/1000` so that commanding a low Torque_Limit both lowers IRUN *and* limits
  the commanded load angle — the two together give a clean torque ceiling. (This is a small
  addition: `motion.h` gains a `field_adv_max` that `servo.c` sets each tick from `tl`.)
- **Sub-microstep field positioning / dithering (OPEN DECISION (b) — decided):** the control
  output `u` is continuous, but step pulses are quantized to whole microsteps
  (`J_PER_USTEP = 2.56` J ≈ 0.225° at the output). **Decision: do NOT add dithering /
  micro-PWM of the field for finer positioning.** Reasons: (1) at rest the holding integrator
  + deadband already places the rotor as close as the microstep grid allows, and the
  `test_motion` dither check explicitly requires we do *not* oscillate the last microstep;
  (2) 0.225° resolution is far finer than the STS unit the host reads (4096/rev = 0.088°,
  and the host rounds Present_Position to whole units anyway) and far finer than the
  compliant coupling's own backlash/flex; (3) dithering injects a periodic disturbance into a
  lightly-damped resonant plant — the opposite of what we want. The microstep grid is the
  positioning resolution; the *control* is continuous in the error, quantized only at the
  final pulse-emission step (standard for a step/dir closed-loop stepper).

  **No separate fractional accumulator is needed — and none is added.** The desired field is
  recomputed every tick from the live float `j_meas` as `desired_field = j_meas + u` (a fresh
  value each tick, not an integrator), and the emitted steps are
  `steps = round(desired_field/jpu) − step_pos`, `step_pos += steps`. The sub-microstep rotor
  position is already carried in `j_meas` to full float precision (the encoder is 16384
  counts/rev → 0.25 J resolution, finer than a 2.56 J microstep), so the round-off of the
  *previous* tick is reflected in *this* tick's `j_meas` and the control naturally re-closes on
  it — there is no accumulated positioning drift, because nothing is accumulated across ticks
  except the integer `step_pos`, which is exactly the count of pulses physically emitted.
  Contrast with the old code, where the remainder lived implicitly in the planner float `p`
  (`des = step0 + round((p + corr + lead − field0_j)/jpu)`); the new law moves that role to
  `j_meas` because the field is now rotor-referenced. **No `float desired_field` / `step_resid`
  field is introduced** (see §8.1); `desired_field` is a per-tick local in `motion_tick`, and
  `j_meas` is the carrier. This is stated explicitly here because §6/§10 refer to the remainder
  being "carried in the float": that float is `j_meas`, not a new accumulator.

---

## 5. STS3215 PID register mapping (regs 21/22/23)

The host sets loop gains through three 8-bit registers: `P_Coef` (reg 21, default 32),
`D_Coef` (reg 22, default 32), `I_Coef` (reg 23, default 0). Map them to the loop gains so
the firmware honors them while keeping safe defaults:

| Register | Loop gain | Mapping | Default (reg=32/32/0) |
|---|---|---|---|
| `P_Coef` (21) | `Kp` (J field-advance per J position error) | `Kp = KP_SCALE · P_Coef` | tuned so reg 32 = the nominal stiffness proven in sim |
| `D_Coef` (22) | `Kd` (J field-advance per (J/s) velocity error) | `Kd = KD_SCALE · D_Coef` | tuned so reg 32 = the nominal damping proven in sim |
| `I_Coef` (23) | `ki` for the **rest-only** holding integrator | see formula below | default reg **0** → `ki = 0.002` (built-in) |

- `KP_SCALE`, `KD_SCALE`, `KI_SCALE` are compile-time constants chosen in the host-sim tuning
  pass so that the **default registers (32/32/0) give the gains that pass every §9 test**.
  This means an unconfigured servo (what LeRobot sees out of the box) is stable on the arm
  with zero host tuning — a hard requirement.
- `I_Coef` maps **only** to the rest-only holding integrator gain, never to an in-motion
  integrator. **(N2) Exact precedence:** `reg23 == 0` resolves to the built-in default
  `ki = 0.002` (the value the current `corr_gain` uses, ~250 ms time constant at 2 kHz); any
  `reg23 > 0` **replaces** (does not scale) the default with `ki = KI_SCALE · I_Coef`, where
  `KI_SCALE = 6.25e-5` so the default register value 32 would also map to `0.002` (`32 ·
  6.25e-5 = 0.002`) — i.e. the built-in and the formula agree at the nominal setting, and the
  host can trim `ki` up or down from there. In one line:
  `ki = (I_Coef == 0) ? 0.002 : KI_SCALE · I_Coef`. If the host writes a large `I_Coef`, the
  worst case is a faster (still clamped to `i_max`, still rest-only) static-load correction — it
  can never recreate the motion runaway.
- Velocity-feed-forward and accel-feed-forward gains (`Kff_v`, `Kff_a`) are **not** exposed as
  STS registers (the STS3215 has no such registers); they are internal constants derived from
  the measured plant (the ~39 ms load angle → `Kff_v`; the inertia → `Kff_a`), tuned in sim.
  The existing `Field_Lead_ms` vendor register (reg 72) is **repurposed as the `Kff_v`
  trim** so the bench tuning knob the firmware already surfaces still works (see §8).

`servo.c` reads regs 21/22/23 each tick (it already reads many registers in phase 2) and
writes `Kp/Kd/Ki` into the `motion_t` before `motion_tick`. [FROM MEMORY] note retained: the
*exact* Feetech interpretation of P/D/I counts is not datasheet-confirmed; the scales are our
own and documented as such, which is acceptable because the host (LeRobot) uses the defaults.

---

## 6. Torque-enable behavior: no snap (align field to measured rotor)

**Requirement:** when torque engages, the commanded field must start at the *measured rotor*,
so there is no jump/snap that rings the compliant arm.

In the new rotor-referenced law this is almost automatic, but must be made explicit:

- `motion_anchor(m, j_meas)` already sets `p = j_meas, v = 0`. We extend it to also set the
  **field reference to the measured rotor**: on (re)anchor, `step0 = step_pos`,
  `field0_j = j_meas`, `pref = j_meas`, `cmd_pos = j_meas`, `vref = aref = 0`, `i_hold = 0`,
  `vmeas = 0`. No
  separate desired-field accumulator is seeded (there is none — §4/§8.1): the no-snap
  guarantee falls straight out of the rotor-referenced formula. On the first enabled tick
  `e = pref − j_meas = 0`, `ev = vref − vmeas = 0`, feed-forward is 0, `i_hold = 0`, so `u ≈ 0`,
  hence `desired_field = j_meas + 0 = j_meas` and `steps = round(j_meas/jpu) − step_pos`. The
  only reason that is not identically zero is the sub-microstep remainder between `j_meas` and
  the microstep grid, which is at most ½ microstep — i.e. the first tick emits **0 or ±1
  microstep**, never a burst. The field therefore sits on the rotor to within half a microstep
  at enable, with no commanded jump.
- `servo.c` already calls `motion_anchor` while disabled (`motion_tick` anchors every tick
  when `!enabled`) and sets Goal_Position = present on the enable edge. That stays. The new
  requirement is only that the *field reference* is the measured rotor at the enable instant,
  which the rotor-referenced formulation gives for free (the desired field is `j_meas + u`,
  and `u = 0` when error is zero at anchor).
- This **removes** the old "enable snap" where the field came up at the driver's microstep
  counter: there is no free-running field counter any more; the field is always `j_meas + u`.
  The `arm_t`/`coupler_t` plants model the physical snap via `snap_j` (the rotor can be up to
  ~40 counts from where the field *physically* energizes); the control cannot prevent the
  *physical* micro-snap of the chopper, but it must not *command* any additional jump, and it
  must then servo the resulting small error down smoothly (PD, no integrator kick). §9's
  "survive a torque-enable from an arbitrary rotor angle without a jump" test gates this.

---

## 7. Slip/stall protection and telemetry — preserved

All of the encoder supervision and telemetry stays, with only the internal bookkeeping
updated to the new formulation:

- **Slip detection — ONE mechanism, re-specified for the rotor-referenced law, driven by the
  *reference*.** The old detector tripped on a free-running field (`field0_j +
  (step_pos−step0)·jpu`) diverging from `j_meas`. That quantity no longer exists: the field is
  reconstructed each tick as `j_meas + u` with `u` hard-clamped to ¼ cycle, so
  `|j_meas − (j_meas + u)| = |u| ≤ 0.25·cycle` **always** and a `> 0.75·cycle` test on it can
  never fire.

  **The detector must be driven by the quantity that keeps advancing when the rotor cannot
  keep up — the commanded *reference* trajectory, not the emitted steps.** This is the
  correction from the design review (H1'): the naive "accumulated commanded-vs-achieved step
  error" `(step_pos−step0)·jpu − (j_meas−field0_j)` does **not** work, because `step_pos` is
  `u`-driven and `u` chases an *absolute* target `j_meas + u`. Substituting the actual
  step-emission law (§4/§6) `steps = round((j_meas + u)/jpu) − step_pos` with `j_meas` frozen
  and `u` saturated constant at `+0.25·cycle` (= 8 µsteps): entering the stall the controller
  holds so `step_pos ≈ round(j_meas/jpu)`; **tick 1** emits
  `round((j_meas + 8µsteps)/jpu) − step_pos = +8` and `step_pos += 8`; **tick 2 onward** emits
  `round((j_meas + 8µsteps)/jpu) − step_pos = 0`, because `step_pos` has already reached the
  absolute target and neither `j_meas` nor `u` moves. So `step_pos` reaches a **fixed point
  after one tick** and a `step_pos`-based error saturates at `0.25·cycle`, never reaching
  `0.75·cycle`. The emitted microsteps are rotor-referenced *by design* (§2), and that is
  exactly why they cannot be the slip accumulator.

  So the **slip quantity is reference-driven** while the **emitted microsteps stay
  rotor-referenced** (unchanged — §4/§6). Keep a dedicated accumulator `cmd_pos` that
  integrates the reference every tick, seeded at the rotor at anchor:

  ```
  at motion_anchor:   cmd_pos = j_meas
  each tick:          cmd_pos += vref · tick_s              /* in POSITION mode, cmd_pos tracks pref */
                      slip_err_j = cmd_pos − j_meas
  ```

  Equivalently `cmd_pos` is `pref` (the reference generator already integrates `vref` into
  `pref` toward `target`); `slip_err_j = pref − j_meas`. The reference keeps ramping toward the
  goal **independent of `j_meas`** (the planner never consults the rotor), so when the rotor
  tracks, `pref − j_meas` stays small (bounded by the load angle `u/Kp`); when the rotor is
  jammed/overloaded, `pref` keeps advancing while `j_meas` is frozen and `slip_err_j`
  **grows monotonically without bound** at the reference velocity until it crosses
  `0.75·cycle`. This is the key distinction from the retired `step_pos` form: `step_pos` chases
  an absolute rotor-referenced target and reaches a fixed point under a stall, whereas `pref`
  (the reference) never stops advancing toward the goal.

  On `|slip_err_j| > slip_thresh_j` (0.75·cycle, keeping the existing speed-dependent margin
  `+|vref|·tick_s`): relabel by whole cycles — `cyc = round(slip_err_j/cycle_j); field0_j +=
  cyc·cycle_j; slips++` — and **restart the reference from the measured rotor: `pref = j_meas,
  cmd_pos = j_meas, vref = 0, i_hold = 0`.** Resetting `cmd_pos = j_meas` (together with
  `pref = j_meas`) is what makes each relabel bound the physical advance (§ stall-fault bullet)
  and lets `slip_err_j` restart accumulating for the next slip event. This keeps the same
  whole-cycle relabel and the same `m->slips` counter the current code and all downstream tests
  use; only the *tripping quantity* changed — from the free-running-field residual to the
  **reference-minus-measured** error `pref − j_meas`.

  **Jam walk-through (substituting the actual update equations).** Joint jammed, `j_meas`
  frozen at `j0`. The reference generator ignores `j_meas` and ramps `pref` toward `target`
  under the accel limit: after the first few ticks `vref` reaches `vmax`, so
  `pref += vmax·tick_s` every tick and `slip_err_j = pref − j0` grows by `vmax·tick_s` per tick
  (and even at the start, while `vref` is ramping, it grows). It crosses `slip_thresh_j =
  0.75·cycle` (= 61.4 J) after `Δpref / (vmax·tick_s)` ticks — e.g. at `vmax ≈ 2 rev/s =
  8192 J/s` and `tick_s = 0.0005 s`, `pref` advances 4.1 J/tick, so `slip_err_j` crosses 61.4 J
  in ~15 ticks (well inside `SERVO_STALL_WINDOW`). On the trip, `cyc = round(slip_err_j/cycle_j)
  ≥ 1`, `slips++`, and `pref = cmd_pos = j0` resets the accumulator; `pref` then ramps again and
  the next slip follows, so `slips` accumulates at the reference-driven rate the `servo.c` stall
  supervisor (`SERVO_STALL_SLIPS` within `SERVO_STALL_WINDOW`) needs. The emitted microsteps are
  still `steps = round((j0 + u)/jpu) − step_pos` with `u` clamped at `+0.25·cycle`, so the
  *field* never runs more than ¼ cycle ahead of the frozen rotor — the control output stays
  rotor-referenced and bounded while the *supervisor* trips on the advancing reference.

- **Stall fault.** Unchanged and lives in `servo.c` (`SERVO_STALL_SLIPS` within
  `SERVO_STALL_WINDOW` → `SERVO_FAULT_STALL`, torque drops). The stuck-encoder runaway bound
  (`< 1/3 rev`) is preserved by the **combination of the reference-driven relabel and the
  ¼-cycle clamp on `u`**: `u` saturates at ¼ cycle, so the commanded field — and therefore the
  rotor it can drag — sits at most ¼ cycle ahead of `j_meas` at any instant. Each slip relabel
  resets `pref = cmd_pos = j_meas`, so the reference cannot carry the field further than ¼ cycle
  beyond the measured rotor between relabels; the physical shaft therefore walks forward by at
  most `≤ 0.25·cycle` per stall event. After `SERVO_STALL_SLIPS` events the stall fault fires
  and torque drops, so the total physical advance is at most `SERVO_STALL_SLIPS · 0.25·cycle` —
  well inside 1/3 rev (1365 J ≈ 16.7 cycles), exactly as the existing `test_servo` check
  requires (`fabsf(shaft−start) < 1500`). The bound is **no looser** than today and is bounded
  by the same ¼-cycle advance-per-event the old `lead_max`/plan allowed; the design does not
  claim a numerically *tighter* bound (the earlier draft's "tighter" assertion is withdrawn —
  the clamp value is the same ¼ cycle, so the bound is the same, not tighter). (N5: this bound
  is now derived on the *corrected* detector — relabels actually occur, each resetting
  `pref = cmd_pos = j_meas`, so the per-event advance is genuinely clamped to ¼ cycle.)
- **`last_err`** (for Present_Load) — **meaning changes; this is a deliberate behavior change,
  not "unchanged."** Keep the struct field `last_err`, but set it to the **active torque
  command**: `last_err = −u` (so a positive commanded advance `u > 0`, which is the loop pushing
  the rotor in `+`, gives `last_err < 0`). This is a genuine semantic shift: the old `last_err =
  j_meas − field` was a *supervision residual* that sat near 0 whenever the loop tracked well,
  so Present_Load read ~0 at an unloaded hold; the new `last_err = −u` is the commanded load
  angle, which is **nonzero whenever the loop holds against gravity/friction or accelerates** —
  so Present_Load will now report real load during normal moves and loaded holds. That is the
  more physically correct reading (load angle ∝ torque), but it is a change in what the register
  reports and is called out as such.

  **Sign re-derivation against `sts_load_from_err` / `servo.c`.** `servo.c` computes `lerr =
  mo->last_err; load = sts_load_from_err(lerr, FULLSTEP_J); load_signed = lerr>0 ? −load : load`
  (`sts_load_from_err` takes the magnitude; the sign is applied externally). With `last_err =
  −u`: a positive push `u > 0` → `lerr < 0` → `load_signed = +load`. The Feetech convention this
  code already implements is "positive Present_Load for torque applied in the `+` direction," so
  `+u → +load` is correct and **no change to `servo.c`'s sign logic is needed** — but `servo.c`
  must now be understood to publish a nonzero load during motion, and the §9 test in 9.2 item 6
  asserts the sign and nonzero magnitude during a loaded move so this is pinned rather than left
  unconstrained.
- **Present_Position / Present_Speed / Moving.** Entirely owned by `servo.c` and untouched in
  meaning: Present_Position from the unwrapped encoder, Present_Speed from the filtered
  encoder velocity, Moving from `motion_moving()` OR the shaft-still window. `motion_moving()`
  keeps its contract (true while `vref≠0` or position not yet at target). The STS register
  semantics in `servo.c` are unchanged.

---

## 8. Integration surface (motion.h / servo.c changes)

The goal is a **minimal, explicit** interface change; `servo.c`'s STS register semantics stay
identical in meaning.

### 8.1 `motion.h` — struct/API changes

Add (new fields, consumed by the new law):

```c
/* loop gains (set by servo.c each tick from regs 21/22/23 and plant constants) */
float kp;            /* J field-advance per J position error         (from P_Coef) */
float kd;            /* J field-advance per (J/s) velocity error      (from D_Coef) */
float ki;            /* rest-only holding-integrator gain             (from I_Coef) */
float kff_v;         /* velocity feed-forward (load-angle per J/s)    (from reg 72 trim) */
float kff_a;         /* accel feed-forward (load-angle per J/s^2)     (plant constant) */
float field_adv_max; /* torque saturation this tick = 0.25*cycle * tl/1000 */

/* reference generator outputs (internal, but exposed for telemetry/debug) */
float pref, vref, aref;   /* position/velocity/accel reference this tick (J, J/s, J/s^2) */
float vmeas;              /* filtered encoder velocity used by the loop (J/s); servo.c copies
                             its v_filt (~25 ms, §3.1.2) here each tick before motion_tick */
float i_hold;             /* rest-only holding integrator state (J) */
float cmd_pos;            /* reference-driven slip accumulator (J): integrates vref, seeded at
                             j_meas on anchor; slip_err_j = cmd_pos − j_meas (§7). Equals pref
                             in POSITION mode; a dedicated field so velocity mode and the
                             relabel reset are explicit. */
```

**No `float desired_field` / `step_resid` field is added** (§4, M2): the desired field is a
per-tick local `desired_field = j_meas + u`, and the sub-microstep remainder is carried by the
live `j_meas`, not an accumulator. Only the integer `step_pos` persists across ticks as the
physical pulse count.

Keep (unchanged meaning): `tick_s, j_per_ustep, cycle_j, slip_thresh_j, max_steps_per_tick,
enabled, mode, target, vcmd, vmax, amax, p, v, field0_j, step0, step_pos, last_err, slips`.
`field0_j`/`step0`/`step_pos` are retained as the **step-emission bookkeeping** (net microsteps
physically emitted, `steps = round((j_meas+u)/jpu) − step_pos`, §4/§6); they are **no longer the
slip-trip quantity** — the slip detector now trips on `slip_err_j = cmd_pos − j_meas` (§7,
reference-driven), not on `(step_pos−step0)·jpu + field0_j − j_meas`. `field0_j` stays only as
the whole-cycle relabel anchor the slip relabel adjusts. `p, v` remain the reference-generator
working state (the planner that produces `pref/vref`); `last_err` is now set to `−u` (§7).

Repurpose / retire:
- `corr`, `corr_gain`, `corr_max` → **renamed to `i_hold`, `ki`, `i_max`** (same role, now the
  only integrator and explicitly rest-only). Keep `i_max` default `0.375·cycle`.
- `corr_in_motion` → **removed from behavior but KEPT as a struct field** so `test_coupler`'s
  A/B compiles and still toggles a knob. New meaning: when `true`, the loop additionally runs
  the holding integrator (`i_hold`) during motion (the *old* dangerous behavior) — so the A/B
  test can still demonstrate "continuous rest-only is stable, the old in-motion integrate is
  not." Default `false`. **(N1) `motion.h`'s comment on this field must be rewritten** to state
  this new meaning explicitly and note the historical meaning (integrate the encoder correction
  during motion) is retired, so the two uses of the name don't confuse a future reader — the
  field is now an A/B *diagnostic knob*, not a shipping behavior switch.
- `vff` → **kept**; the reference generator still produces a velocity feed-forward for
  streamed goals, now consumed by `kff_v` as well as the stream planner.
- `lead_s`, `lead_max` → **retired as a separate field-lead mechanism**; the load-angle
  feed-forward they provided is now `kff_v·vref` inside the loop. **Keep `lead_s`/`lead_max` as
  struct fields** so `servo.c`'s existing `mo->lead_s = ...` line and the `test_stream` lead
  sweep still compile and work unchanged. Per the N3 decision (§8.2 item 3): `servo.c` keeps
  writing `mo->lead_s`, and `motion.c` derives `kff_v = lead_s` internally (so `Field_Lead_ms`
  / reg 72 is the `Kff_v` trim knob). This preserves the vendor register, the config field
  `cfg.lead_s`, and the `test_stream` "field lead removes the delay" check with **no** new host
  wiring — `servo.c` does not set `mo->kff_v`.
  **(N6) `lead_max` is now inert:** `lead_s` is still read (as the `kff_v` source), but
  `lead_max` is **no longer read by any code path** — the new law has no `lead` term to clamp
  (the load-angle feed-forward is `kff_v·vref` folded into `u`, and the only output clamp is
  `field_adv_max`, §4). `lead_max` is retained purely for struct/source compatibility
  (`motion_init` may still set it) and must not be re-wired by a future reader as a second
  output clamp. This is documentation hygiene, not a build risk (`-Werror` flags unused
  *locals*, not unused struct members).

API: `motion_init`, `motion_anchor`, `motion_tick`, `motion_moving` keep their **exact
signatures** (`servo.c` calls them unchanged). `motion_init` gains initialization of the new
gains to safe defaults; `motion_anchor` additionally zeroes `i_hold`, `vref/aref`, `vmeas`, and
**seeds the slip accumulator and reference at the rotor** (`pref = cmd_pos = j_meas`), so the
first enabled tick has `slip_err_j = cmd_pos − j_meas = 0` (no false slip) alongside the
no-snap `e = pref − j_meas = 0` (§6).

### 8.2 `servo.c` — changes

Minimal, and no STS register semantics change:

1. In `servo_tick`, after reading the control-table registers it already reads, also read
   `P_Coef`/`D_Coef`/`I_Coef` (regs 21/22/23) and set `mo->kp/kd/ki` via the §5 scales.
2. Set `mo->field_adv_max = 0.25f*CYCLE_J * tl/1000` where `tl` is the effective
   `Torque_Limit` already computed for IRUN (reuse the existing `tl` variable).
3. **(N3) Decided:** `servo.c` keeps setting `mo->lead_s` from `Field_Lead_ms` exactly as it
   does today (the existing `mo->lead_s = (float)(lead_ms...)·0.001f` line is unchanged), and
   `motion.c` derives `kff_v = lead_s` internally inside `motion_tick`. This is the smaller
   `servo.c` diff (no new assignment there) and keeps the reg-72 bench trim wired through the
   same field it already uses. `servo.c` does **not** set `mo->kff_v` directly.
4. Also feed the loop the velocity estimate it damps on: `mo->vmeas = s->v_filt` (§3.1.2).
   Today `servo.c` updates `v_filt` *after* `motion_tick`; move that update to *before* the
   "compute (no lock)" block that calls `motion_tick` (it only depends on `s->j_meas` and
   `s->j_prev`, both available by then), then set `mo->vmeas = s->v_filt`. This is a small
   reorder plus a one-line assignment — the filter math is unchanged, and Present_Speed still
   reads the same `v_filt` later in the tick. (This is item 4 of the §8.2 changes; the
   "everything else unchanged" paragraph below still holds.)
4. Everything else in `servo.c` — reference target/vff from the stream interpolator, mode
   selection, `mo->vmax/amax`, the enable/anchor/boot-goal logic, direction probe, stall
   accounting, telemetry publication — is **unchanged**. `servo.c` still calls
   `out->steps = motion_tick(mo, s->j_meas)` and reads `mo->last_err`, `mo->slips`,
   `motion_moving(mo)` exactly as now.

This keeps the `servo.c` diff to ~4 small edits in the "compute (no lock)" block and no
changes anywhere in the packet/telemetry/lock handling.

### 8.3 RP2040 target

No `rp2040/` source changes are required — it calls `servo_tick`/`motion_tick` through the
same API. It must still **compile** (not flash). The design introduces no new headers, no
new types visible to `rp2040/`, and no signature changes, so `./build_rp2040.sh` should still
build. (Verification is compile-only; do not flash.)

---

## 9. Host-simulation validation plan (`test_servo.c`)

**(N4)** All existing checks must stay green — "existing" means **the current total that
`cd firmware && make test` reports today** across `test_protocol` / `test_dispatch` /
`test_servo` (the last spanning `test_motion`, `test_servo`, `test_homing`, `test_direction`,
`test_stored_dir`, `test_arm`, `test_stream`, `test_coupler`); the number is read off the final
`N/N checks passed` summary line, not hard-coded, because several diagnostics (`test_arm`'s
grid print, `test_coupler`'s A/B print, `test_stream`'s table) emit prose with only a few hard
`CHECK`s. The requirement is: the pre-rewrite summary count is preserved and the new §9.2
checks add to it — no existing `CHECK` is deleted, only adapted where the field being
rotor-referenced changes an internal expectation. The plant models `arm_t` and `coupler_t` are
**reused and extended**, not replaced.

### 9.1 Existing tests — keep intent, adapt mechanics

- `test_motion` (ideal plant): 1-rev move lands within 1 microstep; speed limit; trapezoid
  time; no false slip; slip detected once and still lands; **static-load correction pulls a
  lagging shaft onto target** (now via `i_hold`, rest-only — must still pass); no-dither hold;
  velocity mode reaches commanded speed; disabled → anchors. Adapt the "static load" sub-test
  so it holds (vref=0) long enough for the rest-only integrator to act.
  **Expected slip mechanism (H1') for the "slip detected once" sub-test:** the test injects
  `slip_offset = −jpu·32` at `t==300`. Since `jpu·32 = cycle_j` (one full electrical cycle), the
  achieved shaft `j_meas` jumps back by exactly `cycle_j` on that one tick while the reference
  `cmd_pos`/`pref` is unaffected by the jump (the reference generator never consults `j_meas`).
  With the reference-driven detector, `slip_err_j = cmd_pos − j_meas` therefore jumps by
  `+cycle_j` on that tick, which exceeds `slip_thresh_j = 0.75·cycle` → `cyc =
  round(slip_err_j/cycle_j) = 1`, `field0_j += cycle_j`, `slips` increments exactly **once**,
  and the detector relabels, resetting `pref = cmd_pos = j_meas`; the reference then resumes
  ramping toward target and the move completes. `m.slips == 1` holds and the landing check holds,
  both unchanged. (Substituting the equations: before the jump `cmd_pos − j_meas` is the small
  tracking load angle; the single-tick `cycle_j` backward step in `j_meas` is what crosses the
  threshold, and the reset prevents a second count — so exactly one slip, not zero and not
  repeated.) No threshold change is required (`slip_thresh_j` stays `0.75·cycle`).
- `test_servo` end-to-end: boot reports encoder; boot sets goal = present (no jump); boots
  limp; torque-on holds; direction probe → +1; goal move reaches target; Moving during/after;
  **Moving stays 1 while ringing**; no stepping while settled; goal clamp; hand-turn no
  spin-back; jam → stall fault → torque drops → overload bit; un-jam re-enable completes;
  **stuck-encoder runaway bounded < 1/3 rev**; SYNC_READ slot; low-VSYS no drive; power-return
  holds; EEPROM identity. All must stay green.
  **Expected slip mechanism (H1') for the stuck-encoder sub-test:** with `p.enc_stuck = true`,
  `j_meas` is frozen at `j0` while the reference generator advances `cmd_pos`/`pref` toward the
  goal (it never consults `j_meas`), so `slip_err_j = cmd_pos − j_meas` grows **monotonically at
  the reference velocity** — `cmd_pos += vref·tick_s` each tick with `j0` constant. It crosses
  `0.75·cycle` after `0.75·cycle/(vref·tick_s)` ticks (a handful to a few dozen ticks depending on
  `vref`), incrementing `slips` and relabeling, which resets `pref = cmd_pos = j0` so the
  accumulation restarts for the next event. Substituting the step-emission law confirms the
  control output stays bounded: `e = pref − j0` and the loop output `u` saturates at
  `+0.25·cycle`, so the emitted field `desired_field = j0 + u` sits at most ¼ cycle ahead of the
  frozen rotor and the physical shaft advances by at most ¼ cycle per stall event (not the
  reference distance — the ¼-cycle `u` clamp, not the ever-advancing `pref`, drives the shaft).
  After `SERVO_STALL_SLIPS` events (the `servo.c` supervisor) the stall fault fires and torque
  drops — the shaft has walked at most `SERVO_STALL_SLIPS · 0.25·cycle`, far less than 1/3 rev
  (1365 J ≈ 16.7 cycles), so `fabsf(shaft−start) < 1500` holds. No threshold change; the
  ¼-cycle clamp is the same value as before, so the bound is preserved (not claimed tighter).
  **This is the case the retired `step_pos`-based detector could not fire** (it reached a fixed
  point after one tick, §7); driving the accumulator from the advancing reference is what makes
  `slip_err_j` cross the threshold here.
- `test_direction`, `test_stored_dir`: direction probe / vendor reg 39 — unaffected (probe
  runs before the loop is enabled). Keep green.
- `test_homing`: Homing_Offset frame — owned by `servo.c`, unaffected. Keep green.
- `test_arm`: the 3×3 inertial-arm grid (hold, ±114 moves, no slips, peak speed < 400,
  hold-excursion < 35) — **must stay green with the new loop** (it is the core "closed loop
  stable on an inertial arm" gate). Expectation: the new PD+FF should hold *tighter* than the
  old follower, so thresholds stay or tighten.
- `test_stream`: 40 Hz streamed goals with jitter + a stall. Keep the A/B printout; keep the
  three CHECKs (field lead removes delay; no slips/fault; less ripple than old; overshoot
  < 6). The "field lead" now means the `kff_v` feed-forward — the sweep over `lead_s` (→
  `kff_v`) must still show reduced delay.
- `test_coupler`: the compliant-coupling A/B. **This is the headline new result.** Keep the
  shipping-loop pass gate (`rest-only survives 1.3/1.8/2.3 Hz`), which the new PD+FF loop must
  satisfy. The `corr_in_motion=true` branch keeps printing the diagnostic verdict (the old
  in-motion integrate, which should still show as unstable where PD is stable).

### 9.2 New tests to add (the brief's explicit obligations)

Add these to `test_servo.c`, reusing `arm_t`/`coupler_t`:

1. **Hold without dither (closed loop).** Enable on the inertial arm at a goal between
   microsteps, hold 2 s, assert `g_step_changes == 0` after settle and arm within ~1 count.
   (Extends the existing dither check to the real closed loop.)
2. **Track a streamed 40 Hz goal sequence with low lag and low overshoot.** Already modeled by
   `test_stream`; add an explicit **CHECK on delay** (e.g. effective delay < ~25 ms with the
   feed-forward on) and on residual tracking error, driven by the new `kff_v`+PD. This is the
   "how LeRobot/teleop drives it" case.
3. **Reject the compliant-coupling resonance without runaway.** Strengthen `test_coupler` into
   a hard gate: for `f_res ∈ {1.3, 1.8, 2.3}` Hz, the **new** loop settles (no slip, no fault,
   `worst_err < 30 J`, and arm hold-swing bounded). Assert the `corr_in_motion=false` (new PD)
   branch passes all three.
4. **Torque-enable from an arbitrary rotor angle without a jump.** On `coupler_t`, set
   `snap_j` to a range of offsets (e.g. +7, +26, −40 counts), enable, and assert the first few
   ticks emit no large step burst (no commanded jump), the arm does not slip, and it settles.
   This gates §6.
5. **Host timing jitter + dropped-goal stall.** Already in `test_stream` (±6 ms jitter + one
   120 ms stall); add a CHECK that a *longer* dropped-goal gap (e.g. 300 ms, at the
   `STREAM_MAX_GAP` boundary) degrades gracefully to "go to the last goal and hold" with no
   slip/fault and bounded overshoot.
6. **Present_Load reports the commanded load angle during a loaded hold (M4).** On `arm_t` with
   a nonzero static bias (or hold the arm at a goal where `u` must stay nonzero to counter the
   `A·sin()` offset), assert Present_Load (reg 60) reads a **nonzero magnitude** while holding
   (confirming the new `last_err = −u` semantics — it is the active torque command, not a
   near-zero residual) and that the **sign** matches the Feetech convention: a positive
   commanded advance (`u > 0`, pushing `+`) → `last_err = −u < 0` → `load_signed = +load`
   (positive load for `+` torque). This pins the sign/magnitude change the design makes explicit
   in §7 so it is no longer unconstrained. Also assert an unloaded ideal-plant hold still reads
   ~0 (no spurious load when nothing opposes the loop).

### 9.3 Build gates

- `cd firmware && make test` → all checks pass. The pass count must be **the current total the
  suite reports today, plus the §9.2 additions** (N4 — read the `N/N checks passed` line rather
  than asserting a fixed number). Plain `cc -std=c11 -Wall -Wextra -Werror`, so the rewrite must
  be warning-clean.
- `./build_rp2040.sh` must still **compile** (not flashed).

---

## 10. Edge cases & error handling (explicit)

- **Encoder read bad** (`enc_ok == false`): owned by `servo.c` (`bad_enc` → `SERVO_FAULT_ENCODER`
  after `enc_fail_ticks`). The motion core is simply not ticked with a fresh `j_meas` beyond
  the last good one; because the loop is rotor-referenced, a stale `j_meas` just means `e`
  stops updating — no runaway. Note the reference-driven slip accumulator (`slip_err_j =
  cmd_pos − j_meas`, §7) would, with a *frozen* `j_meas` and a still-advancing reference, grow
  exactly as in the stuck-encoder case and trip a slip; this is harmless and in fact correct —
  a stuck encoder *is* a lost-sync condition — and in practice `servo.c` raises
  `SERVO_FAULT_ENCODER` after `enc_fail_ticks` (a shorter horizon than `SERVO_STALL_WINDOW`) and
  drops torque first, then `motion_tick` anchors (which reseeds `cmd_pos = j_meas`, clearing the
  accumulator). Either ordering ends in torque-off with a bounded shaft advance. No change
  needed in `motion.c`.
- **Disabled** (`!enabled`): `motion_tick` anchors to `j_meas`, returns 0 (unchanged).
- **Low VSYS / driver not ready**: `servo.c` keeps `run=false` → motion disabled. Unchanged.
- **Goal clamp / angle limits / offset frame**: owned by `servo.c` (`sts_clamp_goal`,
  `rev_base`, offset). The motion core only sees the resulting `target` in J. Unchanged.
- **Step saturation per tick** (`max_steps_per_tick`): kept; the bounded field-advance plus
  bounded reference velocity means a single tick never needs more than a few microsteps in
  normal operation, but the clamp stays as a hard safety bound.
- **Float round-off at pulse emission**: the sub-microstep remainder is carried in the live
  float `j_meas` (the encoder reads to 0.25 J, finer than a 2.56 J microstep), not in a
  separate accumulator. Because `desired_field = j_meas + u` is recomputed from `j_meas` each
  tick and only the integer `step_pos` persists across ticks, the round-off of one tick is
  visible in the next tick's `j_meas` and the loop re-closes on it — positioning does not drift
  over long moves. (See §4 for why no `float desired_field`/`step_resid` field is needed.)
- **Validation of host inputs**: all STS register validation (range, R/O, EEPROM lock) stays
  in `control_table.c`/`servo.c`. The motion core receives only already-validated,
  already-clamped floats and does not re-validate.

---

## 11. Decisions summary (the brief's required OPEN DECISIONS)

- **(a) Loop form:** **PD + velocity/accel feed-forward, no free integrator.** A single
  rest-only, clamped, motion-frozen holding integrator is the *only* integral, kept solely for
  static-load hold. Justified by the old runaway being an in-motion integrator winding up on
  acceleration lag; PD adds stabilizing phase, FF removes the need to integrate during motion.
  Gains are **derived, not guessed**: `KP_SCALE = 0.10`, `KD_SCALE = 0.0012`, `KI_SCALE =
  6.25e-5`, `Kff_a = 1/Kt`, `Kff_v = lead_s` (§3.1.1), chosen so the default registers
  (32/32/0) give `f_bw ≈ 19 Hz` / `zeta ≈ 0.7` and refined by the §3.1.3 sim tuning procedure.
  All numeric gains are tagged `[INFERRED — refine in sim]` until that pass runs.
- **(b) Torque granularity / dithering:** **no dithering.** Control is continuous in the error;
  pulses are quantized to whole microsteps (0.225° — finer than the host's 0.088° read
  resolution after rounding and finer than the coupling's own compliance). Dithering would
  inject a disturbance into a lightly-damped resonant plant. The sub-microstep remainder is
  carried by the live `j_meas` (no separate accumulator; §4), so positioning does not drift.
- **(c) Position vs velocity mode:** **one shared feedback law, branched reference generator.**
  Velocity mode is the degenerate case — the **position-error term stays active** but `pref`
  free-runs by integrating `vref`, so `e` is bounded drift the loop cleans up, not an absolute
  target (§2/M1). Identical actuator, identical stability argument, half the code to prove.

---

## 12. Core stability argument (one paragraph, for the record)

The rewrite servos the **measured motor rotor** with a **PD law whose output is a bounded
load angle** (field-advance clamped to ¼ electrical cycle = the max-torque, still-non-slipping
point). The proportional term adds closed-loop stiffness and the derivative term adds the
phase lead that damps the lightly-damped rotor, so the motor-side loop is stable with positive
phase margin at a bandwidth (default `Kp = 3.2` → `f_bw ≈ 19 Hz`, §3.1.1) set well above the
modeled 1.8 Hz anti-resonance / 5.4 Hz resonance pair of the compliant coupling (§3.3), and
above the whole 1.3–2.3 Hz observed band; the arm mode therefore appears as a slow, zero-mean,
bounded disturbance that the stiff motor loop rejects while the arm rings down on its own
damping (`zeta ≈ 0.08`). The 25 ms velocity-filter lag (§3.1.2) is bought back by sizing `Kd`
for `zeta ≈ 0.7`. The old loop ran away because it
integrated the acceleration-induced load angle *during motion* — adding a −90° pole at a
lightly-damped resonance and pushing more field-advance into an already-lagging heavy arm
until it slipped; the new core has **no integrator in the motion path** (the only integrator
is clamped, rest-only, and frozen whenever the reference moves), feed-forward supplies the
motion load angle the old loop was trying to integrate toward, and the hard ¼-cycle
saturation bounds the worst-case torque injected per tick — so the specific runaway mechanism
is structurally absent and every disturbance path is bounded.

---

## 13. Responses to design review (`design_review.md`, verdict CHANGES_REQUESTED)

All 3 HIGH, 5 MEDIUM, 4 NIT findings addressed. Summary of what changed:

- **H1 / H1' (slip detector can't fire on a sustained stall)** — ADDRESSED (§7). **Revision-2
  correction:** the prior re-spec drove the detector from `step_pos` (`slip_err_j =
  (step_pos−step0)·jpu + field0_j − j_meas`), but under the rotor-referenced step law
  `steps = round((j_meas+u)/jpu) − step_pos`, `step_pos` reaches a fixed point after one tick
  when `j_meas` is frozen and `u` is saturated, so the quantity capped at `0.25·cycle` and never
  tripped (the review's H1' walk-through). The detector is now **reference-driven**: a dedicated
  accumulator `cmd_pos` integrates `vref` (equivalently `pref`) and the trip quantity is
  `slip_err_j = cmd_pos − j_meas`. The reference keeps advancing toward the goal independent of
  `j_meas`, so on a sustained stall `slip_err_j` grows monotonically at the reference velocity
  and crosses `0.75·cycle`; the emitted microsteps stay rotor-referenced and ¼-cycle-clamped
  (unchanged). §7 re-walks the jam case by substituting the actual update equations and shows the
  crossing within `SERVO_STALL_WINDOW`.
- **H2 (protection tests depend on removed mechanism)** — ADDRESSED (§9.1). Re-stated the
  expected slip mechanism for both sub-tests on the corrected reference-driven detector: the
  `test_motion` one-cycle injection makes `cmd_pos − j_meas` jump by `+cycle_j` once (`cyc=1`,
  `slips=1`, then relabel resets `pref=cmd_pos=j_meas`); the `test_servo` stuck-encoder case
  accumulates `cmd_pos − j_meas` at the reference rate with the shaft advancing at most ¼ cycle
  per relabel (the `u` clamp), giving bounded `<1/3 rev` total advance → stall fault. No
  threshold changes; withdrew the unsupported "tighter bound" claim.
- **H3 (gains undefined)** — ADDRESSED (§3.1.1–§3.1.3). Added plant torque gain `Kt = Km·2π/
  cycle_j ≈ 4.6e3`, the `Kp = (2πf_bw)²/Kt` and `Kd = 2ζωn/Kt` derivations, concrete starting
  values (`KP_SCALE 0.10`, `KD_SCALE 0.0012`, `KI_SCALE 6.25e-5`, `Kff_a 1/Kt`, `Kff_v = lead_s`)
  in loop J-units, and a reproducible sweep/metric tuning procedure. Tagged `[INFERRED]`.
- **M1 (velocity mode contradictory)** — ADDRESSED (§2(c), §11(c)). Decided: `Kp` stays active;
  `pref += vref·tick_s` free-runs so `e` is bounded drift only. Absolute position is not held.
- **M2 (desired_field carrier missing)** — ADDRESSED (§4, §8.1, §10). Decided option (b): no
  new field; the sub-microstep remainder lives in the live float `j_meas` (0.25 J resolution),
  `desired_field` is a per-tick local, only integer `step_pos` persists.
- **M3 (vmeas filter unspecified)** — ADDRESSED (§3.1.2). Reuse `servo.c`'s `v_filt` (25 ms, τ=
  tick_s/0.02); added to §8.2 as item 4 (copied into `mo->vmeas` before `motion_tick`); its ~72°
  lag at 20 Hz noted in the stability argument with `Kd`-for-`ζ=0.7` as the compensation.
- **M4 (Present_Load meaning shift)** — ADDRESSED (§7, §9.2 item 6). Stated the semantic change
  (residual → commanded load angle = `−u`), re-derived the sign (`+u → +load`, no `servo.c` sign
  change needed), and added a §9.2 test asserting nonzero loaded-hold load + sign + ~0 unloaded.
- **M5 (resonance not tied to coupler_t)** — ADDRESSED (§3.3). Added the anti-resonance (`=f_res`,
  1.8 Hz) / resonance (`3·f_res`, 5.4 Hz) pair from `Jm=1, Ja=8`, the default `f_bw ≈ 19 Hz`
  crossover above the pair, and the tuning invariant (hold-swing must not climb with `Kp`) as the
  empirical anti-resonance ceiling; `test_coupler` is the confirming gate.
- **N1** — `corr_in_motion` new meaning to be documented in `motion.h` (§8.1).
- **N2** — exact `ki` formula: `ki = (I_Coef==0) ? 0.002 : 6.25e-5·I_Coef` (§3.4, §5).
- **N3** — decided: `servo.c` sets `lead_s`, `motion.c` derives `kff_v = lead_s` (§8.2 item 3).
- **N4** — "95" replaced with "the current total `make test` reports today, plus §9.2" (§9, §9.3).

Revision-2 findings (from the second `design_review.md`):

- **H1'** — ADDRESSED (folded into the H1 entry above): slip detector re-driven from the
  reference (`slip_err_j = cmd_pos − j_meas`), with the jam/stuck-encoder walk-throughs redone by
  substituting the actual `steps = round((j_meas+u)/jpu) − step_pos` / `cmd_pos += vref·tick_s`
  update equations (§7, §9.1). `cmd_pos` added to the struct (§8.1), seeded at `j_meas` on anchor
  and reset to `j_meas` on relabel.
- **N5** — ADDRESSED (§7 stall-fault bullet, §9.1): the `< 1/3 rev` stuck-encoder bound is now
  derived on the corrected detector — relabels actually occur, each resetting `pref = cmd_pos =
  j_meas`, so per-event physical advance is `≤ 0.25·cycle` and `SERVO_STALL_SLIPS` events keep
  the total under 1/3 rev. No longer rests on an unfixed detector.
- **N6** — ADDRESSED (§8.1): one line added stating `lead_max` is now **inert** (no code path
  reads it; `field_adv_max` is the only output clamp), retained only for struct/source
  compatibility so a future reader does not re-wire it.
