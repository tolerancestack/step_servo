/* motion.h — continuous closed-loop stepper servo core (portable C),
 * VELOCITY-OUTPUT structure (Mechaduino / MKS SERVO42 / SimpleFOC / curiousscientist
 * class — our exact TMC2209 + magnetic-encoder + 1/8-microstep stack).
 *
 * Units: "J" = STS position units, 4096 per output revolution (direct drive, so
 * one motor rev). The encoder (16384 counts/rev) is converted to J by the caller.
 *
 * Every control tick the caller passes the measured rotor position (from the
 * encoder) and gets back the signed number of microsteps to emit this tick.
 *
 * WHY THIS STRUCTURE (see PRIOR_ART_STEPPER_SERVO.md and BENCH_HOLD_BUZZ_2026-11-08.md):
 * The previous core was a NON-CASCADE angle->torque law: the output was a FIELD
 * ADVANCE (load angle) hard-clamped to +-1/4 electrical cycle, with a discrete
 * `at_rest` gate switching a deadband on/off. On the real plant (near-zero
 * standstill damping, microstep-quantized field) that gate never latched, so the
 * loop slammed +-1/4 cycle every tick and the rotor buzzed. It was untunable by
 * P/D (bench sweep: load pinned at +-1000 at every gain). SimpleFOC's own docs
 * flag exactly this non-cascade angle->torque structure as "can vibrate / runaway
 * risk"; every proven stepper-servo instead outputs a VELOCITY.
 *
 * HOW THE LOOP CLOSES NOW:
 *  - A reference generator (trapezoid / stream / velocity ramp) produces a
 *    position/velocity reference (pref, vref) under the velocity and acceleration
 *    limits. This is the STS3215 "move to a goal and stop" / streamed interpolation
 *    semantics the host expects.
 *  - A position-to-VELOCITY law runs EVERY tick on the MEASURED rotor:
 *        vout = vref + kp*(pref - j_meas) - kd*vmeas        (J/s)
 *    i.e. the commanded SHAFT VELOCITY is the planned feed-forward speed plus a
 *    proportional pull toward the reference position and a velocity-damping term.
 *    vout is clamped to +-vmax. The emitted microsteps are the integral of vout:
 *        field advances by vout*dt, steps = round(field/jpu) - step_pos.
 *  - Near a hold the position error -> 0 and vref = 0, so vout -> 0, so NO steps
 *    are emitted and the field simply stops. There is NO mode switch, NO at_rest
 *    gate, NO deadband flag -- the quiet hold falls out of the structure. This is
 *    the whole reason it does not buzz.
 *  - Positioning tolerance: inside ~1 microstep of the reference, the position
 *    error is treated as zero so a sub-microstep target cannot make vout chatter
 *    the field +-1 microstep tick to tick. (A tolerance on the target, per
 *    curiousscientist -- NOT a mode-switching deadband.)
 *  - The ONLY integrator is i_hold: rest-only, deadbanded, clamped, frozen while
 *    moving. It nudges the commanded velocity to hold a static load (gravity on a
 *    tilted arm, friction) steady at a hold; it can never wind up on motion.
 *  - No-snap enable: at enable the field sits on the measured rotor (motion_anchor),
 *    so vout = 0 and no step burst is commanded on a compliant arm.
 *  - The encoder still supervises for slip: a single-tick pole-slip (rotor moved a
 *    whole electrical cycle more/less than the field) relabels the field by whole
 *    cycles and restarts the reference from the rotor; a sustained jam (reference
 *    pinned at the following-error limit with the target unreached) counts a slip.
 *    So a stall costs time, never position accuracy.
 *
 * TORQUE CEILING: with a velocity output the torque available is set by the coil
 * current (IRUN, from Torque_Limit) in servo.c, exactly as on a real STS3215. The
 * motor pushes as hard as IRUN allows to make the shaft track vout; if it cannot,
 * the field runs ahead (load angle grows) and either the slip supervisor catches a
 * lost cycle or the following-error limit holds the reference back. field_adv_max
 * bounds how far the field may lead the rotor (the load-angle / Present_Load span),
 * NOT the control output.
 */
#ifndef MOTION_H
#define MOTION_H

#include <stdint.h>
/* Field-angle damper velocity estimate (2026-11-15, research report 4.3/4.4).
 * Units: J = 4096/rev, one 14-bit encoder count = 0.25 J. The old estimate was a
 * 4-tick difference (2 ms at 2 kHz): one count of quantization = 0.25 J / 2 ms =
 * 125 J/s, which is why damper gain saturated near reg74 70-80 (the noise it
 * injected grew with gain; the 60 J/s deadband only hid part of it). The new
 * estimate is the unweighted least-squares SLOPE over MOTION_DAMP_N ticks; for
 * quantization noise of sigma ~ 0.0722 J its standard deviation is
 * sigma*sqrt(12/(N(N^2-1)))/dt ~ 12 J/s at N = 12 (~8 J/s at N = 16), >10x lower.
 * The price is delay: the slope is the velocity at the window CENTRE, (N-1)/2 ticks
 * back = 2.75 ms at N = 12. The reference velocity is delayed by the same amount
 * (vref_hist) so (w - vref) stays phase matched during planned motion; the damper
 * itself still acts on the late value (a 6.5 ms-delay version pumped the 39 Hz test
 * plant, so keep N*dt modest). The old ~100 Hz low-pass is now pass-through (LP 1.0;
 * macro kept so it can be re-enabled). */
#ifndef MOTION_DAMP_N
#define MOTION_DAMP_N      12          /* LS window, ticks (valid 4..32) */
#endif
#if MOTION_DAMP_N < 4 || MOTION_DAMP_N > 32
#error "MOTION_DAMP_N must be 4..32"
#endif
#ifndef MOTION_DAMP_SCALE
#define MOTION_DAMP_SCALE  0.0002f     /* reg74 = 140 -> kdamp 0.028 s: zeta ~0.5 at 5.6 Hz [INFERRED] */
#endif
#ifndef MOTION_DAMP_LP
#define MOTION_DAMP_LP     1.0f        /* 1.0 = no extra low-pass (LS slope is already smooth) */
#endif
#define MOTION_DAMP_DB_DEFAULT 60.0f   /* J/s soft deadband default (vendor reg 233 x 5; bench: 190 left the last ~5 counts of ring undamped) */
#define MOTION_DAMP_DB_UNIT    5.0f    /* J/s per count of vendor reg 233 */
/* kp = MOTION_KP_SCALE * KP_Range multiplier (1/2/4) * P_Coef; shared with servo.c. */
#define MOTION_KP_SCALE    0.0625f
#include <stdbool.h>

enum { MOTION_POSITION = 0, MOTION_VELOCITY = 1 };

typedef struct {
    /* config */
    float   tick_s;            /* control period, s */
    float   j_per_ustep;       /* J per emitted microstep (1/8: 2.56, 1/256: 0.08) */
    float   tol_j;             /* position-tolerance unit in J. Fixed at the 1/8-microstep
                                  size (2.56 J) the tolerances were bench-tuned at, so a
                                  finer field does not shrink them below the encoder's
                                  resolution and reintroduce hunting. */
    float   cycle_j;           /* one electrical cycle (4 full steps) in J */
    float   slip_thresh_j;     /* base slip-detect threshold in J */
    int32_t max_steps_per_tick;

    /* commands (set by caller between ticks) */
    bool    enabled;
    uint8_t mode;
    float   target;            /* J, position mode */
    float   vcmd;              /* J/s, velocity mode */
    float   vmax;              /* J/s */
    float   amax;              /* J/s^2 */

    /* loop gains (set by servo.c each tick from regs 21/22/23 and plant constants) */
    float   kp;                /* commanded velocity per J of position error (1/s)   (from P_Coef) */
    float   kd;                /* velocity-damping gain (dimensionless, on vmeas)     (from D_Coef) */
    float   ki;                /* rest-only holding-integrator gain                   (from I_Coef) */
    float   kff_v;             /* velocity feed-forward (fraction of vref; ~1)        (unused knob, kept) */
    float   kff_a;             /* accel feed-forward (unused in velocity-output law, kept) */
    float   field_adv_max;     /* max load angle (field lead over rotor), J: 0.25*cycle * tl/1000.
                                  Bounds the field-vs-rotor lead, NOT the control output. */

    /* reference generator outputs (internal, but exposed for telemetry/debug) */
    float   pref, vref, aref;  /* position/velocity/accel reference this tick (J, J/s, J/s^2) */
    float   vmeas;             /* filtered encoder velocity used by the loop (J/s); servo.c
                                  copies its v_filt (~25 ms) here each tick before motion_tick */
    float   vout;              /* commanded shaft velocity this tick (J/s), after clamp */
    float   i_hold;            /* rest-only holding-integrator state (J/s added to vout) */
    float   i_max;             /* holding-integrator clamp (J/s) */
    bool    ref_done;          /* position trajectory generator has planned to a stop ON target */
    float   cmd_pos;           /* reference-driven slip accumulator (J): integrates vref,
                                  seeded at j_meas on anchor; == pref in POSITION mode */

    /* step-emission bookkeeping */
    float   p, v;              /* reference-generator working state (planner position/speed) */
    float   field_j;           /* commanded field position (J): integrates vout*dt; the step
                                  emission quantizes this, so the sub-microstep remainder is
                                  carried here (no separate accumulator). */
    float   field0_j;          /* whole-cycle relabel anchor the slip relabel adjusts */
    int32_t step0;
    int32_t step_pos;          /* microsteps emitted so far (net) */
    float   last_err;          /* commanded load angle = -(field - rotor), so Present_Load reads
                                  the real load during moves and loaded holds. */
    uint32_t slips;            /* slip events detected */
    uint32_t pin_ticks;        /* consecutive ticks the reference is pinned at the following-
                                  error limit with the target unreached (jam / stuck encoder) */
    uint32_t slip_run;         /* consecutive ticks of load-angle-saturated + rotor-pulling-away */
    float   vraw_f;            /* lightly-filtered raw rotor velocity for the damping term (J/s) */
    /* FIELD-ANGLE DAMPING (2026-11-14). Torque ~ sin(field - rotor), so placing the
     * emitted field BEHIND the rotor in proportion to its velocity ERROR makes a
     * damping torque: field_emit = field_j - kdamp * (w_f - vref_f). Not integrated
     * (cannot wind up), clamped with the field to the +-field_adv_max torque limit.
     * kdamp [s] = MOTION_DAMP_SCALE * vendor reg 74 (Field_Damp), live; 0 = off. */
    float   kdamp;
    float   jm_hist[MOTION_DAMP_N];   /* j_meas ring buffer for the windowed velocity */
    float   vref_hist[MOTION_DAMP_N]; /* vref ring, read at the window centre (delay-matched reference) */
    float   damp_db;           /* damper deadband, J/s (from vendor reg 233) */
    uint8_t hist_i, hist_n;
    float   w_f;               /* LS-slope rotor velocity (window centre), J/s */
    float   vref_f;            /* vref at the same window centre (phase-matched) */
    float   damp_off;          /* last damping field offset, J (telemetry) */
    float   jm_prev;           /* previous j_meas, for single-tick pole-slip detection */
    bool    jm_have;           /* jm_prev is valid */
    int32_t last_n;            /* microsteps emitted last tick (field travel) */

    /* A/B DIAGNOSTIC KNOB (NOT a shipping behaviour switch).
     * When true, the holding integrator (i_hold) is additionally run DURING motion
     * -- the old, dangerous "integrate the encoder lag while moving" behaviour that
     * ran away on the compliant coupling. Default false = the shipping behaviour
     * (rest-only integrator). The compliant-coupling A/B test toggles this. */
    bool    corr_in_motion;

    /* Velocity feed-forward source, J/s (position mode). Nonzero while the target
     * itself is moving (a streamed goal being interpolated by servo.c). 0 = classic
     * "go to the target and stop". */
    float   vff;

    /* Field-lead trim (s). servo.c writes this from Field_Lead_ms (reg 72). In the
     * velocity-output law it adds a small speed-proportional bias to the commanded
     * velocity's integration so the FIELD leads the rotor by the measured load
     * angle at speed (bench: ~8 counts at 205 counts/s). Pure feed-forward from the
     * reference speed, not from the encoder, so it cannot integrate a lag. */
    float   lead_s;
    /* INERT: retained only for struct/source compatibility. Not read anywhere. */
    float   lead_max;
} motion_t;

/* LS slope (J/s) of n samples in a ring (oldest = index of the oldest sample), dt s apart. */
float motion_ls_slope(const float *ring, uint8_t oldest, uint8_t n, float dt);
void motion_init(motion_t *m, float tick_s, float j_per_ustep, float cycle_j);

/* Re-anchor: declare the field (and reference) to be at j_meas, at rest. Zeroes
 * i_hold / vref / vout / vmeas and seeds the slip accumulator + reference + field
 * at the rotor, so the first enabled tick has e = 0 (no snap) and slip_err = 0. */
void motion_anchor(motion_t *m, float j_meas);

/* One control tick. Returns signed microsteps to emit this tick. When disabled
 * it just tracks j_meas (anchors) and returns 0. */
int32_t motion_tick(motion_t *m, float j_meas);

/* True while the reference is moving or hasn't reached the target. */
bool motion_moving(const motion_t *m);

#endif /* MOTION_H */
