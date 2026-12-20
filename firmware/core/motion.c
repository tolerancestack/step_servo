/* motion.c — continuous closed-loop stepper servo core, VELOCITY-OUTPUT structure.
 * See motion.h, PRIOR_ART_STEPPER_SERVO.md, BENCH_HOLD_BUZZ_2026-11-08.md. */
#include "motion.h"
#include <math.h>

/* ----- gain scales (velocity-output loop) -----
 * The position loop outputs a commanded SHAFT VELOCITY:
 *     vout = vref + kp*(pref - j_meas) - kd*vmeas
 * mapped from the STS PID registers (P=32, D=32, I=0 defaults) so an unconfigured
 * servo is stable on the arm with zero host tuning.
 *
 *   kp = KP_SCALE * P_Coef  [1/s]  commanded velocity per J of position error.
 *        At reg 32: kp = 8 /s. A 1-full-step (20.5 J) error commands ~164 J/s
 *        (~0.04 rev/s) -- gentle; error closes with ~125 ms position time constant,
 *        well below any resonance, and vout -> 0 smoothly as e -> 0 (no buzz).
 *   kd = KD_SCALE * D_Coef  [-]   fraction of measured velocity subtracted as
 *        damping. At reg 32: kd = 0.03. Light; keeps a fast move from ringing past
 *        the target without fighting the reference feed-forward.
 *   ki = KI_SCALE * I_Coef  rest-only holding-integrator gain (J/s per tick per J
 *        of hold error). I_Coef 0 -> built-in KI_DEFAULT.
 * [INFERRED -- refine against the host sim AND the bench (live_hold.py). The sim
 * cannot reproduce the standstill buzz, so the bench is the real verdict.] */
#define KP_SCALE   MOTION_KP_SCALE  /* 32 * this = 2.0 /s : gentle position->velocity on a low-inertia bare motor */
#define KD_SCALE   0.003125f     /* 32 * this = 0.10  : enough damping to kill the standstill ring */
#define KI_SCALE   6.25e-5f
#define KI_DEFAULT 0.002f
/* Low-pass on the raw damping-velocity: a single encoder count (0.25 J) at 2 kHz
 * is vraw = 500 J/s, so unfiltered vraw amplifies quantization noise into the
 * field. A light 1-pole filter (~1 ms) keeps the fast ring visible (reverses every
 * few ms) while rejecting single-count jitter. */
#define VRAW_LP    0.35f         /* per-tick blend toward the new raw sample */
/* Ticks the reference may stay pinned at the following-error limit (jam / stuck
 * encoder) before one slip is counted. */
#define MOTION_STALL_PIN_TICKS 60u
/* Consecutive ticks of (load-angle saturated AND rotor pulling away from the
 * field) before a pole-slip is declared. A single saturated tick during a hard
 * accel is normal; a sustained one is a genuine loss of sync. 20 = 10 ms @2 kHz. */
#define MOTION_SLIP_TICKS 20u

float motion_ls_slope(const float *ring, uint8_t oldest, uint8_t n, float dt)
{
    /* slope of the unweighted LS line through n samples, oldest first, in J/s.
     * y is taken relative to the newest sample (large unwrapped J would lose float
     * precision); sum(i-c) = 0 so the slope is unchanged by that offset. */
    float c = 0.5f * (float)(n - 1u), num = 0.0f, den = 0.0f;
    float ref = ring[(oldest + n - 1u) % n];
    for (uint8_t i = 0; i < n; i++) {
        float d = (float)i - c;
        num += d * (ring[(oldest + i) % n] - ref);
        den += d * d;
    }
    return (num / den) / dt;
}
static int32_t round_i32(float x)
{
    return (int32_t)(x >= 0.0f ? x + 0.5f : x - 0.5f);
}

static float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

void motion_init(motion_t *m, float tick_s, float j_per_ustep, float cycle_j)
{
    m->tick_s = tick_s;
    m->j_per_ustep = j_per_ustep;
#ifndef MOTION_TOL_J
#define MOTION_TOL_J (4096.0f / 1600.0f)
#endif
    m->tol_j = MOTION_TOL_J;
    m->cycle_j = cycle_j;
    m->slip_thresh_j = 0.75f * cycle_j;       /* 3 full steps */
    m->max_steps_per_tick = 400;
    m->enabled = false;
    m->mode = MOTION_POSITION;
    m->target = 0.0f;
    m->vcmd = 0.0f;
    m->vmax = 4096.0f;
    m->amax = 40960.0f;

    /* loop gains: safe defaults matching STS regs 32/32/0 (servo.c overwrites each tick) */
    m->kp = KP_SCALE * 32.0f;
    m->kd = KD_SCALE * 32.0f;
    m->kdamp = 0.0f;
    m->damp_db = MOTION_DAMP_DB_DEFAULT;
    m->hist_n = 0; m->hist_i = 0;
    m->w_f = 0.0f; m->vref_f = 0.0f; m->damp_off = 0.0f;
    m->ki = KI_DEFAULT;
    m->kff_v = 1.0f;
    m->kff_a = 0.0f;
    m->field_adv_max = 0.25f * cycle_j;       /* load-angle bound; scaled by tl in servo.c */

    m->pref = m->vref = m->aref = 0.0f;
    m->vmeas = 0.0f;
    m->vout = 0.0f;
    m->i_hold = 0.0f;
    m->i_max = 2.0f * cycle_j;                /* J/s: a gentle hold-velocity bias, well under vmax */
    m->ref_done = false;
    m->cmd_pos = 0.0f;

    m->p = m->v = 0.0f;
    m->field_j = 0.0f;
    m->field0_j = 0.0f;
    m->step0 = 0;
    m->step_pos = 0;
    m->last_err = 0.0f;
    m->slips = 0;
    m->pin_ticks = 0;
    m->slip_run = 0;
    m->vraw_f = 0.0f;
    m->jm_prev = 0.0f;
    m->jm_have = false;
    m->last_n = 0;

    m->corr_in_motion = false;
    m->vff = 0.0f;
    m->lead_s = 0.0f;
    m->lead_max = 0.25f * cycle_j;            /* INERT */
}

void motion_anchor(motion_t *m, float j_meas)
{
    m->field0_j = j_meas;
    m->field_j = j_meas;
    m->step0 = m->step_pos;
    m->p = j_meas;
    m->v = 0.0f;
    m->pref = j_meas;
    m->cmd_pos = j_meas;
    m->vref = 0.0f;
    m->aref = 0.0f;
    m->vmeas = 0.0f;
    m->vout = 0.0f;
    m->i_hold = 0.0f;
    m->ref_done = false;
    m->last_err = 0.0f;
    m->vff = 0.0f;
    m->pin_ticks = 0;
    m->slip_run = 0;
    m->vraw_f = 0.0f;
    m->hist_n = 0; m->hist_i = 0;
    m->w_f = 0.0f; m->vref_f = 0.0f; m->damp_off = 0.0f;
    m->jm_prev = j_meas;
    m->jm_have = true;
    m->last_n = 0;
}

/* ----- reference generator -----
 * Produces (pref, vref, aref) = (m->p, m->v, accel this tick) under vmax/amax.
 * j_meas never enters it (the reference must advance independently of the rotor so
 * the slip detector can trip on a jam). */

static void follow_position(motion_t *m)
{
    const float dt = m->tick_s;
    const float a = m->amax;
    const float dvmax = a * dt;
    float err = m->target - m->p;

    if (fabsf(err) <= 0.5f * m->tol_j && fabsf(m->v) <= dvmax) {
        m->p = m->target;
        m->v = 0.0f;
        return;
    }

    float vstop = sqrtf(2.0f * a * fabsf(err)) - 0.5f * dvmax;
    if (vstop < 0.0f) vstop = 0.0f;
    if (vstop > m->vmax) vstop = m->vmax;
    float vdes = err > 0.0f ? vstop : -vstop;

    m->v += clampf(vdes - m->v, -dvmax, dvmax);

    float step = m->v * dt;
    if ((err > 0.0f && step > err) || (err < 0.0f && step < err)) {
        m->p = m->target;
        if (fabsf(m->v) <= dvmax) m->v = 0.0f;
    } else {
        m->p += step;
    }
}

static void follow_stream(motion_t *m)
{
    const float dt = m->tick_s;
    const float dvmax = m->amax * dt;
    float err = m->target - m->p;
    float vstop = sqrtf(2.0f * m->amax * fabsf(err)) - 0.5f * dvmax;
    if (vstop < 0.0f) vstop = 0.0f;
    float vdes = m->vff + (err > 0.0f ? vstop : -vstop);
    vdes = clampf(vdes, -m->vmax, m->vmax);
    m->v += clampf(vdes - m->v, -dvmax, dvmax);
    m->p += m->v * dt;
}

static void follow_velocity(motion_t *m)
{
    const float dvmax = m->amax * m->tick_s;
    float vt = clampf(m->vcmd, -m->vmax, m->vmax);
    m->v += clampf(vt - m->v, -dvmax, dvmax);
    m->p += m->v * m->tick_s;
}

int32_t motion_tick(motion_t *m, float j_meas)
{
    if (!m->enabled) {
        motion_anchor(m, j_meas);
        return 0;
    }

    /* --- reference generator: advance (pref, vref, aref) --- */
    float v_prev = m->v;
    if (m->mode == MOTION_VELOCITY)
        follow_velocity(m);
    else if (m->vff != 0.0f)
        follow_stream(m);
    else
        follow_position(m);

    m->ref_done = (m->mode == MOTION_POSITION && m->vff == 0.0f &&
                   m->v == 0.0f && fabsf(m->target - m->p) <= 0.5f * m->tol_j);

    /* Following-error limit: never let the reference run more than FE_LIMIT ahead
     * of the measured rotor. The reference WAITS for a weak rotor (the move takes
     * longer) rather than racing away and tripping the supervisor. Kept below the
     * slip threshold so a healthy (if slow) move never trips a slip. */
    const float fe_limit = 0.5f * m->cycle_j;      /* 2 full steps */
    bool pinned = false;
    if (m->p - j_meas > fe_limit)      { m->p = j_meas + fe_limit; if (m->v > 0.0f) m->v = 0.0f; pinned = true; }
    else if (m->p - j_meas < -fe_limit){ m->p = j_meas - fe_limit; if (m->v < 0.0f) m->v = 0.0f; pinned = true; }
    m->pref = m->p;
    m->vref = m->v;
    m->aref = (m->v - v_prev) / m->tick_s;
    m->cmd_pos = m->pref;

    /* --- slip / stall supervision (velocity-output law) ---
     * In the OLD field-advance law, slip was a single-tick |dj - df| > 0.75 cycle
     * test. That is WRONG for the velocity-output law: the loop now intentionally
     * drives the field with the rotor (damping), so df tracks dj by design and a
     * single fast transient makes them diverge for one tick and FALSELY trips. On
     * the bench this fired on the enable lurch and latched an overload fault.
     *
     * Here the field is HARD-CLAMPED to within +-field_adv_max of the rotor every
     * tick (the load-angle clamp below), so a true loss of sync cannot show up as
     * the field running away -- it shows up as the field PINNED at the clamp while
     * the rotor keeps sliding the OTHER way (the motor cannot make torque to catch
     * it). So the honest slip signature is: the commanded load angle is saturated
     * AND the rotor is moving further from the field, SUSTAINED for a few ticks.
     * A single saturated tick during a hard accel is normal and must not trip.
     *
     * (1) sustained pole-slip: load angle saturated and rotor pulling away from the
     *     field for MOTION_SLIP_TICKS consecutive ticks -> relabel by whole cycles,
     *     restart the reference from the rotor.
     * (2) sustained jam: the reference pinned at the following-error limit with the
     *     target unreached for MOTION_STALL_PIN_TICKS -> one slip. */
    float dj = m->jm_have ? (j_meas - m->jm_prev) : 0.0f;        /* rotor move this tick */
    /* A genuine pole-slip = the ROTOR has fallen more than half an electrical cycle
     * away from the FIELD (past the torque peak into the unstable region of the
     * sin() torque-angle curve). The soft torque cap keeps the field within +-1/4
     * cycle of the rotor whenever the loop is in control, so this gap only opens if
     * the rotor physically jumped / lost steps. Require it SUSTAINED so a single
     * noisy encoder tick does not trip. This replaces the old |dj - df| single-tick
     * test, which the velocity-output loop's intentional field-with-rotor tracking
     * made fire falsely (bench: it tripped on the enable lurch and on hard moves). */
    float field_gap = m->field_j - j_meas;                      /* field lead over rotor, J */
    /* The anti-windup clamp (end of tick) keeps |field_j - j_meas| <= field_adv_max
     * (<= 1/4 cycle) WHENEVER the loop is in control. So observing a gap past half a
     * cycle here is, by itself, definitive proof the rotor physically jumped / lost
     * sync between last tick's clamp and this read -- no sustain count needed (and a
     * sustain count could not accumulate anyway, since the clamp pulls the gap back
     * under 1/4 cycle the very next tick). Relabel by whole cycles and restart the
     * reference from the rotor so the step bookkeeping re-syncs; the move continues
     * from where the shaft really is. */
    if (m->jm_have && fabsf(field_gap) > 0.5f * m->cycle_j) {
        int32_t cyc = round_i32(field_gap / m->cycle_j);
        if (cyc != 0) { m->field0_j += (float)cyc * m->cycle_j; }
        m->slips++;
        m->p = j_meas; m->pref = m->p; m->cmd_pos = m->p;
        m->v = m->vref = m->aref = 0.0f;
        m->i_hold = 0.0f;
        m->field_j = j_meas;
        m->slip_run = 0;
        m->pin_ticks = 0;
    } else {
        m->slip_run = 0;
    }
    /* Jam: the reference is pinned at the following-error limit (rotor won't let it
     * advance), the target is unreached, AND the rotor is essentially NOT MOVING.
     * The rotor-still condition is what distinguishes a real jam from a motor merely
     * LAGGING a fast ramp (bench: a normal 1024-count move pinned the reference for
     * the whole acceleration and the old pinned-only test tripped a false stall).
     * A lagging-but-turning motor is healthy; only a pinned-and-stuck one is jammed. */
    bool rotor_stuck = fabsf(dj) < 0.25f * m->tol_j;
    if (pinned && rotor_stuck && m->mode == MOTION_POSITION &&
        fabsf(m->target - m->pref) > 0.5f * m->tol_j) {
        if (++m->pin_ticks >= MOTION_STALL_PIN_TICKS) {
            m->slips++;
            m->pin_ticks = 0;
        }
    } else {
        m->pin_ticks = 0;
    }
    m->jm_prev = j_meas;
    m->jm_have = true;

    /* --- position error with a sub-microstep tolerance band ---
     * Inside ~1 microstep of the reference, treat the error as zero so a goal that
     * falls between microsteps cannot make vout chatter the field +-1 microstep
     * tick to tick. This is a tolerance ON THE TARGET (curiousscientist), NOT a
     * mode-switching deadband: the control law is the same everywhere, this only
     * stops the P term fighting for a sub-microstep it cannot reach. */
    float e = m->pref - j_meas;
    /* Positioning tolerance (curiousscientist: "allow a position tolerance"). Inside
     * ~1 microstep of the reference the error is treated as zero so the loop does
     * not hunt the sub-microstep grid (bench: a ~0.3 Hz +-7-count limit cycle when
     * the band was only 0.5 microstep). One microstep (2.56 J = 0.225 deg) is finer
     * than the host's own position unit, so this costs no usable resolution. */
    const float e_tol = 1.0f * m->tol_j;
    float e_eff = e;
    if (e > e_tol) e_eff -= e_tol;
    else if (e < -e_tol) e_eff += e_tol;
    else e_eff = 0.0f;

    /* --- rest-only holding integrator ---
     * At a hold (reference done, rotor still) nudge the commanded velocity to hold
     * a static load. Deadbanded and clamped; frozen + bled while moving so it can
     * never wind up on acceleration lag (the old runaway). Adds to vout in J/s. */
    bool at_rest = (m->vref == 0.0f) &&
                   (m->mode != MOTION_POSITION || m->ref_done);
    bool shaft_still = fabsf(m->vmeas) < 25.0f;
    if ((at_rest && shaft_still) || m->corr_in_motion) {
        float ec = e;
        const float db = 1.0f * m->tol_j;        /* match the position tolerance: no push inside it */
        if (ec > db) ec -= db;
        else if (ec < -db) ec += db;
        else ec = 0.0f;
        /* integrate position error into a velocity bias (J/s) */
        m->i_hold = clampf(m->i_hold + m->ki * ec * m->cycle_j, -m->i_max, m->i_max);
    } else {
        m->i_hold *= 0.999f;    /* bleed toward zero while moving */
    }

    /* --- VELOCITY-OUTPUT control law (the fix) ---
     * Commanded shaft velocity = planned feed-forward + proportional pull toward
     * the reference position - velocity damping + the rest-only hold bias. As the
     * error -> 0 and vref = 0, vout -> 0 -> no steps -> no buzz. No gate. */
    /* velocity estimate for the damping term: a per-tick raw difference of the
     * measured rotor, NOT the 25 ms-filtered vmeas. A standstill limit cycle /
     * detent ring reverses every few ms (bench buzz, sim still_t) -- far inside the
     * 25 ms filter, which smooths out the very oscillation the damper must catch.
     * The loop damps on the fast raw velocity; servo.c still reports the filtered
     * vmeas as Present_Speed. */
    /* Pure position->velocity law (curiousscientist / SimpleFOC velocity-output):
     *   vout = vref + kp*e + i_hold
     * The field integral (vout -> field_j -> steps) IS the inner velocity stage and
     * the stepper following its field IS the physical velocity loop. A position
     * proportional around that single integrator is a FIRST-ORDER lag: stable for
     * any kp with kp*dt < ~2, no ringing, and vout -> 0 as e -> 0 (quiet hold).
     * A measurement derivative (-kd*d(j_meas)/dt) is NOT added: it differentiates a
     * quantized encoder (1 count @2 kHz = 500 J/s), and on the bench it drove a
     * growing oscillation / runaway. The kd register instead lightly damps the
     * REFERENCE-tracking (see below), never the raw measurement. */
    float vraw = m->jm_have ? (dj / m->tick_s) : 0.0f;
    m->vraw_f += VRAW_LP * (vraw - m->vraw_f);          /* kept for telemetry/diagnostics */
    /* least-squares slope of the rotor over the last MOTION_DAMP_N ticks for the
     * field-angle damper, with vref read at the window centre (same lag). See the
     * estimator note in motion.h. */
    {
        m->jm_hist[m->hist_i] = j_meas;
        m->vref_hist[m->hist_i] = m->vref;
        m->hist_i = (uint8_t)((m->hist_i + 1u) % MOTION_DAMP_N);   /* now = oldest */
        if (m->hist_n < MOTION_DAMP_N) {
            m->hist_n++;
        } else {
            float w_raw = motion_ls_slope(m->jm_hist, m->hist_i, MOTION_DAMP_N, m->tick_s);
            /* window centre c = (N-1)/2 samples from the oldest; mean of the two
             * neighbours (identical for odd N) */
            uint8_t lo = (uint8_t)((MOTION_DAMP_N - 1u) / 2u), hi = (uint8_t)(MOTION_DAMP_N / 2u);
            float vref_c = 0.5f * (m->vref_hist[(m->hist_i + lo) % MOTION_DAMP_N] +
                                   m->vref_hist[(m->hist_i + hi) % MOTION_DAMP_N]);
            m->w_f    += MOTION_DAMP_LP * (w_raw  - m->w_f);
            m->vref_f += MOTION_DAMP_LP * (vref_c - m->vref_f);
        }
    }
    /* The reference feed-forward (vref) carries the planned motion under the
     * vmax/accel profile; the proportional term only TRIMS the position error. Bound
     * the trim so a large position error (start of a big move, or the motor lagging
     * the ramp) cannot command a velocity spike that outruns the rotor into the
     * torque cap and trips a false slip (bench: a 1024-count move stalled). The trim
     * is capped to the following-error limit's worth of velocity, which is also what
     * the reference generator already respects. */
    float p_trim = m->kp * e_eff;
    float trim_max = m->kp * (0.5f * m->cycle_j);      /* trim saturates at the FE limit's error */
    p_trim = clampf(p_trim, -trim_max, trim_max);
    float vout = m->kff_v * m->vref
               + p_trim
               + m->i_hold;

    vout = clampf(vout, -m->vmax, m->vmax);
    m->vout = vout;

    /* --- integrate the commanded velocity into the field, quantize to a STEP RATE ---
     * The field is wherever the emitted steps have taken it; vout is a rate; the
     * sub-microstep remainder lives in field_j (no separate accumulator). */
    /* Lead is bounded to HALF the load-angle limit. Unbounded, lead x speed exceeded
     * field_adv_max above ~700 J/s (30 ms) and the emitted field sat at rotor + 1/4 cycle
     * = full forward torque whatever field_j asked for: a runaway (bench 2026-11-21,
     * 10:1 geared motor). Half keeps field_j's full-braking command braking. */
    float lead_ff = clampf(m->lead_s * vout, -0.5f * m->field_adv_max, 0.5f * m->field_adv_max);
    m->field_j += vout * m->tick_s;

    /* ANTI-WINDUP on the field integrator (the torque limit, done right).
     * Torque ~ sin(2*pi*(field-rotor)/cycle) peaks at +-1/4 cycle = field_adv_max.
     * The field may NOT lead/lag the measured rotor by more than that -- past the
     * peak the motor makes LESS torque and loses sync. So clamp the field integrator
     * to j_meas +- field_adv_max. This is plain integrator anti-windup: if the rotor
     * lags, the field stops winding further ahead and WAITS at the max-torque angle
     * for the rotor to catch up (the move just takes longer). It is NOT the old
     * runaway hard-clamp: that clamp REFLECTED the rotor's overshoot back into the
     * field (field := rotor - 1/4 cycle), so a rotor flying past target dragged the
     * field with it. Here the clamp only bounds how far field LEADS rotor; it never
     * forces the field to chase an overshooting rotor past the target, and it never
     * reverses a legitimate command. */
    if (m->field_j > j_meas + m->field_adv_max) m->field_j = j_meas + m->field_adv_max;
    if (m->field_j < j_meas - m->field_adv_max) m->field_j = j_meas - m->field_adv_max;

    /* Present_Load (servo.c) reads the commanded load angle = field - rotor. */
    /* Field-angle damping: field placed behind the rotor by kdamp x velocity error
     * (soft deadband so a quiet hold stays quiet). Not integrated; the emitted field
     * is clamped to the same +-field_adv_max torque limit as the integrator. */
    float verr = m->w_f - m->vref_f;
    if (verr >  m->damp_db) verr -= m->damp_db;
    else if (verr < -m->damp_db) verr += m->damp_db;
    else verr = 0.0f;
    float damp = (m->hist_n >= MOTION_DAMP_N) ? -m->kdamp * verr : 0.0f;
    damp = clampf(damp, -m->field_adv_max, m->field_adv_max);
    float f_emit = m->field_j + lead_ff + damp;
    if (f_emit > j_meas + m->field_adv_max) f_emit = j_meas + m->field_adv_max;
    if (f_emit < j_meas - m->field_adv_max) f_emit = j_meas - m->field_adv_max;
    m->damp_off = f_emit - (m->field_j + lead_ff);
    m->last_err = -(f_emit - j_meas);

    int32_t des = m->step0 + round_i32((f_emit - m->field0_j) / m->j_per_ustep);
    int32_t n = des - m->step_pos;
    if (n > m->max_steps_per_tick) n = m->max_steps_per_tick;
    if (n < -m->max_steps_per_tick) n = -m->max_steps_per_tick;
    m->step_pos += n;
    m->last_n = n;
    return n;
}

bool motion_moving(const motion_t *m)
{
    if (!m->enabled) return false;
    if (m->v != 0.0f || m->vff != 0.0f) return true;
    if (m->mode == MOTION_POSITION && fabsf(m->target - m->p) > 0.5f * m->tol_j) return true;
    return false;
}
