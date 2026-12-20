/* servo.c — see servo.h */
#include "servo.h"
#include "servo_units.h"
#include "sts_protocol.h"
#include "tmc2209.h"
#include <math.h>
#include <string.h>

#define J_PER_USTEP  SERVO_J_PER_USTEP                     /* 200-step motor, SERVO_USTEPS microsteps */
#define CYCLE_J      (J_PER_USTEP * 4.0f * SERVO_USTEPS)   /* 4 full steps (same J at any resolution) */
#define FULLSTEP_J   (J_PER_USTEP * (float)SERVO_USTEPS)
#define EEPROM_END   40u                   /* registers 0..39 are EEPROM */
#define SETTLE_TICKS 100u                  /* 50 ms at 2 kHz */
#define OVL_HOLD     2000u                 /* 1 s */
/* Direction probe (bench 2026-11-07: an arm motor turned the opposite way to the
 * bench motor with the same cable batch, so the loop ran away until the stall
 * cut-out). On the first enable: hold PROBE_HOLD ticks (rotor snaps to the field,
 * rings with a heavy arm), ramp the field +PROBE_USTEPS and back over 2 x
 * PROBE_RAMP ticks, and fit shaft position vs commanded microsteps. The slope's
 * sign is the direction; a least-squares fit over the slow ramp rides out the
 * ringing a before/after difference would trip on. */
#define PROBE_HOLD     300u               /* 150 ms */
#define PROBE_RAMP     400u               /* 200 ms each way */
#define PROBE_USTEPS   (2 * SERVO_USTEPS) /* 2 full steps = 3.6 deg */
#define PROBE_MIN_SLOPE (0.3f * J_PER_USTEP)   /* below this: inconclusive (jammed?) */
/* Streamed goals (LeRobot / teleop write Goal_Position at 30-50 Hz). Treating each
 * one as "go there and stop" makes the plan lag by v/(2a) and pulse at the stream
 * rate. Instead, when goal writes keep arriving within STREAM_MAX_GAP of each
 * other, the target moves linearly from where it is now to the newest goal over
 * SEG_STRETCH x the measured goal period, with that segment's speed as velocity
 * feed-forward. Costs about one goal period of delay; gives a continuous target
 * and absorbs host timing jitter. A lone goal write (gap > STREAM_MAX_GAP) is
 * handled exactly as before. */
#define STREAM_MAX_GAP 400u               /* 200 ms */
#define SEG_STRETCH    1.2f               /* segment length vs period: >1 so a slightly late goal doesn't stop the plan */
/* ---- jitter-buffered playout (reg 73 = 2) ----------------------------------------
 * Linear segments (reg 73 = 1) turn arrival jitter into speed steps: every goal starts a
 * new segment of fixed length, so a goal that arrives early or late changes the slope.
 * Playout keeps the stream's own clock instead. Each goal is given a PLAYOUT TIME on the
 * board's clock: the previous sample's time plus the tracked goal period T, nudged toward
 * (arrival + delay) by a small gain (a phase-locked loop). Arrival time therefore only
 * sets the average rate and phase; one late goal moves its playout time by gain x lateness
 * and the buffered delay absorbs the rest. The target is the line (or Hermite curve)
 * through the (time, value) samples evaluated at "now", fed through a critically damped
 * follower, so target and feed-forward speed are continuous. A host stall (no goal for
 * longer than the buffer) coasts for a fraction of a period with the speed fading to zero,
 * then holds; the first goal after it is placed a half period ahead, and the follower's
 * speed is capped near the recent stream speed so there is no sprint to catch up. */
#define PL_MIN_NEXT_T   0.5f    /* a sample is never played earlier than this many periods after the previous */
#define PL_MIN_GAP      8u      /* ticks: a first gap shorter than this is a burst, not a period */
#define PL_STALL_T      2.5f    /* gap above this many periods = stall: no rate update, no speed update */
static float pl_clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static void pl_push(servo_t *s, float P, float g)
{
    if (s->pl_n == SERVO_PL_N) {
        for (uint8_t k = 1; k < SERVO_PL_N; k++) { s->pl_P[k - 1] = s->pl_P[k]; s->pl_g[k - 1] = s->pl_g[k]; }
        s->pl_n--;
    }
    s->pl_P[s->pl_n] = P;
    s->pl_g[s->pl_n] = g;
    s->pl_n++;
}
/* A streamed goal arrived (gap = ticks since the previous one). First = stream start. */
static void pl_arrive(servo_t *s, float gj, uint32_t gap, bool stamped, uint16_t stamp, bool start)
{
    const servo_cfg_t *c = &s->cfg;
    float T = s->stream_T;
    if (T < 2.0f) T = 2.0f;
    float D = c->pl_delay_T * T;
    if (start) {
        s->pl_ref = s->ticks;
        s->pl_n = 0;
        pl_push(s, 0.0f, s->mo.p);
        pl_push(s, D, gj);
        s->pl_x = s->mo.p;
        s->pl_v = s->mo.v * c->tick_s;
        /* velocity prior: one period of path between the last two goals, capped near the last stream speed */
        float cap = c->pl_vcap_x * s->pl_sabs + c->pl_vfloor * c->tick_s;
        float sl = pl_clampf((gj - s->pl_gj_last) / T, -cap, cap);
        (void)gap;
        s->pl_s = sl;
        s->pl_sabs = fabsf(sl);
        return;
    }
    float el = (float)(int32_t)(s->ticks - s->pl_ref);
    for (uint8_t k = 0; k < s->pl_n; k++) s->pl_P[k] -= el;
    s->pl_ref = s->ticks;
    float Pp = s->pl_P[s->pl_n - 1];
    /* With Stream_Stamp the spacing of this goal from the previous one is the host's own, exact;
     * arrival only trims the phase, slowly. Without it the spacing is the learned period. */
    bool stampd = stamped && s->pl_stamp_ok;
    float step = T, kap = c->pl_kappa;
    if (stampd) {
        step = (float)(uint16_t)(stamp - s->pl_stamp_prev) * (0.0001f / c->tick_s);
        step = pl_clampf(step, PL_MIN_NEXT_T * T, 12.0f * T);
        kap = c->pl_kappa_stamp;
    }
    float nominal = Pp + step;                               /* where it would land with no correction */
    float Pn = nominal + kap * (D - nominal);                /* PLL toward arrival + D (arrival is 0 now) */
    bool stall = !stampd && (float)gap > PL_STALL_T * T;     /* stamps make a stall's jump legitimate speed */
    if (Pn < c->pl_dmin_T * T) Pn = c->pl_dmin_T * T;
    if (Pn < Pp + PL_MIN_NEXT_T * T) Pn = Pp + PL_MIN_NEXT_T * T;
    float sl = (gj - s->pl_g[s->pl_n - 1]) / (Pn - Pp);
    if (stall) {
        float cap = c->pl_vcap_x * s->pl_sabs + c->pl_vfloor * c->tick_s;
        sl = pl_clampf(sl, -cap, cap);
    } else {
        float a = fabsf(sl);
        s->pl_sabs = a > s->pl_sabs ? a : s->pl_sabs + 0.1f * (a - s->pl_sabs);
    }
    s->pl_s = sl;
    pl_push(s, Pn, gj);
}
/* Evaluate the curve at now; returns position u and its speed us (J/tick). */
static bool pl_curve(const servo_t *s, float *u, float *us)
{
    const servo_cfg_t *c = &s->cfg;
    float tau = (float)(int32_t)(s->ticks - s->pl_ref);
    uint8_t n = s->pl_n;
    const float *P = s->pl_P, *g = s->pl_g;
    if (tau >= P[n - 1]) {                                   /* underrun: coast, speed fading to zero, then hold */
        float d = tau - P[n - 1], Tc = c->pl_coast_ms * 0.001f / c->tick_s;
        if (Tc < 1.0f) Tc = 1.0f;
        float cap = c->pl_vcap_x * s->pl_sabs + c->pl_vfloor * c->tick_s;
        float sl = pl_clampf(s->pl_s, -cap, cap);
        if (d < Tc) { *u = g[n - 1] + sl * (d - d * d / (2.0f * Tc)); *us = sl * (1.0f - d / Tc); }
        else        { *u = g[n - 1] + sl * 0.5f * Tc;               *us = 0.0f; return true; }
        return false;
    }
    if (tau <= P[0]) { *u = g[0]; *us = 0.0f; return false; }
    uint8_t k = 1;
    while (k < n - 1 && tau >= P[k]) k++;                    /* P[k-1] <= tau < P[k] */
    float h = P[k] - P[k - 1], f = (tau - P[k - 1]) / h, sec = (g[k] - g[k - 1]) / h;
    if (!c->pl_hermite) { *u = g[k - 1] + (g[k] - g[k - 1]) * f; *us = sec; return false; }
    float m0 = k >= 2 ? (g[k] - g[k - 2]) / (P[k] - P[k - 2]) : sec;
    float m1 = k + 1 < n ? (g[k + 1] - g[k - 1]) / (P[k + 1] - P[k - 1]) : sec;
    float f2 = f * f, f3 = f2 * f;
    *u  = (2*f3 - 3*f2 + 1) * g[k - 1] + (f3 - 2*f2 + f) * h * m0 + (-2*f3 + 3*f2) * g[k] + (f3 - f2) * h * m1;
    *us = ((6*f2 - 6*f) * g[k - 1] + (3*f2 - 4*f + 1) * h * m0 + (-6*f2 + 6*f) * g[k] + (3*f2 - 2*f) * h * m1) / h;
    return false;
}
/* One tick: curve -> follower -> (target J, feed-forward speed J/s). */
static void pl_tick(servo_t *s, float *tgt, float *vff)
{
    const servo_cfg_t *c = &s->cfg;
    float u, us;
    bool held = pl_curve(s, &u, &us);            /* true once the coast is over and the curve is parked */
    if (c->pl_wn_hz <= 0.0f) {                               /* no follower: the curve itself */
        s->pl_x = u; s->pl_v = us;
    } else {
        float w = 6.2831853f * c->pl_wn_hz * c->tick_s;      /* rad/tick */
        float in = c->pl_lead ? u + (2.0f / w) * us : u;
        float dv = w * w * (in - s->pl_x) - 2.0f * w * s->pl_v;
        /* never ask the planner for more acceleration than Acceleration allows: when it can't keep
         * up it runs behind and its stopping law adds speed on top of the feed-forward (a sprint) */
        float dvm = 0.9f * s->mo.amax * c->tick_s * c->tick_s;
        if (dvm > 0.0f) dv = pl_clampf(dv, -dvm, dvm);
        s->pl_v += dv;
        float cap = c->pl_vcap_x * s->pl_sabs + c->pl_vfloor * c->tick_s;
        float vm = s->mo.vmax * c->tick_s;
        if (cap > vm) cap = vm;
        s->pl_v = pl_clampf(s->pl_v, -cap, cap);
        s->pl_x += s->pl_v;
        /* parked and settled: an exact zero feed-forward hands over to the plan-and-stop planner.
         * Never while the curve is live: vff == 0 switches the planner and breaks the stream. */
        if (held && fabsf(in - s->pl_x) < 0.05f && fabsf(s->pl_v) < 0.002f) { s->pl_x = in; s->pl_v = 0.0f; }
    }
    *tgt = s->pl_x;
    *vff = s->pl_v / c->tick_s;
}
#define MOVING_STILL_V      40.0f          /* |speed| below this = shaft stopped (units/s) */
#define MOVING_STILL_TICKS  20u            /* ... for 10 ms before Moving clears */

static void nolock(void *ctx) { (void)ctx; }

void servo_cfg_default(servo_cfg_t *cfg)
{
    cfg->tick_s = 0.0005f;               /* 2 kHz */
    /* Defaults when the host leaves Goal_Speed / Acceleration at 0. Gentle on
     * purpose: the direct-drive, low-inertia bare motor oscillates if the reference
     * ramps faster than the velocity loop can track (bench 2026-11-08). A real
     * STS3215 at 7.4 V is ~0.75 rev/s; we default LOWER (0.4 rev/s) with a soft
     * accel so an unconfigured servo moves cleanly out of the box. The host raises
     * both via Goal_Speed / Acceleration when the load can take it (the motor itself
     * does 60 rev/s; the limit here is the controller/plant match, not the motor). */
    cfg->vmax_default = 0.40f * 4096.0f;   /* ~0.4 rev/s */
    cfg->amax_default = 1.0f * 4096.0f;    /* ~1 rev/s^2 ramp */
    /* Ceilings for host-written Goal_Speed / Acceleration. These used to be the
     * defaults above, so the host could only go SLOWER than 0.4 rev/s / 1 rev/s^2
     * (bench 2026-11-21: through a 10:1 gearbox that is ~14 deg/s at the output).
     * Bench-measured motor limits (motion_limits run 3, 15 V, unloaded): >=60 rev/s
     * top speed, ~2000 rev/s^2 to 20 rev/s. 20 rev/s is above the Goal_Speed
     * register range (32767 = 8 rev/s), so the register is the effective limit. */
    /* Geared (Gear_Ratio > 1) defaults are referenced to the JOINT, so a 10:1 shoulder
     * moves at a sensible output speed out of the box: 800 joint units/s = 70 deg/s
     * (motor 8000 J/s = 2 rev/s) and 2540 joint units/s^2 (the bench-clean Accel 254
     * equivalent, motor 25400 J/s^2). They scale with N and are capped at the ceilings
     * below. Ratio 1 keeps vmax_default / amax_default exactly. */
    cfg->vmax_default_joint = 800.0f;
    cfg->amax_default_joint = 2540.0f;
    cfg->vmax_ceiling = 20.0f * 4096.0f;
    cfg->amax_ceiling = 2000.0f * 4096.0f;
    cfg->imax_ma = 1000;                 /* bench: full dynamics at ~0.8-1.0 A on 15 V */
    cfg->rsense_mohm = 110;
    cfg->enc_fail_ticks = 20;            /* 10 ms of bad reads */
    cfg->min_motor_mv = 5500;            /* USB-only VSYS reads ~4.8 V */
    cfg->stream_interp = 2;              /* reg 73 power-up value: 2 = jitter-buffered playout, so stock hosts get it (STREAM_PLAYOUT.md s3) */
    cfg->pl_delay_T = 1.0f;
    cfg->pl_kappa = 0.15f;
    cfg->pl_kappa_stamp = 0.1f;
    cfg->pl_wn_hz = 3.0f;
    cfg->pl_coast_ms = 40.0f;
    cfg->pl_hermite = false;
    cfg->pl_lead = true;
    cfg->pl_vcap_x = 1.25f;
    cfg->pl_vfloor = 30.0f;
    cfg->pl_dmin_T = 0.5f;
    /* Field lead OFF by default (bench 2026-11-21). 30 ms (tuned on the slow direct-drive
     * arm) ran the geared motor away above ~700 units/s: lead x speed exceeded the 1/4-cycle
     * clamp, pinning the field at full forward torque relative to the rotor. motion.c now
     * also bounds the lead term; reg 72 can still turn it on. */
    cfg->lead_s = 0.0f;
}

static int32_t wrap4096(int32_t x)
{
    x %= 4096;
    return x < 0 ? x + 4096 : x;
}

static int32_t round_i(float x) { return (int32_t)(x >= 0.0f ? x + 0.5f : x - 0.5f); }

/* Measured position in the units the host sees: motor J at ratio 1 (the original
 * expression, untouched), joint units when geared. j_meas is exact for |M| < 2^24
 * counts (~1000 motor revs), far beyond any joint travel. */
static int32_t joint_i(const servo_t *s)
{
    return s->geared ? round_i(s->j_meas / s->gear_n) : round_i(s->j_meas);
}

/* Request a flash record (call with the lock held). ARMED = about to move away from the
 * last clean M; CLEAN = shaft still, write the current M. One request at a time. */
static void nv_req_locked(servo_t *s, uint8_t kind)
{
    if (s->nv_inflight || s->nv_req) return;
    if (kind == 1 && s->armed) return;
    s->nv_req = kind;
}
static void nv_request(servo_t *s, uint8_t kind)
{
    s->lock(s->lock_ctx);
    nv_req_locked(s, kind);
    s->unlock(s->lock_ctx);
}

static void on_reg(void *ctx, uint8_t addr)
{
    servo_t *s = (servo_t *)ctx;
    switch (addr) {
    case STS_REG_TORQUE_ENABLE:   s->f_torque = true; break;
    case STS_REG_GOAL_POSITION:   s->goal_dirty = true; s->f_goal = true; break;
    case STS_REG_STREAM_STAMP:    s->f_stamp = true; break;
    case STS_REG_POSITION_OFFSET:
        s->f_offset = true;
        /* Re-publish Present_Position NOW (core0, under the packet lock) instead of
         * waiting for the next control tick. LeRobot calibration writes
         * Homing_Offset and reads Present_Position straight back to seed its
         * range-of-motion min/max; a read inside the 0.5 ms tick window would
         * return the pre-offset value (caught by lerobot_homing_check on sim_pty).
         * rev_base is a multiple of 4096, so it drops out of the wrapped value. */
        if (s->have_pos) {
            int32_t off = sts_sign_mag_decode(sts_ct_get_u16(&s->ct, STS_REG_POSITION_OFFSET), 11);
            sts_ct_set_u16(&s->ct, STS_REG_PRESENT_POSITION,
                           sts_sign_mag_encode(wrap4096(joint_i(s) - off), 15));
            /* LeRobot calibration writes Homing_Offset at a known pose: that re-trusts
             * the multi-turn count. */
            if (s->geared && s->turn_seeded && s->turn_state == STS_TURN_UNTRUSTED) {
                s->turn_state = STS_TURN_TRUSTED;
                s->clean_pending = true;
                s->ct.mem[STS_REG_TURN_STATE] = STS_TURN_TRUSTED;
            }
        }
        break;
    case STS_REG_TURN_STATE:
        if (s->geared && s->turn_seeded && s->ct.mem[STS_REG_TURN_STATE] == STS_TURN_TRUSTED
            && s->turn_state == STS_TURN_UNTRUSTED) {
            s->turn_state = STS_TURN_TRUSTED;
            s->clean_pending = true;
        }
        s->ct.mem[STS_REG_TURN_STATE] = s->turn_state;   /* any other write: restore the real state */
        break;
    case STS_REG_CAP_IDX:
        tt_fill_window(&s->tt, &s->ct, sts_ct_get_u16(&s->ct, STS_REG_CAP_IDX));
        break;
    default: break;
    }
}

void servo_init(servo_t *s, const servo_cfg_t *cfg,
                void (*lock)(void *), void (*unlock)(void *), void *lock_ctx)
{
    memset(s, 0, sizeof *s);
    s->cfg = *cfg;
    s->lock = lock ? lock : nolock;
    s->unlock = unlock ? unlock : nolock;
    s->lock_ctx = lock_ctx;
    s->dir = 1;
    s->gear_eff = 100;
    s->gear_n = 1.0f;
    tt_init(&s->tt);
    sts_ct_init(&s->ct, on_reg, s);
    sts_dispatch_init(&s->disp, &s->ct);
    motion_init(&s->mo, cfg->tick_s, J_PER_USTEP, CYCLE_J);
    s->mo.max_steps_per_tick = SERVO_MAX_STEPS_TICK;
    s->mo.lead_s = cfg->lead_s;
    int lead_ms = (int)(cfg->lead_s * 1000.0f + 0.5f);
    s->ct.mem[STS_REG_FIELD_LEAD_MS] = (uint8_t)(lead_ms < 0 ? 0 : (lead_ms > 60 ? 60 : lead_ms));
    s->ct.mem[STS_REG_STREAM_INTERP] = cfg->stream_interp;
}

void servo_apply_eeprom(servo_t *s, const uint8_t *eeprom, uint8_t len)
{
    if (len > EEPROM_END) len = EEPROM_END;
    for (uint8_t a = 0; a < len; a++) {
        if (a <= STS_REG_MODEL_NUMBER + 1) continue;  /* firmware/model identity: keep */
        s->ct.mem[a] = eeprom[a];
    }
}

void servo_apply_turn(servo_t *s, const uint8_t blk[12])
{
    if (blk[0] != 1) return;                     /* absent / unknown version */
    s->turn_have_saved = true;
    s->turn_saved_state = blk[1];
    s->turn_saved_m = (int32_t)((uint32_t)blk[4] | (uint32_t)blk[5] << 8 | (uint32_t)blk[6] << 16 | (uint32_t)blk[7] << 24);
    s->turn_saved_ratio = (uint16_t)(blk[8] | blk[9] << 8);
}

static void nv_build(const servo_t *s, uint8_t rec[SERVO_NV_LEN], uint8_t state, int32_t m)
{
    memcpy(rec, s->ct.mem, EEPROM_END);
    memset(rec + EEPROM_END, 0, SERVO_NV_LEN - EEPROM_END);
    rec[40] = 1;                                 /* turn block version */
    rec[41] = state;
    rec[44] = (uint8_t)m; rec[45] = (uint8_t)(m >> 8); rec[46] = (uint8_t)(m >> 16); rec[47] = (uint8_t)((uint32_t)m >> 24);
    rec[48] = (uint8_t)s->gear_eff; rec[49] = (uint8_t)(s->gear_eff >> 8);
}

bool servo_nv_take(servo_t *s, uint8_t rec[SERVO_NV_LEN])
{
    bool got = false;
    s->lock(s->lock_ctx);
    if (s->nv_req && !s->nv_inflight) {
        uint8_t state;
        int32_t m;
        if (s->nv_req == 1) { state = SERVO_REC_ARMED; m = s->clean_m; }
        else { state = s->turn_state == STS_TURN_TRUSTED ? SERVO_REC_CLEAN : SERVO_REC_UNTRUSTED; m = s->enc_accum; }
        s->nv_kind = s->nv_req;
        s->nv_m = m;
        s->nv_req = 0;
        s->nv_inflight = true;
        s->rec_valid = true;
        s->rec_state = state;
        s->rec_m = m;
        nv_build(s, rec, state, m);
        got = true;
    }
    s->unlock(s->lock_ctx);
    return got;
}

void servo_nv_done(servo_t *s)
{
    s->lock(s->lock_ctx);
    if (s->nv_inflight) {
        s->nv_inflight = false;
        if (s->nv_kind == 1) {
            s->armed = true;
        } else {
            s->armed = false;
            s->clean_pending = false;
            s->clean_m = s->nv_m;
            s->clean_j = (float)s->nv_m * 0.25f;
        }
    }
    s->unlock(s->lock_ctx);
}

void servo_nv_snapshot(servo_t *s, uint8_t rec[SERVO_NV_LEN])
{
    s->lock(s->lock_ctx);
    if (s->rec_valid) nv_build(s, rec, s->rec_state, s->rec_m);
    else nv_build(s, rec, SERVO_REC_UNTRUSTED, s->enc_accum);   /* nothing recorded yet: untrusted */
    s->unlock(s->lock_ctx);
}

size_t servo_handle_packet(servo_t *s, const sts_packet_t *pkt, uint8_t *resp, uint8_t *sync_slot)
{
    s->lock(s->lock_ctx);
    size_t n = sts_dispatch(&s->disp, pkt, resp);
    uint8_t slot = s->disp.sync_slot;
    s->unlock(s->lock_ctx);
    if (sync_slot) *sync_slot = slot;
    return n;
}

static void update_encoder(servo_t *s, const servo_in_t *in)
{
    if (in->enc_ok) {
        if (!s->have_pos) {
            s->enc_accum = in->enc_angle;
            s->have_pos = true;
            s->j_prev = (float)s->enc_accum * 0.25f;
        } else {
            int32_t d = (int32_t)in->enc_angle - s->enc_prev;
            if (d > 8192) d -= 16384;
            if (d < -8192) d += 16384;
            s->enc_accum += d;
        }
        s->enc_prev = in->enc_angle;
        s->j_meas = (float)s->enc_accum * 0.25f;   /* 16384 counts -> 4096 J */
        s->bad_enc = 0;
    } else if (s->bad_enc < 0xFFFFu) {
        s->bad_enc++;
        if (s->bad_enc >= s->cfg.enc_fail_ticks)
            s->fault |= SERVO_FAULT_ENCODER;
    }
    if (in->drv_status & (TMC_DS_SHORT_MASK | TMC_DS_OT))
        s->fault |= SERVO_FAULT_DRIVER;
}

void servo_tick(servo_t *s, const servo_in_t *in, servo_out_t *out)
{
    const float dt = s->cfg.tick_s;
    s->ticks++;

    /* ---------- 1. sensors (no lock) ---------- */
    const bool tt_on = s->tt.state != TT_IDLE || s->ct.mem[STS_REG_TEST_MODE] != 0;
    const int32_t pre_accum = s->enc_accum;      /* for unwrapping the test-mode burst samples */
    const int32_t pre_prev = s->enc_prev;
    const bool    pre_have = s->have_pos;
    update_encoder(s, in);
    bool can_clear = s->have_pos && s->bad_enc == 0
                  && !(in->drv_status & (TMC_DS_SHORT_MASK | TMC_DS_OT));

    /* ---------- 2. commands in (lock) ---------- */
    s->lock(s->lock_ctx);
    sts_ctrl_table_t *ct = &s->ct;

    /* A fresh torque-enable request is the only way to clear a latched fault. */
    if (s->f_torque && ct->mem[STS_REG_TORQUE_ENABLE] && s->fault && can_clear)
        s->fault = 0;
    if (s->fault && ct->mem[STS_REG_TORQUE_ENABLE]) {
        ct->mem[STS_REG_TORQUE_ENABLE] = 0;          /* faults drop torque (unload) */
        s->f_torque = true;
    }

    bool     tq_req  = ct->mem[STS_REG_TORQUE_ENABLE] != 0;
    uint8_t  mode    = ct->mem[STS_REG_MODE];
    int32_t  offset  = sts_sign_mag_decode(sts_ct_get_u16(ct, STS_REG_POSITION_OFFSET), 11);
    uint16_t min_lim = sts_ct_get_u16(ct, STS_REG_MIN_ANGLE_LIMIT);
    uint16_t max_lim = sts_ct_get_u16(ct, STS_REG_MAX_ANGLE_LIMIT);
    uint16_t gspeed  = sts_ct_get_u16(ct, STS_REG_GOAL_SPEED);
    uint8_t  accel   = ct->mem[STS_REG_ACCELERATION];
    uint16_t tlim    = sts_ct_get_u16(ct, STS_REG_TORQUE_LIMIT);
    uint16_t mtlim   = sts_ct_get_u16(ct, STS_REG_MAX_TORQUE_LIMIT);
    uint8_t  pcoef   = ct->mem[STS_REG_P_COEF];
    uint8_t  kr      = ct->mem[STS_REG_KP_RANGE];
    if (kr > 2) kr = 2;
    uint8_t  dcoef   = ct->mem[STS_REG_D_COEF];
    uint8_t  icoef   = ct->mem[STS_REG_I_COEF];
    uint8_t  vmin    = ct->mem[STS_REG_MIN_VOLT_LIMIT];
    uint8_t  vmaxr   = ct->mem[STS_REG_MAX_VOLT_LIMIT];
    uint8_t  tmax    = ct->mem[STS_REG_MAX_TEMP_LIMIT];
    uint8_t  mdir    = ct->mem[STS_REG_MOTOR_DIR];
    uint8_t  lead_ms = ct->mem[STS_REG_FIELD_LEAD_MS];
    uint8_t  smode   = ct->mem[STS_REG_STREAM_INTERP];       /* 0 off, 1 linear segments, >=2 playout */
    bool     edge_on = false;
    if (tt_on) tt_regs_in(&s->tt, ct);

    if (s->have_pos) {
        /* Gear ratio: latched from reg 37 only while the motor isn't running (as
         * Motor_Direction). The first read also restores the multi-turn count. */
        uint16_t gx = sts_ct_get_u16(ct, STS_REG_GEAR_RATIO);
        uint16_t geff = gx < 100 ? 100 : gx;
        if (!s->turn_seeded) {
            s->turn_seeded = true;
            s->gear_eff = geff;
            s->geared = geff > 100;
            s->gear_n = sts_gear_n(geff);
            if (s->geared) {
                if (s->turn_have_saved && s->turn_saved_ratio == geff) {
                    s->enc_accum = sts_nearest_turn(s->turn_saved_m, (uint16_t)s->enc_prev);
                    s->turn_state = s->turn_saved_state == SERVO_REC_CLEAN ? STS_TURN_TRUSTED : STS_TURN_UNTRUSTED;
                    s->rec_valid = true;
                    s->rec_state = s->turn_saved_state;
                    s->rec_m = s->turn_saved_m;
                } else {                         /* no usable block: angle only, untrusted */
                    s->turn_state = STS_TURN_UNTRUSTED;
                }
                s->j_meas = (float)s->enc_accum * 0.25f;
                s->j_prev = s->j_meas;
                s->clean_m = s->enc_accum;
                s->clean_j = s->j_meas;
                s->clean_pending = s->turn_state != STS_TURN_TRUSTED;
            }
        } else if (!s->motion_on && geff != s->gear_eff) {
            /* Ratio changed (limp): the old count means nothing. Re-zero to the raw angle,
             * untrusted, and owe a CLEAN record. Going back to 1:1 drops all of it. */
            s->gear_eff = geff;
            s->geared = geff > 100;
            s->gear_n = sts_gear_n(geff);
            s->enc_accum = s->enc_prev;
            s->j_meas = (float)s->enc_accum * 0.25f;
            s->j_prev = s->j_meas;
            s->turn_state = s->geared ? STS_TURN_UNTRUSTED : STS_TURN_NONE;
            s->rec_valid = false;
            s->armed = false;
            s->clean_pending = s->geared;
            s->clean_m = s->enc_accum;
            s->clean_j = s->j_meas;
            s->hold_valid = false;
            s->rev_base = sts_rev_base(joint_i(s), offset);
        }
        if (s->geared && s->turn_state == STS_TURN_TRUSTED && (s->fault & SERVO_FAULT_ENCODER)) {
            s->turn_state = STS_TURN_UNTRUSTED;  /* an unwrap gap > 1/2 rev is possible after bad reads */
            nv_req_locked(s, 1);
        }
        int32_t jint = joint_i(s);
        if (!s->torque_on || s->f_offset) {        /* rev base follows the shaft while limp */
            s->rev_base = sts_rev_base(jint, offset);
            s->f_offset = false;
        }
        int32_t present = wrap4096(jint - offset - s->rev_base);
        if (!s->boot_goal_set) {                   /* boot: goal = where the shaft is */
            sts_ct_set_u16(ct, STS_REG_GOAL_POSITION, sts_sign_mag_encode(present, 15));
            s->boot_goal_set = true;
            s->goal_dirty = false;
            s->hold_valid = s->geared; s->hold_j = s->j_meas;
        }
        if (s->f_torque) {
            s->f_torque = false;
            if (tq_req && !s->torque_on) {
                edge_on = true;
                if (!s->goal_dirty) {              /* no goal since limp: hold here */
                    sts_ct_set_u16(ct, STS_REG_GOAL_POSITION, sts_sign_mag_encode(present, 15));
                    s->hold_valid = s->geared; s->hold_j = s->j_meas;
                }
            }
            s->goal_dirty = false;
        }
        s->torque_on = tq_req;

        /* Motor power (or the driver) came back while torque was already on: hold
         * where the shaft IS. A host that kept streaming goals during the outage
         * left a stale goal that can be far away (bench 2026-11-07: shoulder lost
         * 12 V mid-teleop, goal 1291 vs shaft ~3100 -> a ~160 deg swing on return).
         * A torque-enable edge is handled above and honours a pre-written goal. */
        bool can_run = s->torque_on && !s->fault && in->drv_ready
                       && in->vsys_mv >= s->cfg.min_motor_mv;
        if (can_run && !s->motion_on && !edge_on && s->boot_goal_set) {
            sts_ct_set_u16(ct, STS_REG_GOAL_POSITION, sts_sign_mag_encode(present, 15));
            s->goal_dirty = false;
            s->hold_valid = s->geared; s->hold_j = s->j_meas;
        }
    }
    int32_t goal = sts_sign_mag_decode(sts_ct_get_u16(ct, STS_REG_GOAL_POSITION), 15);
    bool goal_event = s->f_goal;
    s->f_goal = false;
    bool stamped = goal_event && s->f_stamp;      /* the host wrote Stream_Stamp before this goal */
    uint16_t stamp = stamped ? sts_ct_get_u16(ct, STS_REG_STREAM_STAMP) : 0;
    if (goal_event) s->f_stamp = false;
    if (goal_event) s->hold_valid = false;      /* the host chose a new goal */
    s->unlock(s->lock_ctx);

    /* ---------- 3. compute (no lock) ---------- */
    bool motor_power = in->vsys_mv >= s->cfg.min_motor_mv;
    bool run = s->torque_on && s->have_pos && !s->fault && in->drv_ready && motor_power;

    /* Stored direction (vendor register). Applied only while the motor isn't
     * running: flipping the step sign mid-move would desynchronise the field
     * bookkeeping. A stored value skips the probe and survives stall faults. */
    if (!s->motion_on) {
        if (mdir == STS_MOTOR_DIR_FORWARD || mdir == STS_MOTOR_DIR_REVERSE) {
            s->dir = mdir == STS_MOTOR_DIR_FORWARD ? 1 : -1;
            s->dir_known = true;
            s->dir_stored = true;
        } else if (s->dir_stored) {               /* host cleared it: probe on next enable */
            s->dir_stored = false;
            s->dir_known = false;
        }
    }

    if (run && (!s->motion_on || edge_on)) {
        s->settle = SETTLE_TICKS;   /* let the rotor snap to the field before trusting it */
        if (!s->dir_known) {
            s->probe_t = 1;
            s->probe_x = 0;
            s->probe_y0 = s->j_meas;
            s->pn = s->psx = s->psy = s->psxx = s->psxy = 0.0f;
        }
    }
    if (!run) s->probe_t = 0;

    /* Torque-test mode (reg 77). Entirely skipped unless requested or active, so the
     * STS path is byte-for-byte what it was. When it owns the output the STS motion
     * core is held disabled (it just tracks the shaft) and its steps are replaced
     * below; on return it re-anchors on the rotor and Goal_Position := present. */
    tt_out_t tout;
    memset(&tout, 0, sizeof tout);
    tout.burst_k = 1;
    if (tt_on) {
        tt_in_t tin;
        memset(&tin, 0, sizeof tin);
        tin.run = run;
        tin.ready = run && s->motion_on && s->settle == 0 && s->probe_t == 0 && s->dir_known && !s->fault;
        tin.dir = s->dir;
        tin.enc_ok = in->enc_ok && s->have_pos;
        tin.y = s->enc_accum;
        tin.v_filt_j = s->v_filt;
        tin.now_us = in->now_us;
        tin.max_steps = SERVO_MAX_STEPS_TICK;
        tin.dt = dt;
        if (in->enc_n > 0 && pre_have && in->enc_ok) {
            int32_t acc = pre_accum, prv = pre_prev;
            uint8_t nb = in->enc_n > TT_MAX_BURST ? TT_MAX_BURST : in->enc_n;
            for (uint8_t k = 0; k < nb; k++) {
                int32_t d = (int32_t)in->enc_burst[k] - prv;
                if (d > 8192) d -= 16384;
                if (d < -8192) d += 16384;
                acc += d;
                prv = in->enc_burst[k];
                tin.by[k] = acc;
                tin.braw[k] = in->enc_burst[k];
                tin.bt[k] = in->enc_burst_t_us[k];
            }
            tin.n = nb;
        } else {
            tin.n = 1;
            tin.by[0] = s->enc_accum;
            tin.braw[0] = in->enc_angle;
            tin.bt[0] = in->now_us;
        }
        tin.mscnt_ok = in->mscnt_ok;
        tin.mscnt = in->mscnt;
        tin.mscnt_seq = in->mscnt_seq;
        tin.mscnt_t_us = in->mscnt_t_us;
        tt_tick(&s->tt, &tin, &tout);
        if (tout.drop_torque) s->fault |= SERVO_FAULT_TEST;
    }
    s->motion_on = run;

    motion_t *mo = &s->mo;
    mo->enabled = run && s->settle == 0 && s->probe_t == 0 && !tout.own;   /* disabled => anchors to the shaft */
    if (s->settle && s->probe_t == 0) s->settle--;

    if (mode == 1) {                          /* wheel (speed) mode */
        mo->mode = MOTION_VELOCITY;
        mo->vmax = s->cfg.vmax_ceiling;
        mo->vcmd = (float)sts_sign_mag_decode(gspeed, 15);
        if (s->geared) {
            mo->vcmd *= s->gear_n;              /* joint units/s -> motor J/s */
            if (mo->enabled && !s->armed && mo->vcmd != 0.0f) {   /* leaving the band: ARMED first */
                nv_request(s, 1);
                mo->vcmd = 0.0f;
            }
        }
    } else {                                  /* position mode (PWM/step modes unsupported) */
        mo->mode = MOTION_POSITION;
        int32_t g = sts_clamp_goal(goal, min_lim, max_lim);
        float gj;
        if (s->geared) {
            mo->vmax = sts_speed_limit_geared(gspeed, s->gear_n, s->cfg.vmax_default_joint, s->cfg.vmax_ceiling);
            /* a goal the firmware itself set to "here" keeps its exact motor J (a joint
             * unit is N motor J: rounding would snap up to N/2 on enable) */
            gj = (s->hold_valid && g == goal) ? s->hold_j : (float)(g + offset + s->rev_base) * s->gear_n;
        } else {
            mo->vmax = sts_speed_limit(gspeed, s->cfg.vmax_default, s->cfg.vmax_ceiling);
            gj = (float)(g + offset + s->rev_base);
        }
        float tgt = gj, vff = 0.0f;
        mo->lead_s = (float)(lead_ms > 60 ? 60 : lead_ms) * 0.001f;
        if (smode != s->stream_mode) { s->streaming = false; s->stream_T_valid = false; s->have_goal_tick = false; s->stream_mode = smode; }
        if (!mo->enabled || smode == 0) {
            s->streaming = false;
            s->have_goal_tick = false;          /* first goal after enabling is never "streamed" */
            s->stream_T_valid = false;
        } else if (smode == 1) {
            if (goal_event) {
                uint32_t gap = s->ticks - s->goal_tick;
                if (s->have_goal_tick && gap >= 2u && gap <= STREAM_MAX_GAP) {
                    if (!s->stream_T_valid) {
                        s->stream_T = (float)gap;
                        s->stream_T_valid = true;
                    } else if ((float)gap < 2.5f * s->stream_T) {   /* a host stall doesn't stretch the estimate */
                        s->stream_T += 0.2f * ((float)gap - s->stream_T);
                    }
                    s->seg_start = s->streaming ? s->interp_j : mo->p;
                    s->seg_end = gj;
                    s->seg_t0 = s->ticks;
                    s->seg_T = SEG_STRETCH * s->stream_T;
                    s->streaming = true;
                } else {
                    s->streaming = false;
                    s->stream_T_valid = false;
                }
                s->goal_tick = s->ticks;
                s->have_goal_tick = true;
            }
            /* goal changed by the firmware itself (enable / power return), or the
             * limits/offset moved it: drop the stream, go straight to the goal */
            if (s->streaming && fabsf(gj - s->seg_end) > 0.5f)
                s->streaming = false;
            if (s->streaming) {
                float fr = (float)(s->ticks - s->seg_t0) / s->seg_T;
                if (fr < 1.0f) {
                    tgt = s->seg_start + (s->seg_end - s->seg_start) * fr;
                    vff = (s->seg_end - s->seg_start) / (s->seg_T * dt);
                } else {
                    tgt = s->seg_end;
                }
            }
        } else {
            /* the stream window scales with the learned period, so a 15 Hz host that stalls
             * for 180 ms is not mistaken for a lone goal */
            uint32_t win = STREAM_MAX_GAP;
            if (s->stream_T_valid && (uint32_t)(4.0f * s->stream_T) > win) win = (uint32_t)(4.0f * s->stream_T);
            if (goal_event) {
                uint32_t gap = s->ticks - s->goal_tick;
                if (!s->stream_T_valid && s->have_goal_tick && gap >= PL_MIN_GAP && gap <= STREAM_MAX_GAP) {
                    s->stream_T = (float)gap;           /* first period; kept across drops (a burst gap would poison it) */
                    s->stream_T_valid = true;
                } else if (s->stream_T_valid && s->have_goal_tick && (float)gap < PL_STALL_T * s->stream_T
                           && (float)gap > 0.4f * s->stream_T) {
                    s->stream_T += 0.05f * ((float)gap - s->stream_T);   /* slow: rate noise is speed noise */
                }
                if (s->have_goal_tick && s->stream_T_valid && gap >= 2u && gap <= win) {
                    pl_arrive(s, gj, gap, stamped, stamp, !s->streaming);
                    s->streaming = true;
                } else {
                    s->streaming = false;
                }
                s->goal_tick = s->ticks;
                s->have_goal_tick = true;
                s->pl_gj_last = gj;
                s->pl_stamp_ok = stamped;
                s->pl_stamp_prev = stamp;
            }
            /* firmware-set goal (enable / power return / limits / offset): drop the stream */
            if (s->streaming && fabsf(gj - s->pl_gj_last) > 0.5f)
                s->streaming = false;
            /* no goal for longer than the stream window: the stream is over, plan-and-stop to the last goal */
            if (s->streaming && s->ticks - s->goal_tick > win)
                s->streaming = false;
            if (s->streaming) pl_tick(s, &tgt, &vff);
        }
        bool held = false;
        if (s->geared && mo->enabled && !s->armed && fabsf(tgt - s->clean_j) > SERVO_TURN_HOLD) {
            /* about to leave the last clean count: get the ARMED record into flash first */
            nv_request(s, 1);
            tgt = s->clean_j + (tgt > s->clean_j ? SERVO_TURN_HOLD : -SERVO_TURN_HOLD);
            vff = 0.0f;
            held = true;
        }
        if (s->gate_held && !held) s->prog_valid = false;   /* the target jumped to the real goal: re-seed the watchdog */
        s->gate_held = held;
        if (vff > mo->vmax) vff = mo->vmax;
        if (vff < -mo->vmax) vff = -mo->vmax;
        s->interp_j = tgt;
        mo->target = tgt;
        mo->vff = vff;
    }
    if (s->geared)
        mo->amax = sts_accel_limit_geared(accel, s->gear_n, s->cfg.amax_default_joint, s->cfg.amax_ceiling);
    else
        mo->amax = sts_accel_limit(accel, s->cfg.amax_default, s->cfg.amax_ceiling);
    /* turned past the band by hand (or overshoot): ARMED now, nothing to hold */
    if (s->geared && s->turn_seeded && !s->armed && fabsf(s->j_meas - s->clean_j) > SERVO_TURN_BAND)
        nv_request(s, 1);

    /* Loop gains from the STS PID registers (21/22/23), VELOCITY-OUTPUT law (see
     * motion.c). kp = commanded velocity per J of position error; kd = velocity
     * damping fraction. Defaults (32/32/0) are stable with no host tuning. I_Coef
     * maps only to the rest-only holding integrator. kp scale is MOTION_KP_SCALE (shared
     * with motion.c) x KP_Range (reg 232: x1/x2/x4). */
    mo->kp = MOTION_KP_SCALE * (float)(1u << kr) * (float)pcoef;
    mo->kd = 0.003125f * (float)dcoef;                 /* dormant in the law (kept for tests) */
    mo->kdamp = MOTION_DAMP_SCALE * (float)s->ct.mem[STS_REG_FIELD_DAMP];   /* vendor reg 74, s */
    mo->damp_db = MOTION_DAMP_DB_UNIT * (float)s->ct.mem[STS_REG_DAMP_DB];   /* vendor reg 233, J/s */
    /* I_Coef 0 (STS default) = NO hold integrator. The velocity-output law is
     * already type-1 (field = integral of vout), so a second integrator around the
     * position tolerance band limit-cycles: bench 2026-11-14, +-4 count 1.2 Hz hunt
     * with the old 0.002 default, +-1 count with it off. Nonzero still maps. */
    mo->ki = 6.25e-5f * (float)icoef;

    /* Torque ceiling: the field-advance clamp scales with the effective
     * Torque_Limit, so a low Torque_Limit lowers both IRUN (below) and the
     * commanded load angle. tl is reused for IRUN later this tick. */
    uint16_t tl = tlim < mtlim ? tlim : mtlim;
    if (tl > 1000) tl = 1000;
    mo->field_adv_max = 0.25f * CYCLE_J * (float)tl / 1000.0f;

    /* The loop damps on the same filtered encoder velocity the host reads for
     * Present_Speed. Update v_filt here (before motion_tick) and hand it to the
     * loop; the filter math is unchanged. */
    float v_inst = (s->j_meas - s->j_prev) / dt;
    s->j_prev = s->j_meas;
    s->v_filt += 0.02f * (v_inst - s->v_filt);   /* ~25 ms time constant */
    mo->vmeas = s->v_filt;

    /* A new goal re-seeds the progress watchdog: the shaft is now (correctly) far
     * from a just-written target, which must not read as "no progress". */
    if (goal_event) s->prog_valid = false;

    uint32_t slips_before = mo->slips;
    out->steps = motion_tick(mo, s->j_meas);
    if (s->probe_t) {
        uint32_t t = (uint32_t)s->probe_t - 1u;
        if (t >= PROBE_HOLD) {                       /* fit uses the steps applied so far */
            float x = (float)s->probe_x, y = s->j_meas - s->probe_y0;
            s->pn += 1.0f; s->psx += x; s->psy += y; s->psxx += x * x; s->psxy += x * y;
        }
        int32_t xt = 0;
        if (t >= PROBE_HOLD && t < PROBE_HOLD + PROBE_RAMP)
            xt = (int32_t)((t - PROBE_HOLD) * PROBE_USTEPS / PROBE_RAMP);
        else if (t >= PROBE_HOLD + PROBE_RAMP)
            xt = PROBE_USTEPS - (int32_t)((t - PROBE_HOLD - PROBE_RAMP) * PROBE_USTEPS / PROBE_RAMP);
        out->steps = xt - s->probe_x;                /* raw: before the direction is applied */
        s->probe_x = xt;
        if (++t >= PROBE_HOLD + 2u * PROBE_RAMP) {
            float den = s->pn * s->psxx - s->psx * s->psx;
            float slope = den > 0.0f ? (s->pn * s->psxy - s->psx * s->psy) / den : 0.0f;
            s->probe_slope = slope;
            if (fabsf(slope) >= PROBE_MIN_SLOPE) {
                s->dir = slope > 0.0f ? 1 : -1;
                s->dir_known = true;
                s->probe_result = slope > 0.0f ? STS_MOTOR_DIR_FORWARD : STS_MOTOR_DIR_REVERSE;
            } else {                                 /* inconclusive: keep dir, retry next enable */
                s->probe_result = STS_PROBE_INCONCLUSIVE;
            }
            s->probe_t = 0;
            s->settle = SETTLE_TICKS;
            out->steps -= s->probe_x;                /* make sure we end where we started */
            s->probe_x = 0;
        } else {
            s->probe_t = (uint16_t)(t + 1u);
        }
    } else {
        out->steps *= s->dir;
    }
    if (tout.own) out->steps = tout.steps;      /* test mode drives the field (already dir-applied) */
    /* Slip handling: a slip is NOT a fault. The closed loop re-syncs to the real
     * shaft on every slip (motion.c) and keeps driving toward the goal -- this is
     * the whole point of a smart servo vs a dumb stepper, which would ram an
     * obstacle forever. So a slip only raises the overload STATUS bit briefly
     * (feedback that something was back-driven) and never, by count alone, latches
     * a fault. Hand-perturbing the shaft through several detents re-syncs and the
     * servo carries on. */
    if (mo->slips != slips_before)
        s->ovl_hold = OVL_HOLD;               /* "slipped recently" status, self-clears */
    else if (s->ovl_hold)
        s->ovl_hold--;

    /* Stall = PROGRESS WATCHDOG. The loop is actively trying (torque on, motion
     * enabled, past the settle/probe window) but the shaft has not gotten
     * SERVO_PROGRESS_J closer to the goal for SERVO_NOPROGRESS_TICKS. That is a real
     * jam, a dead/stuck encoder, or a wrong stored direction -- the loop will never
     * get there, so unload rather than strain and overheat. A transient slip resets
     * nothing adverse: as long as the shaft keeps getting closer (which it does once
     * it re-syncs), best_err keeps improving and the watchdog never fires. */
    if (mo->enabled && mo->mode == MOTION_POSITION) {
        float err_j = fabsf(mo->target - s->j_meas);
        /* "Near enough" = within a few full steps of the goal: a completed move that
         * is ringing/settling around the target is NOT a stall, even though best_err
         * (a min-tracker) stopped improving. Only count no-progress when the shaft is
         * genuinely still far from where it was told to go. */
        const float near_j = 2.0f * FULLSTEP_J;    /* ~16 counts */
        if (!s->prog_valid || err_j < s->best_err - SERVO_PROGRESS_J) {
            s->best_err = err_j;              /* made progress (or first tick): reset watchdog */
            s->prog_valid = true;
            s->noprog_ticks = 0;
        } else if (err_j > near_j) {
            /* far from target and not getting closer = jam / dead encoder / wrong dir */
            if (++s->noprog_ticks >= SERVO_NOPROGRESS_TICKS) {
                s->fault |= SERVO_FAULT_STALL;   /* torque drops next tick */
                if (!s->dir_stored)
                    s->dir_known = false;        /* wrong direction looks like this: re-probe */
                s->noprog_ticks = 0;
                s->prog_valid = false;
            }
        } else {
            s->noprog_ticks = 0;              /* at target: no stall */
        }
    } else {
        s->noprog_ticks = 0;
        s->prog_valid = false;               /* re-seed on the next move / enable */
    }
    if (s->fault & (SERVO_FAULT_STALL | SERVO_FAULT_TEST))
        out->steps = 0;

    /* Moving (reg 66): the plan finishing is not enough — the rotor still
     * rings/settles for tens of ms, and a host that polls Moving then reads
     * Present_Position would get a value a few counts short (bench 2026-11-07:
     * speed read 100–500 units/s when the plan-only flag cleared). Report
     * moving until the SHAFT has been still for MOVING_STILL_TICKS as well.
     * Velocity-only on purpose: a jammed or loaded joint that never reaches
     * the goal still clears (it is stopped), instead of reading moving forever. */
    if (fabsf(s->v_filt) < MOVING_STILL_V) {
        if (s->still_ticks < MOVING_STILL_TICKS) s->still_ticks++;
    } else {
        s->still_ticks = 0;
    }
    bool moving = motion_moving(mo) || (mo->enabled && s->still_ticks < MOVING_STILL_TICKS)
                  || s->probe_t != 0;                       /* direction probe in progress */

    if (s->geared && s->turn_seeded) {
        if (fabsf(s->v_filt) < MOVING_STILL_V && !moving) {
            if (s->nv_still < SERVO_TURN_CLEAN_TICKS) s->nv_still++;
        } else {
            s->nv_still = 0;
        }
        if ((s->armed || s->clean_pending) && s->nv_still >= SERVO_TURN_CLEAN_TICKS)
            nv_request(s, 2);
    }

    uint32_t ma = s->cfg.imax_ma * tl / 1000u;
    out->irun_cs = tmc_cs_from_ma(ma, s->cfg.rsense_mohm);
    out->enable = run && !(s->fault & (SERVO_FAULT_STALL | SERVO_FAULT_TEST));
    out->fan = out->enable;
    out->want_mscnt = tout.want_mscnt;
    out->bunch = tout.bunch;
    out->burst_k = tout.burst_k ? tout.burst_k : 1;

    uint8_t st = 0;
    uint16_t dv = (uint16_t)(in->vsys_mv / 100u);
    if (dv < vmin || dv > vmaxr) st |= SERVO_ST_VOLTAGE;
    if ((s->fault & SERVO_FAULT_ENCODER) || !s->have_pos) st |= SERVO_ST_SENSOR;
    int16_t temp = in->temp_c;
    if (in->drv_status & TMC_DS_T157)      temp = 157;
    else if (in->drv_status & TMC_DS_T150) temp = 150;
    else if (in->drv_status & TMC_DS_T143) temp = 143;
    else if (in->drv_status & TMC_DS_T120) temp = 120;
    if (temp > (int16_t)tmax || (in->drv_status & (TMC_DS_OT | TMC_DS_OTPW))) st |= SERVO_ST_TEMP;
    if (s->fault & SERVO_FAULT_DRIVER) st |= SERVO_ST_CURRENT;
    if (s->ovl_hold || (s->fault & SERVO_FAULT_STALL)) st |= SERVO_ST_OVERLOAD;
    s->status = st;

    int32_t present = wrap4096(joint_i(s) - offset - s->rev_base);
    int32_t speed = s->geared ? round_i(s->v_filt / s->gear_n) : round_i(s->v_filt);
    float   lerr = mo->enabled ? mo->last_err : 0.0f;
    uint16_t load = sts_load_from_err(lerr, FULLSTEP_J);
    int32_t load_signed = lerr > 0.0f ? -(int32_t)load : (int32_t)load;
    uint16_t cur = run ? (uint16_t)(ma * 10u / 65u) : 0;   /* x6.5 mA, commanded */

    /* ---------- 4. telemetry out (lock) ---------- */
    s->lock(s->lock_ctx);
    if (!s->f_offset)   /* offset rewritten since phase 2: core0 already published the new value */
        sts_ct_set_u16(ct, STS_REG_PRESENT_POSITION, sts_sign_mag_encode(present, 15));
    sts_ct_set_u16(ct, STS_REG_PRESENT_SPEED, sts_sign_mag_encode(speed, 15));
    sts_ct_set_u16(ct, STS_REG_PRESENT_LOAD, sts_sign_mag_encode(load_signed, 10));
    sts_ct_set_u8(ct, STS_REG_PRESENT_VOLTAGE, dv > 255 ? 255 : (uint8_t)dv);
    sts_ct_set_u8(ct, STS_REG_PRESENT_TEMP, temp < 0 ? 0 : (temp > 255 ? 255 : (uint8_t)temp));
    sts_ct_set_u8(ct, STS_REG_MOVING, moving ? 1 : 0);
    sts_ct_set_u8(ct, STS_REG_SERVO_STATUS, st);
    sts_ct_set_u16(ct, STS_REG_PRESENT_CURRENT, cur);
    sts_ct_set_u8(ct, STS_REG_PROBE_RESULT, s->probe_result);
    sts_ct_set_u8(ct, STS_REG_TURN_STATE, s->turn_state);
    if (tt_on) {
        tt_regs_out(&s->tt, ct);
        if (tout.handover) {                      /* test ended normally: hold exactly here */
            /* The shaft may have crossed a revolution boundary while the test drove it:
             * re-base the revolution (as when limp) or Goal = present would map to a goal a
             * whole turn away and the STS loop would spin back. present is unchanged (the
             * base is a multiple of 4096). */
            s->rev_base = sts_rev_base(joint_i(s), offset);
            sts_ct_set_u16(ct, STS_REG_GOAL_POSITION, sts_sign_mag_encode(present, 15));
            s->goal_dirty = false;
            s->hold_valid = s->geared; s->hold_j = s->j_meas;
        }
    }
    if (s->have_pos)
        sts_ct_set_u16(ct, STS_REG_RAW_ANGLE, (uint16_t)s->enc_prev);  /* last CRC-good frame */
    s->unlock(s->lock_ctx);
}
