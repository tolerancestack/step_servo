/* torque_test.c — see torque_test.h */
#include "torque_test.h"
#include <math.h>
#include <string.h>
#include <limits.h>

#define TWO_PI 6.2831853f
#define SETTLE_FIRST   600u     /* ALIGN: ticks of stillness before the first hold point */
#define SETTLE_STEP    400u     /* ... after each step (rotor rings; the mean is what counts) */
#define COLLECT_N      100u
#define ALIGN_PTS      5u
#define ALIGN_STEP_US  64       /* ustep per alignment step */
#define ENTER_RAMP     40u
#define EXIT_RAMP      4u       /* field returns to the rotor (delta = 0) almost at once: zero torque, no tail that keeps accelerating a free rotor */
#define HANDOVER_CPS   4915.0f  /* 0.3 rev/s in counts/s */
#define HANDOVER_WAIT  600u     /* ticks (300 ms) to let the rotor come to rest */
#define LOST_SYNC_US   300      /* SPIN: |field - rotor| beyond this = lost sync */
#define SPIN_ACCEL     5.0f     /* rev/s^2 field-speed ramp */
#define EXIT_BRAKE_K   25.0f    /* ustep per rev/s: braking torque while waiting for the rotor to stop at exit */
#define EXIT_LEAD_TICKS 0.6f    /* brake: field placed ahead by the rotor travel over this many ticks (read -> mid-tick) */
#define EXIT_BRAKE_MAX 128.0f   /* ustep */

static int32_t mod1024(int32_t x) { x %= 1024; return x < 0 ? x + 1024 : x; }
static int32_t wrap512(int32_t x) { x = mod1024(x); return x >= 512 ? x - 1024 : x; }
static int32_t i32abs(int32_t x) { return x < 0 ? -x : x; }
static int32_t th_of(int32_t y) { return (int32_t)((((int64_t)y * 25) + 4) >> 3); }   /* ustep, exact */
static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static int32_t roundf_i(float x) { return (int32_t)(x >= 0.0f ? x + 0.5f : x - 0.5f); }

void tt_init(torque_test_t *t)
{
    memset(t, 0, sizeof *t);
    t->ms_last = 0xFFFF;
    t->g = 1;
}

/* ------------------------------------------------------------ registers */
void tt_regs_in(torque_test_t *t, const sts_ctrl_table_t *ct)
{
    tt_regs_t *r = &t->r;
    const uint8_t *m = ct->mem;
    r->mode = m[STS_REG_TEST_MODE];
    r->velmode = m[STS_REG_TEST_VELMODE];
    r->win = m[STS_REG_TEST_WIN];
    r->burst = m[STS_REG_TEST_BURST];
    r->fast = m[STS_REG_TEST_FAST];
    r->align_status = m[STS_REG_ALIGN_STATUS];
    r->align_sign = m[STS_REG_ALIGN_SIGN];
    r->delta = (int16_t)sts_ct_get_u16(ct, STS_REG_TEST_DELTA);
    r->spin = (int16_t)sts_ct_get_u16(ct, STS_REG_TEST_SPIN);
    r->casc_target = (int16_t)sts_ct_get_u16(ct, STS_REG_CASC_TARGET);
    r->ks = (int16_t)sts_ct_get_u16(ct, STS_REG_TEST_KS);
    r->b = sts_ct_get_u16(ct, STS_REG_TEST_B);
    r->dmax = sts_ct_get_u16(ct, STS_REG_TEST_DMAX);
    r->align_off = sts_ct_get_u16(ct, STS_REG_ALIGN_OFF);
    r->obs_g = sts_ct_get_u16(ct, STS_REG_OBS_G);
    r->travel = sts_ct_get_u16(ct, STS_REG_TEST_TRAVEL);
    r->dur_ms = sts_ct_get_u16(ct, STS_REG_TEST_DUR);
    r->cap_thr = sts_ct_get_u16(ct, STS_REG_CAP_THR);
    r->casc_kp = sts_ct_get_u16(ct, STS_REG_CASC_KP);
    r->casc_vmax = sts_ct_get_u16(ct, STS_REG_CASC_VMAX);
    r->step_ms = sts_ct_get_u16(ct, STS_REG_TEST_STEP_MS);
    r->obs_l1 = m[STS_REG_OBS_L1];
    r->obs_l2 = m[STS_REG_OBS_L2];
    r->lp = m[STS_REG_TEST_LP];
    r->vabort = m[STS_REG_TEST_VABORT];
    r->cap_ctl = m[STS_REG_CAP_CTL];
    r->cap_decim = m[STS_REG_CAP_DECIM];
    r->id_amp = m[STS_REG_ID_AMP];
    r->id_f0 = m[STS_REG_ID_F0];
    r->id_f1 = m[STS_REG_ID_F1];
    r->id_decim = m[STS_REG_ID_DECIM];
    r->id_win = m[STS_REG_ID_WIN];
}

void tt_regs_out(torque_test_t *t, sts_ctrl_table_t *ct)
{
    ct->mem[STS_REG_TEST_STATE] = t->state;
    ct->mem[STS_REG_TEST_FAULT] = t->fault_code;
    if (t->clear_mode) {
        ct->mem[STS_REG_TEST_MODE] = 0;
        t->clear_mode = false;
    }
    sts_ct_set_u16(ct, STS_REG_TEST_MSCNT, t->ms_last);
    sts_ct_set_u16(ct, STS_REG_TEST_MSERR, t->ms_err);
    if (t->align_w) {
        ct->mem[STS_REG_ALIGN_STATUS] = t->align_status_w;
        ct->mem[STS_REG_ALIGN_SIGN] = t->align_sign_w;
        sts_ct_set_u16(ct, STS_REG_ALIGN_OFF, t->align_off_w);
        t->align_w = false;
    }
    ct->mem[STS_REG_CAP_STATE] = t->cap_state;
    sts_ct_set_u16(ct, STS_REG_CAP_COUNT, t->cap_count);
    sts_ct_set_u16(ct, STS_REG_CAP_TRIG, t->cap_pre);
}

void tt_fill_window(const torque_test_t *t, sts_ctrl_table_t *ct, uint16_t idx)
{
    uint8_t *w = &ct->mem[STS_REG_CAP_WIN];
    memset(w, 0, STS_CAP_WIN_BYTES);
    if (t->cap_state != TT_CAP_DONE) return;     /* never expose a buffer still being written */
    for (uint32_t j = 0; j < STS_CAP_WIN_BYTES / TT_REC_BYTES; j++) {
        uint32_t i = (uint32_t)idx + j;
        if (i >= t->cap_count) break;
        const tt_rec_t *rec = &t->cap[(t->cap_start + i) % TT_CAP_N];
        uint8_t *p = w + j * TT_REC_BYTES;
        p[0] = (uint8_t)rec->t_us;  p[1] = (uint8_t)(rec->t_us >> 8);
        p[2] = (uint8_t)(rec->t_us >> 16); p[3] = (uint8_t)(rec->t_us >> 24);
        p[4] = (uint8_t)rec->enc;   p[5] = (uint8_t)(rec->enc >> 8);
        p[6] = (uint8_t)rec->delta; p[7] = (uint8_t)((uint16_t)rec->delta >> 8);
        p[8] = (uint8_t)rec->omega; p[9] = (uint8_t)((uint16_t)rec->omega >> 8);
        p[10] = (uint8_t)rec->flags; p[11] = (uint8_t)(rec->flags >> 8);
    }
}

/* ------------------------------------------------------------ helpers */
static void cap_finish(torque_test_t *t)
{
    if (t->cap_state == TT_CAP_TRIG) {
        t->cap_count = (uint16_t)(t->cap_pre + t->cap_post);
        t->cap_state = TT_CAP_DONE;
    } else if (t->cap_state == TT_CAP_ARMED) {
        t->cap_state = TT_CAP_IDLE;
    }
}

static void apply_n(torque_test_t *t, const tt_in_t *in, tt_out_t *out, int32_t n)
{
    if (n > in->max_steps) n = in->max_steps;
    if (n < -in->max_steps) n = -in->max_steps;
    t->phi += n;
    t->disp += n;
    t->ms_exp = mod1024(t->ms_exp + t->g * n);
    out->steps = in->dir * n;
    t->steps_since_req += (uint32_t)i32abs(n);
    t->quiet_ticks = (n == 0) ? t->quiet_ticks + 1u : 0u;
}

static void ms_request(torque_test_t *t, const tt_in_t *in)
{
    t->ms_waiting = true;
    t->ms_req_us = in->now_us;
    t->ms_seq_req = in->mscnt_seq;
}

static bool ms_response(torque_test_t *t, const tt_in_t *in)
{
    if (!t->ms_waiting) return false;
    if (in->mscnt_seq != t->ms_seq_req) {
        t->ms_seq_req = in->mscnt_seq;
        /* accept only a valid read that STARTED after the request (a stale read in
         * flight when we asked would carry an older field position) */
        if (in->mscnt_ok && (int32_t)(in->mscnt_t_us - t->ms_req_us) >= 0) {
            t->ms_waiting = false;
            t->ms_last = in->mscnt;
            return true;
        }
    }
    return false;
}

static void refuse(torque_test_t *t, uint8_t code)
{
    t->fault_code = code;
    t->clear_mode = true;
}

static void abort_limp(torque_test_t *t, tt_out_t *out, uint8_t code)
{
    t->state = TT_IDLE;
    t->fault_code = code;
    t->clear_mode = true;
    t->ms_waiting = false;
    t->chk_active = false;
    out->drop_torque = true;
    out->own = false;
    out->steps = 0;
    out->want_mscnt = false;
    out->bunch = false;
    out->burst_k = 1;
    cap_finish(t);
}

static void begin_exit(torque_test_t *t, const tt_in_t *in, uint8_t code)
{
    t->fault_code = code;
    t->exit_code = code;
    t->state = TT_EXIT;
    t->t = 0;
    t->sub = 0;
    t->ms_waiting = false;
    t->chk_active = false;
    t->exit_d0 = t->phi_valid ? (t->phi - th_of(in->y)) : 0;
    cap_finish(t);
}

/* ------------------------------------------------------------ velocity estimation */
static void vel_update(torque_test_t *t, const tt_in_t *in)
{
    const tt_regs_t *r = &t->r;
    float dt = in->dt;
    uint32_t W = r->win < 1 ? 1u : (r->win > 16 ? 16u : r->win);
    if (W * (uint32_t)in->n > TT_RING - 8u) W = (TT_RING - 8u) / (uint32_t)in->n;
    if (W < 1u) W = 1u;
    t->yh[t->hi & 31u] = in->y;
    t->hi++;
    t->hn++;
    if (t->hn > 4u)
        t->w_diff4 = (float)(in->y - t->yh[(t->hi - 1u - 4u) & 31u]) / (4.0f * dt);
    else
        t->w_diff4 = 0.0f;
    /* sample ring for the regression (always filled; cheap) */
    for (uint32_t k = 0; k < in->n; k++) {
        t->sx[t->sn_head] = (int32_t)in->bt[k] - t->x_base_us;
        t->sy[t->sn_head] = in->by[k];
        t->sn_head = (uint16_t)((t->sn_head + 1u) & (TT_RING - 1u));
    }
    t->tick_cnt[t->hn & 15u] = in->n;
    float w = 0.0f;
    if (r->velmode == 1) {
        uint32_t m = 0;
        for (uint32_t i = 0; i < W && i < t->hn; i++) m += t->tick_cnt[(t->hn - i) & 15u];
        if (m >= 2u) {
            uint32_t first = (t->sn_head - m) & (TT_RING - 1u);
            int64_t sx = 0, sy = 0, sxx = 0, sxy = 0;
            int32_t x0 = t->sx[first], y0 = t->sy[first];
            for (uint32_t i = 0; i < m; i++) {
                uint32_t idx = (first + i) & (TT_RING - 1u);
                int64_t x = t->sx[idx] - x0, y = t->sy[idx] - y0;
                sx += x; sy += y; sxx += x * x; sxy += x * y;
            }
            int64_t den = (int64_t)m * sxx - sx * sx;
            if (den > 0) w = (float)((double)((int64_t)m * sxy - sx * sy) / (double)den * 1.0e6);
        }
    } else if (r->velmode == 2) {
        float ym = 0.0f;
        for (uint32_t k = 0; k < in->n; k++) ym += (float)(in->by[k] - t->y0);
        ym /= (float)in->n;
        float a = (float)r->obs_g * 0.25f * 16384.0f * sinf(TWO_PI * t->last_di / 1024.0f);
        t->th_h += t->w_h * dt + 0.5f * a * dt * dt;
        t->w_h += a * dt;
        float e = ym - t->th_h;
        t->th_h += ((float)r->obs_l1 / 255.0f) * e;
        t->w_h += ((float)r->obs_l2 * 10.0f) * e;
        w = t->w_h;
    } else {
        if (t->hn > W)
            w = (float)(in->y - t->yh[(t->hi - 1u - W) & 31u]) / ((float)W * dt);
    }
    if (r->lp > 0) {
        float a = (float)r->lp / 255.0f;
        t->om_lp += a * (w - t->om_lp);
        w = t->om_lp;
    } else {
        t->om_lp = w;
    }
    t->omega = w;
}

/* ------------------------------------------------------------ capture */
static void cap_tick(torque_test_t *t, const tt_in_t *in, int32_t di)
{
    const tt_regs_t *r = &t->r;
    if (r->cap_ctl == 0) {
        t->cap_state = TT_CAP_IDLE;
    } else if ((r->cap_ctl == 1 || r->cap_ctl == 2 || r->cap_ctl == 3) && t->cap_state == TT_CAP_IDLE) {
        t->cap_state = TT_CAP_ARMED;
        t->cap_kind = r->cap_ctl == 3 ? 3 : 1;
        t->cap_wr = 0;
        t->cap_since = 0;
        t->cap_post = 0;
        t->cap_pre = 0;
        t->cap_count = 0;
    }
    bool stepped = !t->first_run && i32abs(di - t->prev_di) >= 8;
    bool trig_tick = false;
    if (t->cap_state == TT_CAP_ARMED) {
        float wr = t->omega / 16384.0f;
        if (r->cap_ctl == 2) trig_tick = true;
        else if (t->cap_kind == 1 && stepped) trig_tick = true;
        else if (t->cap_kind == 3 && fabsf(wr) * 1000.0f >= (float)r->cap_thr) trig_tick = true;
        if (trig_tick) {
            t->cap_state = TT_CAP_TRIG;
            t->cap_pre = (uint16_t)(t->cap_since < TT_CAP_PRE ? t->cap_since : TT_CAP_PRE);
            t->cap_start = (uint16_t)((t->cap_wr + TT_CAP_N - t->cap_pre) % TT_CAP_N);
            t->cap_post = 0;
        }
    }
    if (t->cap_state != TT_CAP_ARMED && t->cap_state != TT_CAP_TRIG) return;
    float wr = t->omega / 16384.0f;
    int32_t om = (int32_t)(wr * 1000.0f);
    if (om > 32767) om = 32767;
    if (om < -32767) om = -32767;
    if (t->mode == 6 && r->id_decim > 1) {
        uint8_t dc = r->id_decim > 16 ? 16 : r->id_decim;
        if ((t->cap_phase++ % dc) != 0) return;
    }
    for (uint32_t k = (r->cap_decim && in->n > 1) ? in->n - 1u : 0u; k < in->n; k++) {
        tt_rec_t *rec = &t->cap[t->cap_wr];
        rec->t_us = in->bt[k];
        rec->enc = in->braw[k];
        rec->delta = (int16_t)t->prev_di;        /* the delta in force while this sample was taken
                                                     (burst samples precede this tick's command) */
        rec->omega = (int16_t)om;
        rec->flags = (uint16_t)(t->ms_exp & 1023) | (stepped ? 0x4000u : 0u)
                   | ((trig_tick && k + 1u == in->n) ? 0x8000u : 0u);   /* last sample before the command */
        t->cap_wr = (uint16_t)((t->cap_wr + 1u) % TT_CAP_N);
        if (t->cap_state == TT_CAP_ARMED) t->cap_since++;
        else t->cap_post++;
    }
    if (t->cap_state == TT_CAP_TRIG && t->cap_pre + t->cap_post >= TT_CAP_N) {
        t->cap_count = (uint16_t)(t->cap_pre + t->cap_post > TT_CAP_N ? TT_CAP_N : t->cap_pre + t->cap_post);
        t->cap_state = TT_CAP_DONE;
    }
}

/* ------------------------------------------------------------ periodic MSCNT check */
static bool mscnt_check(torque_test_t *t, const tt_in_t *in, tt_out_t *out, int32_t n)
{
    if (t->chk_active) {
        out->want_mscnt = true;
        if (n != 0 || t->steps_since_req != 0) { t->chk_active = false; t->ms_waiting = false; return true; }
        if (ms_response(t, in)) {
            int32_t err = i32abs(wrap512((int32_t)t->ms_last - t->chk_exp));
            if (err > (int32_t)t->ms_err) t->ms_err = (uint16_t)err;
            t->chk_active = false;
            if (err > 8) return false;           /* field lost: STEP count and driver disagree */
        } else if (t->run_ticks - t->chk_last_t > 400u) {
            t->chk_active = false;               /* no answer: skip this check */
            t->ms_waiting = false;
        }
    } else if (t->quiet_ticks >= 8u && t->run_ticks - t->chk_last_t >= 100u) {
        t->chk_active = true;
        t->chk_last_t = t->run_ticks;
        t->chk_exp = t->ms_exp;
        t->steps_since_req = 0;
        ms_request(t, in);
        out->want_mscnt = true;
    }
    return true;
}

/* ------------------------------------------------------------ ALIGN */
static void align_fail(torque_test_t *t, const tt_in_t *in, uint8_t code)
{
    t->align_status_w = 3;
    t->align_sign_w = t->r.align_sign;
    t->align_off_w = t->r.align_off;
    t->align_w = true;
    begin_exit(t, in, code);
}

static void align_finish(torque_test_t *t, const tt_in_t *in)
{
    float sx = 0.0f, sy = 0.0f, o[ALIGN_PTS];
    for (uint32_t p = 0; p < ALIGN_PTS; p++) {
        float th = t->a_y[p] * 3.125f;
        o[p] = (float)t->a_m[p] - (float)t->g * th;
        sx += cosf(TWO_PI * o[p] / 1024.0f);
        sy += sinf(TWO_PI * o[p] / 1024.0f);
    }
    float mean = atan2f(sy, sx) * 1024.0f / TWO_PI;
    int32_t off = mod1024(roundf_i(mean));
    float spread = 0.0f;
    for (uint32_t p = 0; p < ALIGN_PTS; p++) {
        float d = fabsf((float)wrap512(roundf_i(o[p] - (float)off)));
        if (d > spread) spread = d;
    }
    t->off = (uint16_t)off;
    t->ms_err = (uint16_t)spread;                /* alignment quality: worst hold-point deviation */
    t->align_status_w = 2;
    t->align_sign_w = t->g > 0 ? 1 : 2;
    t->align_off_w = (uint16_t)off;
    t->align_w = true;
    begin_exit(t, in, TT_F_ALIGN_DONE);
}

static void align_step(torque_test_t *t, const tt_in_t *in, tt_out_t *out)
{
    int32_t n = 0;
    switch (t->sub) {
    case 0:                                      /* settle */
        if (++t->t >= (t->a_pt == 0 ? SETTLE_FIRST : SETTLE_STEP)) {
            t->sub = 1; t->t = 0; t->a_sum = 0; t->a_n = 0; t->a_min = INT_MAX; t->a_max = INT_MIN;
        }
        break;
    case 1:                                      /* collect the hold-point mean */
        t->a_sum += in->y; t->a_n++;
        if (in->y < t->a_min) t->a_min = in->y;
        if (in->y > t->a_max) t->a_max = in->y;
        if (t->a_n >= COLLECT_N) {
            t->a_y[t->a_pt] = (float)((double)t->a_sum / (double)t->a_n);
            int32_t spread = t->a_max - t->a_min;
            if (spread > (t->a_pt == 0 ? 14 : 60)) { align_fail(t, in, TT_F_ALIGN_NOISY); return; }
            t->sub = 2; t->t = 0;
            ms_request(t, in);
        }
        break;
    case 2:                                      /* wait for MSCNT at this hold point */
        out->want_mscnt = true;
        if (ms_response(t, in)) {
            uint32_t p = t->a_pt;
            t->a_m[p] = (int32_t)in->mscnt;
            if (p >= 1 && p <= 3) {
                int32_t d = wrap512(t->a_m[p] - t->a_m[p - 1]);
                if (i32abs(d) < 60 || i32abs(d) > 68) { align_fail(t, in, TT_F_ALIGN_STEP); return; }
                if (p == 1) t->g = d > 0 ? 1 : -1;
                else if ((d > 0 ? 1 : -1) != t->g) { align_fail(t, in, TT_F_ALIGN_STEP); return; }
                float dy = t->a_y[p] - t->a_y[p - 1];
                if (dy < 6.0f || dy > 40.0f) { align_fail(t, in, TT_F_ALIGN_DIR); return; }
            } else if (p == 4) {
                if (i32abs(wrap512(t->a_m[4] - t->a_m[0])) > 3 || fabsf(t->a_y[4] - t->a_y[0]) > 10.0f) {
                    align_fail(t, in, TT_F_ALIGN_RETURN); return;
                }
                align_finish(t, in);
                return;
            }
            t->sub = (p < 3) ? 3 : 4;
            t->t = 0;
        } else if (++t->t > 400u) {
            align_fail(t, in, TT_F_MSCNT_TIMEOUT);
        }
        break;
    case 3:                                      /* +64 ustep in 4 ticks */
        n = ALIGN_STEP_US / 4;
        apply_n(t, in, out, n);
        if (++t->t >= 4u) { t->a_pt++; t->sub = 0; t->t = 0; }
        break;
    case 4:                                      /* -192 ustep back in 12 ticks */
        n = -(3 * ALIGN_STEP_US) / 12;
        apply_n(t, in, out, n);
        if (++t->t >= 12u) { t->a_pt = 4; t->sub = 0; t->t = 0; }
        break;
    default: break;
    }
}

/* ------------------------------------------------------------ ENTER (sync to MSCNT, ramp delta to 0) */
static void enter_step(torque_test_t *t, const tt_in_t *in, tt_out_t *out)
{
    if (t->sub == 0) {
        out->steps = 0;
        if (++t->t >= 12u) { t->sub = 1; t->t = 0; ms_request(t, in); }
    } else if (t->sub == 1) {
        out->want_mscnt = true;
        if (ms_response(t, in)) {
            t->g = t->r.align_sign == 2 ? -1 : 1;
            t->off = (uint16_t)(t->r.align_off & 1023u);
            int32_t th = th_of(in->y);
            int32_t want = mod1024(t->g * ((int32_t)in->mscnt - (int32_t)t->off));   /* Phi mod 1024 */
            int32_t r0 = wrap512(want - th);
            t->phi = th + r0;
            t->phi_f = (float)t->phi;
            t->phi_valid = true;
            t->ms_exp = (int32_t)in->mscnt;
            t->enter_d0 = r0;
            t->disp = 0;
            t->sub = 2; t->t = 0;
            t->quiet_ticks = 0;
        } else if (++t->t > 400u) {
            t->state = TT_IDLE;                  /* nothing was moved: benign */
            refuse(t, TT_F_MSCNT_TIMEOUT);
            out->want_mscnt = false;
        }
    } else {
        float d = (float)t->enter_d0 * (1.0f - (float)t->t / (float)ENTER_RAMP);
        int32_t target = th_of(in->y) + roundf_i(d);
        apply_n(t, in, out, target - t->phi);
        if (++t->t >= ENTER_RAMP) {
            t->state = TT_RUN;
            t->t = 0;
            t->run_ticks = 0;
            t->first_run = true;
            t->y0 = in->y;
            t->phi_hold = t->phi;
            t->cap_phase = 0;
            t->spin_cur = 0.0f;
            t->phi_f = (float)t->phi;
            t->th_h = 0.0f; t->w_h = 0.0f;
            t->last_di = 0.0f;
            t->prev_di = 0;
            t->chk_last_t = 0;
        }
    }
}

/* ------------------------------------------------------------ RUN */
static void run_step(torque_test_t *t, const tt_in_t *in, tt_out_t *out)
{
    const tt_regs_t *r = &t->r;
    float dt = in->dt;
    int32_t th = th_of(in->y);
    float dcmd = 0.0f;
    int32_t dmax = r->dmax > TT_HARD_DMAX ? TT_HARD_DMAX : (int32_t)r->dmax;
    int32_t target = 0;
    int32_t di = 0;
    switch (t->mode) {
    case 3: {
        float wr = t->omega / 16384.0f;
        dcmd = (float)r->delta - ((float)r->b * 0.25f) * wr;
        if (r->ks != 0) dcmd -= (float)r->ks * (float)(in->y - t->y0) / 100.0f;
    } break;
    case 5: {
        float e = (float)(t->y0 + r->casc_target - in->y);
        float vref = clampf((float)r->casc_kp * 0.01f * e, -(float)r->casc_vmax, (float)r->casc_vmax);
        dcmd = ((float)r->b * 0.25f) * (vref - t->omega) / 16384.0f;
    } break;
    case 4: {
        float want = (float)r->spin * 0.01f;
        float dv = SPIN_ACCEL * dt;
        if (t->spin_cur < want - dv) t->spin_cur += dv;
        else if (t->spin_cur > want + dv) t->spin_cur -= dv;
        else t->spin_cur = want;
        t->phi_f += t->spin_cur * 51200.0f * dt;
    } break;
    case 6: {                                    /* IDENT: absolute field target = hold + chirp */
        float tsec = (float)t->run_ticks * dt;
        float amp = (float)(r->id_amp < 1 ? 1 : (r->id_amp > 48 ? 48 : r->id_amp));
        float phase = TWO_PI * t->id_f0_hz * t->id_T_s / t->id_ln_k * (expf(t->id_ln_k * tsec / t->id_T_s) - 1.0f);
        float env = 1.0f;
        if (tsec < t->id_taper_s) env = 0.5f * (1.0f - cosf(3.14159265f * tsec / t->id_taper_s));
        else if (tsec > t->id_T_s - t->id_taper_s) {
            float u = (t->id_T_s - tsec) / t->id_taper_s;
            env = u <= 0.0f ? 0.0f : 0.5f * (1.0f - cosf(3.14159265f * u));
        }
        di = roundf_i(amp * env * sinf(phase));
        target = t->phi_hold + di;
        if (i32abs(target - th) > 128) { begin_exit(t, in, TT_F_LOST_SYNC); return; }
    } break;
    default:                                     /* 2 */
        dcmd = (float)r->delta;
        if (r->step_ms != 0 && (float)t->run_ticks * dt * 1000.0f < (float)r->step_ms) dcmd = 0.0f;
        break;
    }
    if (t->mode == 6) {
        /* target/di already set by the chirp case */
    } else if (t->mode == 4) {
        target = roundf_i(t->phi_f);
        di = target - th;
        if (i32abs(di) > LOST_SYNC_US) { begin_exit(t, in, TT_F_LOST_SYNC); return; }
    } else {
        dcmd = clampf(dcmd, -(float)dmax, (float)dmax);
        di = roundf_i(dcmd);
        target = th + di;
    }
    if (t->first_run) t->prev_di = di;
    int32_t n = target - t->phi;
    if (n > in->max_steps) n = in->max_steps;
    if (n < -in->max_steps) n = -in->max_steps;
    apply_n(t, in, out, n);
    if (t->mode == 4) t->phi_f = (float)t->phi + (t->phi_f - (float)target);   /* carry the clamp remainder */
    t->last_di = (float)di;
    cap_tick(t, in, di);
    t->prev_di = di;
    t->first_run = false;
    t->run_ticks++;
    if (!mscnt_check(t, in, out, n)) { abort_limp(t, out, TT_F_MSCNT_DRIFT); return; }
}

/* ------------------------------------------------------------ EXIT */
static void exit_step(torque_test_t *t, const tt_in_t *in, tt_out_t *out)
{
    out->steps = 0;
    if (!t->phi_valid) {                         /* ALIGN origin: undo any displacement */
        if (t->disp != 0) {
            int32_t n = -t->disp;
            if (n > 16) n = 16;
            if (n < -16) n = -16;
            apply_n(t, in, out, n);
            t->t = 0;
            return;
        }
        if (t->t++ < 150u) return;
    } else {
        if (t->mode == 4 && t->spin_cur != 0.0f) {   /* spin down first */
            float dv = SPIN_ACCEL * in->dt;
            if (t->spin_cur > dv) t->spin_cur -= dv;
            else if (t->spin_cur < -dv) t->spin_cur += dv;
            else t->spin_cur = 0.0f;
            t->phi_f += t->spin_cur * 51200.0f * in->dt;
            int32_t th = th_of(in->y);
            int32_t target = roundf_i(t->phi_f);
            if (i32abs(target - th) > LOST_SYNC_US) target = th + (target > th ? LOST_SYNC_US : -LOST_SYNC_US);
            apply_n(t, in, out, target - t->phi);
            t->exit_d0 = t->phi - th;
            t->t = 0;
            return;
        }
        /* field back onto the rotor (zero torque) over EXIT_RAMP ticks; if the rotor is
         * still turning fast after that, brake it with a damping torque (a bare rotor left
         * spinning after a torque pulse would otherwise end in a HANDOVER_SPEED limp).
         * ONE apply_n per tick: phi bookkeeping must match the steps actually emitted. */
        int32_t th = th_of(in->y);
        bool slow = fabsf(t->w_diff4) <= HANDOVER_CPS;
        if (t->t >= EXIT_RAMP && slow)
            goto handover;
        float d;
        if (t->t < EXIT_RAMP) {
            d = (float)t->exit_d0 * (1.0f - (float)t->t / (float)EXIT_RAMP);
        } else {
            if (t->t > EXIT_RAMP + HANDOVER_WAIT) { abort_limp(t, out, TT_F_HANDOVER_SPEED); return; }
            float wr = t->w_diff4 / 16384.0f;
            float lead = wr * 51200.0f * EXIT_LEAD_TICKS * in->dt;   /* rotor travel between the encoder read and mid-tick */
            d = lead + clampf(-EXIT_BRAKE_K * wr, -EXIT_BRAKE_MAX, EXIT_BRAKE_MAX);
        }
        apply_n(t, in, out, th + roundf_i(d) - t->phi);
        t->t++;
        return;
    }
handover:
    /* normal end: hand back to the STS loop (it re-anchors on the rotor). This tick
     * still owns the output with zero steps so the loop's stale goal is not acted on. */
    t->state = TT_IDLE;
    t->clear_mode = true;
    t->fault_code = t->exit_code;
    t->ms_waiting = false;
    t->chk_active = false;
    out->handover = true;
    out->steps = 0;
    out->want_mscnt = false;
    out->bunch = false;
    out->burst_k = 1;
}

/* ------------------------------------------------------------ tick */
void tt_tick(torque_test_t *t, const tt_in_t *in, tt_out_t *out)
{
    memset(out, 0, sizeof *out);
    out->burst_k = 1;
    const tt_regs_t *r = &t->r;

    if (t->state == TT_IDLE) {
        if (r->mode == 0) return;
        if (!TT_AVAILABLE || r->mode > 6)                          { refuse(t, TT_F_BAD_MODE); return; }
        if (!in->ready || !in->run || !in->enc_ok)                 { refuse(t, TT_F_REFUSED); return; }
        if (fabsf(in->v_filt_j) > 200.0f)                          { refuse(t, TT_F_REFUSED); return; }
        if (r->mode >= 2 && !((r->align_status == 2 || r->align_status == 4)
                              && (r->align_sign == 1 || r->align_sign == 2)))
                                                                   { refuse(t, TT_F_NOT_ALIGNED); return; }
        if (r->mode == 6 && (r->id_f0 == 0 || (float)r->id_f1 <= (float)r->id_f0 / 10.0f || r->id_f1 > 200))
                                                                   { refuse(t, TT_F_BAD_MODE); return; }
        /* accepted */
        t->mode = r->mode;
        if (r->mode == 6) {
            uint32_t d = r->dur_ms < 1000u ? 1000u : (r->dur_ms > 12000u ? 12000u : r->dur_ms);
            t->id_dur_ms = d;
            t->id_T_s = (float)d * 0.001f;
            t->id_f0_hz = (float)r->id_f0 * 0.1f;
            t->id_ln_k = logf((float)r->id_f1 / t->id_f0_hz);
            t->id_taper_s = 0.2f * t->id_T_s < 0.25f ? 0.2f * t->id_T_s : 0.25f;
        }
        t->state = (r->mode == 1) ? TT_ALIGN : TT_ENTER;
        t->sub = 0; t->t = 0; t->run_ticks = 0;
        t->fault_code = TT_F_NONE;
        t->exit_code = TT_F_DONE;
        t->phi_valid = false; t->phi = 0; t->disp = 0;
        t->y0 = in->y;
        t->ms_err = 0; t->ms_last = 0xFFFF;
        t->ms_waiting = false; t->chk_active = false;
        t->quiet_ticks = 0; t->steps_since_req = 0;
        t->hi = 0; t->hn = 0; t->sn_head = 0;
        memset(t->tick_cnt, 0, sizeof t->tick_cnt);
        t->x_base_us = (int32_t)in->now_us;
        t->th_h = 0.0f; t->w_h = 0.0f; t->om_lp = 0.0f; t->omega = 0.0f; t->w_diff4 = 0.0f;
        t->spin_cur = 0.0f;
        t->cap_state = TT_CAP_IDLE; t->cap_count = 0; t->cap_pre = 0;
        t->a_pt = 0;
        t->g = 1;
    }

    /* ---- common supervision ---- */
    out->own = true;
    out->bunch = r->fast != 0;
    out->burst_k = (uint8_t)(r->burst < 1 ? 1 : (r->burst > TT_MAX_BURST ? TT_MAX_BURST : r->burst));
    if (!in->run) {                              /* torque dropped / driver / power lost: already limp */
        t->state = TT_IDLE;
        t->fault_code = TT_F_RUN_LOST;
        t->clear_mode = true;
        t->ms_waiting = false; t->chk_active = false;
        out->own = false; out->steps = 0; out->bunch = false; out->burst_k = 1;
        cap_finish(t);
        return;
    }
    if (in->enc_ok) vel_update(t, in);
    else { out->steps = 0; return; }             /* hold the field; the servo's encoder fault will limp us */

    if (fabsf(t->w_diff4) > (float)r->vabort * 16384.0f) { abort_limp(t, out, TT_F_OVERSPEED); return; }

    if (t->state != TT_EXIT) {
        if (r->mode == 0) {
            begin_exit(t, in, TT_F_HOST_EXIT);
        } else if (t->state == TT_RUN && r->mode != t->mode) {
            begin_exit(t, in, TT_F_BAD_MODE);
        } else if (t->state == TT_RUN && t->mode == 6) {
            if (i32abs(in->y - t->y0) > (int32_t)(r->id_win)) { abort_limp(t, out, TT_F_RUNAWAY); return; }
        } else if (t->state != TT_ALIGN && (t->mode == 2 || t->mode == 3 || t->mode == 5)) {
            if (i32abs(in->y - t->y0) > (int32_t)r->travel) { abort_limp(t, out, TT_F_RUNAWAY); return; }
        }
        if (t->state == TT_RUN) {
            uint32_t dur_ms = t->mode == 6 ? t->id_dur_ms : r->dur_ms;
            if ((t->mode == 2 || t->mode == 4) && (dur_ms == 0 || dur_ms > 5000u)) dur_ms = dur_ms == 0 ? 300u : 5000u;
            if (dur_ms != 0 && (float)t->run_ticks * in->dt * 1000.0f >= (float)dur_ms)
                begin_exit(t, in, TT_F_DONE);
        }
    }

    switch (t->state) {
    case TT_ALIGN: align_step(t, in, out); break;
    case TT_ENTER: enter_step(t, in, out); break;
    case TT_RUN:   run_step(t, in, out);   break;
    case TT_EXIT:  exit_step(t, in, out);  break;
    default: break;
    }
}
