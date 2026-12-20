/* stream_sim.h — streamed Goal_Position through the whole servo core on a simulated arm,
 * with the host timing measured on the bench (2026-11-22): goal period ~25 ms, sd 6 ms,
 * stalls of 100-182 ms a couple of times per 20 s. Used by test_servo.c (checks) and
 * stream_eval.c (parameter sweeps for STREAM_PLAYOUT.md).
 *
 * Two kinds of host, because the board cannot tell them apart:
 *   time_based  (scara/teleop_bare.py): the path is sampled at the moment a goal is sent,
 *               so values follow the real, jittery send times. A stall skips path time ahead.
 *   index_based (a fixed-rate policy loop, LeRobot): goal k is path(k x period) however late
 *               it is sent; a stall delays one goal and the next ones come back-to-back.
 */
#ifndef STREAM_SIM_H
#define STREAM_SIM_H
#include "../core/servo.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

typedef struct {
    uint8_t mode;            /* reg 73 */
    float   rate_hz;         /* nominal goal rate */
    bool    jitter;          /* gap sd + stalls (false = steady timing) */
    float   sd_ms;           /* gap/offset sd when jitter */
    bool    stalls;          /* inject the two stalls when jitter */
    bool    time_based;      /* see header comment */
    float   amp, period_s;   /* path: c + amp (1 - cos(2 pi t / period)) / 2 ... starts at rest */
    float   dur_s;           /* stream length */
    int     plant;           /* 0 = direct-drive arm (bench), 1 = stiff (geared) */
    bool     stamps;         /* host writes Stream_Stamp (reg 236) before each goal */
    uint32_t seed;
    const servo_cfg_t *cfg;  /* playout tuning (NULL = defaults) */
} ss_in_t;

typedef struct {
    float tgt_delay_ms, shaft_delay_ms;
    float tgt_vrip, ref_vrip, shaft_vrip;      /* RMS speed error vs the delayed ideal path, counts/s */
    float tgt_arip, shaft_arip, shaft_jrip;    /* RMS accel (counts/s^2) and jerk (counts/s^3) error */
    float shaft_resid;                         /* RMS position error after removing the delay, counts */
    float stall_over, stall_err, stall_vmax;   /* after a stall: speed above ideal, worst position error, peak speed */
    float tgt_vpeak, shaft_vpeak;              /* max |speed| over the whole stream (feed-forward / shaft), counts/s */
    float overshoot;                           /* past the last goal once the stream ends */
    float end_err;                             /* |shaft - last goal| 2 s after the stream ends */
    uint32_t slips; uint8_t fault;
    int   n_goals, n_stalls;
} ss_out_t;

#define SS_C0 3000.0f
static float ss_path(const ss_in_t *in, float t)
{
    if (t < 0.0f) t = 0.0f;
    return SS_C0 + in->amp * (1.0f - cosf(6.2831853f * t / in->period_s)) * 0.5f;
}
static float ss_pathv(const ss_in_t *in, float t)
{
    float w = 6.2831853f / in->period_s;
    return in->amp * 0.5f * w * sinf(w * t);
}
static float ss_patha(const ss_in_t *in, float t)
{
    float w = 6.2831853f / in->period_s;
    return in->amp * 0.5f * w * w * cosf(w * t);
}
static uint32_t ss_lcg(uint32_t *s) { *s = *s * 1664525u + 1013904223u; return *s; }
static float ss_unif(uint32_t *s) { return ((float)(ss_lcg(s) >> 8) + 0.5f) / 16777216.0f; }
static float ss_gauss(uint32_t *s)
{
    float u1 = ss_unif(s), u2 = ss_unif(s);
    return sqrtf(-2.0f * logf(u1)) * cosf(6.2831853f * u2);
}
typedef struct { float th, w, f; bool en; float A, beta, snap; } ss_plant_t;
static void ss_plant_apply(ss_plant_t *a, const servo_out_t *o, float dt)
{
    const float cyc = 4096.0f / 1600.0f * 32.0f;
    if (o->enable && !a->en) a->f = a->th + a->snap;
    a->en = o->enable;
    if (a->en) a->f += (float)o->steps * SERVO_J_PER_USTEP;
    const int sub = 20;
    float h = dt / (float)sub;
    for (int i = 0; i < sub; i++) {
        float acc = a->en ? a->A * sinf(6.2831853f * (a->f - a->th) / cyc) - a->beta * a->w : -0.2f * a->w;
        a->w += acc * h;
        a->th += a->w * h;
    }
}
static void ss_plant_in(const ss_plant_t *a, servo_in_t *in)
{
    int32_t ci = (int32_t)floorf(a->th * 4.0f + 0.5f) % 16384;
    if (ci < 0) ci += 16384;
    in->enc_ok = true; in->enc_angle = (uint16_t)ci;
    in->vsys_mv = 12000; in->temp_c = 30; in->drv_ready = true; in->drv_status = 0;
}
static void ss_w(servo_t *s, uint8_t addr, uint16_t v, int len)
{
    uint8_t b[2] = { (uint8_t)v, (uint8_t)(v >> 8) };
    (void)sts_ct_write(&s->ct, addr, b, (uint8_t)len);
}
/* best integer-tick lag (0..maxlag) of series y (position) against the ideal path */
static int ss_bestlag(const ss_in_t *in, const float *y, int i0, int i1, const uint8_t *skip, int maxlag, float dt, float *rms)
{
    int best = 0; double bs = 1e30;
    for (int lag = 0; lag <= maxlag; lag += 2) {
        double se = 0; int n = 0;
        for (int i = i0; i < i1; i++) {
            if (skip[i]) continue;
            float e = y[i] - ss_path(in, (float)(i - lag) * dt);
            se += (double)e * e; n++;
        }
        double r = n ? se / n : 1e30;
        if (r < bs) { bs = r; best = lag; }
    }
    *rms = (float)sqrt(bs);
    return best;
}
static float ss_vrip(const ss_in_t *in, const float *v, int i0, int i1, const uint8_t *skip, int lag, float dt)
{
    double se = 0; int n = 0;
    for (int i = i0; i < i1; i++) {
        if (skip[i]) continue;
        float e = v[i] - ss_pathv(in, (float)(i - lag) * dt);
        se += (double)e * e; n++;
    }
    return n ? (float)sqrt(se / n) : 0.0f;
}
/* accel / jerk error from a speed series, differenced over 10 ms (20 ticks) */
static void ss_arip(const ss_in_t *in, const float *v, int i0, int i1, const uint8_t *skip, int lag, float dt, float *arip, float *jrip)
{
    const int k = 20;
    double sa = 0, sj = 0; int na = 0, nj = 0;
    for (int i = i0 + 2 * k; i < i1; i++) {
        if (skip[i] || skip[i - k] || skip[i - 2 * k]) continue;
        float a0 = (v[i] - v[i - k]) / ((float)k * dt) - ss_patha(in, (float)(i - lag - k / 2) * dt);
        float a1 = (v[i - k] - v[i - 2 * k]) / ((float)k * dt) - ss_patha(in, (float)(i - lag - k - k / 2) * dt);
        sa += (double)a0 * a0; na++;
        float j = (a0 - a1) / ((float)k * dt);
        sj += (double)j * j; nj++;
    }
    *arip = na ? (float)sqrt(sa / na) : 0.0f;
    *jrip = nj ? (float)sqrt(sj / nj) : 0.0f;
}
#define SS_MAXEV 1200
static ss_out_t ss_run(const ss_in_t *in)
{
    enum { PRE = 1000, TAIL = 4000 };
    const int N_STREAM = (int)(in->dur_s * 2000.0f);
    const int N = PRE + N_STREAM + TAIL;
    static float *tgt, *tgtv, *refv, *refp, *th, *w;
    if (!tgt) {
        size_t n = 2000 * 40;
        tgt = malloc(n * sizeof(float)); tgtv = malloc(n * sizeof(float)); refv = malloc(n * sizeof(float));
        refp = malloc(n * sizeof(float)); th = malloc(n * sizeof(float)); w = malloc(n * sizeof(float));
    }
    static uint8_t skip[2000 * 40], skip_s[2000 * 40];
    memset(skip, 0, (size_t)N); memset(skip_s, 0, (size_t)N);
    static servo_t s;
    servo_cfg_t cfg;
    if (in->cfg) cfg = *in->cfg; else servo_cfg_default(&cfg);
    cfg.stream_interp = in->mode;
    servo_init(&s, &cfg, NULL, NULL, NULL);
    s.dir_known = true;
    ss_plant_t a = { .th = SS_C0, .snap = 0.0f };
    if (in->plant == 0) { a.A = 60000.0f; a.beta = 0.003f * 60000.0f; }
    else                { a.A = 2000000.0f; a.beta = 200.0f; }
    servo_in_t sin_; servo_out_t out;
    memset(&sin_, 0, sizeof sin_);
    const float dt = cfg.tick_s;
    for (int i = 0; i < 10; i++) { ss_plant_in(&a, &sin_); servo_tick(&s, &sin_, &out); ss_plant_apply(&a, &out, dt); }
    ss_w(&s, STS_REG_GOAL_SPEED, 600, 2);
    ss_w(&s, STS_REG_ACCELERATION, 30, 1);
    ss_w(&s, STS_REG_TORQUE_ENABLE, 1, 1);
    /* ---- goal send schedule: (tick, value) ---- */
    static int ev_tick[SS_MAXEV]; static int ev_val[SS_MAXEV]; static uint16_t ev_stamp[SS_MAXEV];
    int ne = 0;
    uint32_t lcg = in->seed ? in->seed : 12345u;
    const float T = 1.0f / in->rate_hz;
    const float sd = in->jitter ? in->sd_ms * 1e-3f : 0.0f;
    struct { float t0, len; } stl[2] = { { 6.5f, 0.120f }, { 11.0f, 0.182f } };
    int n_stalls = 0; (void)n_stalls;
    float send_t = 0.0f;                    /* time-based: running send time */
    float prev_send = -1.0f;
    for (int k = 0; ne < SS_MAXEV; k++) {
        float nominal = (float)k * T;
        float st;
        if (in->time_based) {
            if (k > 0) send_t += T + sd * ss_gauss(&lcg);
            if (k == 0) send_t = 0.0f;
            if (send_t < prev_send + 0.004f) send_t = prev_send + 0.004f;
            if (in->jitter && in->stalls)
                for (int q = 0; q < 2; q++)
                    if (send_t > stl[q].t0 && prev_send <= stl[q].t0) { send_t += stl[q].len; n_stalls++; }
            st = send_t;
        } else {
            st = nominal + sd * ss_gauss(&lcg) * 0.7071f;
            if (st < 0.0f) st = 0.0f;
            if (in->jitter && in->stalls)
                for (int q = 0; q < 2; q++)
                    if (nominal > stl[q].t0 && nominal - T <= stl[q].t0) { st += stl[q].len; n_stalls++; }
            if (st < prev_send + 0.002f) st = prev_send + 0.002f;   /* back-to-back after a stall */
        }
        prev_send = st;
        if (st >= in->dur_s) break;
        float pt = in->time_based ? st : nominal;
        ev_tick[ne] = PRE + (int)lroundf(st / dt);
        ev_val[ne] = (int)lroundf(ss_path(in, pt));
        ev_stamp[ne] = (uint16_t)((uint32_t)lroundf(pt * 10000.0f) & 0xFFFFu);   /* host sample time, 100 us */
        ne++;
    }
    /* stall windows: send gaps > 90 ms */
    float last_goal = SS_C0;
    int e = 0;
    int stall_start[8], nstall_ev = 0;
    for (int k = 1; k < ne; k++)
        if ((ev_tick[k] - ev_tick[k - 1]) * dt > 0.090f && nstall_ev < 8) stall_start[nstall_ev++] = ev_tick[k];
    for (int q = 0; q < nstall_ev; q++)
        for (int i = stall_start[q] - 200; i < stall_start[q] + 1200 && i < N; i++) if (i >= 0) skip[i] = 1;   /* steady metrics skip the stall */
    for (int i = 0; i < PRE + 8000 && i < N; i++) skip[i] = 1;     /* start-up */
    for (int i = PRE + N_STREAM; i < N; i++) skip[i] = 1;
    /* ---- run ---- */
    for (int i = 0; i < N; i++) {
        while (e < ne && ev_tick[e] <= i) {
            last_goal = (float)ev_val[e];
            if (in->stamps) ss_w(&s, STS_REG_STREAM_STAMP, ev_stamp[e], 2);
            ss_w(&s, STS_REG_GOAL_POSITION, sts_sign_mag_encode((int32_t)ev_val[e], 15), 2);
            e++;
        }
        ss_plant_in(&a, &sin_); servo_tick(&s, &sin_, &out); ss_plant_apply(&a, &out, dt);
        tgt[i] = s.mo.target; tgtv[i] = s.mo.vff; refv[i] = s.mo.v; refp[i] = s.mo.p;
        th[i] = a.th; w[i] = a.w;
    }
    ss_out_t r; memset(&r, 0, sizeof r);
    r.n_goals = ne; r.n_stalls = nstall_ev;
    int i0 = PRE, i1 = PRE + N_STREAM;
    /* time axis: path time 0 = tick PRE; ss_path(i - lag) uses (i - PRE - lag) */
    static float tshift[2000 * 40];
    (void)tshift;
    /* shift series so index 0 = path time 0 */
    float *ths = th + PRE, *ws = w + PRE, *tg = tgt + PRE, *tv = tgtv + PRE, *rv = refv + PRE, *rp = refp + PRE;
    uint8_t *sk = skip + PRE;
    int n1 = N_STREAM;
    (void)i0; (void)i1;
    float resid;
    int lag = ss_bestlag(in, ths, 0, n1, sk, 400, dt, &resid);
    r.shaft_delay_ms = (float)lag * dt * 1000.0f; r.shaft_resid = resid;
    float dummy;
    int lagt = ss_bestlag(in, tg, 0, n1, sk, 400, dt, &dummy);
    int lagr = ss_bestlag(in, rp, 0, n1, sk, 400, dt, &dummy);
    r.tgt_delay_ms = (float)lagt * dt * 1000.0f;
    r.shaft_vrip = ss_vrip(in, ws, 0, n1, sk, lag, dt);
    r.tgt_vrip = ss_vrip(in, tv, 0, n1, sk, lagt, dt);
    r.ref_vrip = ss_vrip(in, rv, 0, n1, sk, lagr, dt);
    float aj;
    ss_arip(in, ws, 0, n1, sk, lag, dt, &r.shaft_arip, &r.shaft_jrip);
    ss_arip(in, tv, 0, n1, sk, lagt, dt, &r.tgt_arip, &aj);
    /* stall response: within 1 s after the stalled goal arrives */
    for (int q = 0; q < nstall_ev; q++) {
        for (int i = stall_start[q]; i < stall_start[q] + 2000 && i < PRE + N_STREAM; i++) {
            float vi = fabsf(ss_pathv(in, (float)(i - PRE - lag) * dt));
            float ex = fabsf(w[i]) - vi;
            if (ex > r.stall_over) r.stall_over = ex;
            if (fabsf(w[i]) > r.stall_vmax) r.stall_vmax = fabsf(w[i]);
            float pe = fabsf(th[i] - ss_path(in, (float)(i - PRE - lag) * dt));
            if (pe > r.stall_err) r.stall_err = pe;
        }
    }
    float os = 0.0f;
    for (int i = PRE + N_STREAM; i < N; i++) {
        float er = th[i] - last_goal;
        float d = ss_pathv(in, (in->dur_s)) >= 0.0f ? 1.0f : -1.0f;
        if (er * d > os) os = er * d;
    }
    r.overshoot = os;
    for (int i = PRE; i < PRE + N_STREAM; i++) {
        if (fabsf(tgtv[i]) > r.tgt_vpeak) r.tgt_vpeak = fabsf(tgtv[i]);
        if (fabsf(w[i]) > r.shaft_vpeak) r.shaft_vpeak = fabsf(w[i]);
    }
    r.end_err = fabsf(th[N - 1] - last_goal);
    r.slips = s.mo.slips; r.fault = s.fault;
    if (getenv("SS_DUMP")) { FILE *f = fopen(getenv("SS_DUMP"), "w"); for (int i = PRE; i < N; i += 10) fprintf(f, "%.4f %.3f %.3f %.2f %.3f %.3f %.2f\n", (float)(i - PRE) * dt, ss_path(in, (float)(i - PRE) * dt), tgt[i], tgtv[i], refp[i], th[i], w[i]); fclose(f); }
    (void)skip_s;
    return r;
}
#endif
