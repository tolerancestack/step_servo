/* dyn_plant.h — dynamic stepper + encoder + TMC2209 MSCNT model for the host
 * torque-test checks and `sim_pty --dyn`. A SCREEN for crashes/logic bugs only:
 * the host sim has disagreed with hardware before and is not the verdict.
 *
 * The rotor obeys   a = A(cs) * sin(2*pi*(Phi_eff - theta_e)/1024) - visc*w - coul*sgn(w)
 *                       + detent + load,
 * with theta_e = 3.125 * counts, Phi_eff = the field angle low-passed with tau_us
 * (the current-loop / chopper lag), Phi = psi + dir_true * (total steps emitted).
 * MSCNT = (m0 + msgn * steps) mod 1024. A(cs) scales with (CS+1)/32. */
#ifndef DYN_PLANT_H
#define DYN_PLANT_H
#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#define DYN_PI 3.14159265358979323846

typedef struct {
    double   th, w;            /* rotor, encoder counts and counts/s (unwrapped) */
    double   phi_eff;          /* effective field angle, ustep (encoder sense) */
    int64_t  steps_total;
    int      dir_true, msgn;   /* physical motor direction; MSCNT sense per emitted step */
    int      m0;
    double   psi;              /* magnet offset, ustep */
    double   a_full;           /* rev/s^2 at CS 31 and sin = 1 */
    double   visc, coul, det;  /* 1/s, counts/s^2, rev/s^2 */
    double   tau_us;
    double   load_a;           /* constant disturbance, counts/s^2 */
    bool     blocked;          /* rotor held (static-torque bench): w = 0 */
    bool     en;
    uint8_t  cs;
    double   torque;           /* last instantaneous accel, rev/s^2 (static-torque readout) */
    double   torque_avg;       /* running mean over the last tick(s) */
    uint32_t now_us;
    /* MSCNT read machine */
    int      ms_ticks;         /* >0 while a read is in flight */
    uint16_t ms_val_start;
    uint32_t ms_start_us;
    uint16_t ms_val; bool ms_ok; uint8_t ms_seq; uint32_t ms_t_us;
    int      ms_corrupt;       /* fault injection: added to every MSCNT read */
    bool     lose_steps;       /* fault injection: driver ignores every 7th step burst */
    int64_t  lost;
    /* rotor history (every substep) so burst samples can be taken at any time in the past */
    uint32_t h_t[128]; double h_th[128]; uint32_t h_n;
} dyn_t;

#define DYN_UNUSED __attribute__((unused))
static DYN_UNUSED void dyn_init(dyn_t *p, double th0_counts)
{
    memset(p, 0, sizeof *p);
    p->th = th0_counts;
    p->dir_true = 1; p->msgn = 1; p->m0 = 100; p->psi = 300.0;
    p->a_full = 14000.0; p->visc = 4.0; p->coul = 40.0; p->det = 0.0; p->tau_us = 150.0;
    p->phi_eff = p->psi + 3.125 * p->th * 0.0;   /* corrected below */
    p->phi_eff = p->psi;
    p->ms_val = 0xFFFF;
}

/* rotor electrical angle, ustep */
static DYN_UNUSED double dyn_theta_e(const dyn_t *p) { return 3.125 * p->th; }
static DYN_UNUSED double dyn_phi(const dyn_t *p) { return p->psi + (double)p->dir_true * (double)p->steps_total; }
static DYN_UNUSED int dyn_mscnt(const dyn_t *p)
{
    int64_t m = (int64_t)p->m0 + (int64_t)p->msgn * p->steps_total;
    m %= 1024; if (m < 0) m += 1024;
    return (int)m;
}
/* Align_Off the firmware should find: MSCNT at equilibrium minus g*theta_e */
static DYN_UNUSED int dyn_true_off(const dyn_t *p)
{
    int g = p->msgn * p->dir_true;
    double o = (double)p->m0 - (double)g * p->psi;
    int i = (int)floor(o + 0.5) % 1024; if (i < 0) i += 1024;
    return i;
}
static DYN_UNUSED uint16_t dyn_raw(const dyn_t *p, double extrap_s)
{
    double c = p->th + p->w * extrap_s;
    int64_t i = (int64_t)floor(c) % 16384; if (i < 0) i += 16384;
    return (uint16_t)i;
}

/* raw encoder value at an absolute time within the last ~3 ticks (linear between substeps) */
static DYN_UNUSED uint16_t dyn_raw_at(const dyn_t *p, uint32_t t_us)
{
    double th = p->th;
    if (p->h_n >= 2) {
        for (uint32_t k = 1; k < 120 && k < p->h_n; k++) {
            uint32_t i1 = (p->h_n - k) & 127u, i0 = (p->h_n - k - 1u) & 127u;
            if ((int32_t)(t_us - p->h_t[i0]) >= 0 && (int32_t)(p->h_t[i1] - t_us) >= 0) {
                double span = (double)(p->h_t[i1] - p->h_t[i0]);
                double f = span > 0 ? (double)(t_us - p->h_t[i0]) / span : 1.0;
                th = p->h_th[i0] + (p->h_th[i1] - p->h_th[i0]) * f;
                break;
            }
        }
    }
    int64_t i = (int64_t)floor(th) % 16384; if (i < 0) i += 16384;
    return (uint16_t)i;
}

/* integrate one control tick after the steps were issued. `ustep_steps` = out->steps
 * (signed, direction already applied), `bunched` = pulses arrive at the tick start. */
static DYN_UNUSED void dyn_tick(dyn_t *p, bool enable, int32_t ustep_steps, bool bunched, uint8_t cs, double dt)
{
    p->en = enable;
    p->cs = cs;
    int32_t s = ustep_steps;
    if (enable && p->lose_steps && s != 0 && (p->lost++ % 7) == 6) s = 0;
    double phi0 = dyn_phi(p);
    if (enable) p->steps_total += s;
    double phi1 = dyn_phi(p);
    const int NS = 20;
    double h = dt / NS;
    double acc_mean = 0.0;
    uint32_t t_start = p->now_us;
    for (int i = 0; i < NS; i++) {
        double phi = bunched ? phi1 : phi0 + (phi1 - phi0) * (double)(i + 1) / NS;
        double a = 0.0;
        if (enable) {
            p->phi_eff += (phi - p->phi_eff) * (h * 1e6 / p->tau_us > 1.0 ? 1.0 : h * 1e6 / p->tau_us);
            double amp = p->a_full * (double)(cs + 1) / 32.0 * 16384.0;      /* counts/s^2 */
            double ang = 2.0 * DYN_PI * (p->phi_eff - dyn_theta_e(p)) / 1024.0;
            a = amp * sin(ang);
            p->torque = a / 16384.0;
        } else {
            p->phi_eff = phi;
            p->torque = 0.0;
        }
        a += -p->visc * p->w;
        if (fabs(p->w) > 1.0) a -= (p->w > 0 ? 1.0 : -1.0) * p->coul;
        a += p->det * 16384.0 * sin(2.0 * DYN_PI * 4.0 * dyn_theta_e(p) / 1024.0);
        a += p->load_a;
        acc_mean += (enable ? p->torque : 0.0) / NS;
        if (p->blocked) { p->w = 0.0; p->h_t[p->h_n & 127] = t_start + (uint32_t)((double)(i + 1) * h * 1e6 + 0.5); p->h_th[p->h_n & 127] = p->th; p->h_n++; continue; }
        p->w += a * h;
        p->th += p->w * h;
        p->h_t[p->h_n & 127] = t_start + (uint32_t)((double)(i + 1) * h * 1e6 + 0.5);
        p->h_th[p->h_n & 127] = p->th;
        p->h_n++;
    }
    p->torque_avg = acc_mean;
    p->now_us += (uint32_t)(dt * 1e6 + 0.5);
    if (p->ms_ticks > 0 && --p->ms_ticks == 0) {                 /* a read completes */
        p->ms_val = (uint16_t)(((p->ms_val_start + p->ms_corrupt) % 1024 + 1024) % 1024);
        p->ms_ok = true; p->ms_seq++; p->ms_t_us = p->ms_start_us;
    }
}

/* the driver side of out->want_mscnt: start a read if idle */
static DYN_UNUSED void dyn_mscnt_service(dyn_t *p, bool want)
{
    if (want && p->ms_ticks == 0) {
        p->ms_ticks = 3;                                        /* ~1.5 ms UART round trip */
        p->ms_val_start = (uint16_t)dyn_mscnt(p);
        p->ms_start_us = p->now_us;
    }
}
#endif
