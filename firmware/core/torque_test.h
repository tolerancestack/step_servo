/* torque_test.h — commutated-torque feasibility test mode (portable C).
 *
 * PURPOSE: decide whether the TMC2209 (SpreadCycle = current-regulated vector
 * source) + MT6701 can do TORQUE control of a stepper well enough to damp a
 * direct-drive arm. Hypothesis: T ~ Tmax * sin(theta_field - theta_rotor_e), with
 * theta_field set by STEP count (1024 usteps per electrical cycle at 1/256) and
 * magnitude by IRUN. Commanding theta_field = theta_rotor_e + delta then gives a
 * torque command "delta" (usable range +-256 = +-90 deg electrical).
 *
 * This module is a TEST FIXTURE, not a servo path. It is entered only by the host
 * writing vendor reg 77 (Test_Mode) != 0 while torque is ALREADY on and the STS
 * loop has settled. Test_Mode = 0 (power-up default) means none of this code runs
 * and the STS behaviour is untouched (host test test_torque_off_unchanged pins
 * that). Faults drop to limp (torque off); benign ends hand back to the STS loop
 * with Goal_Position := present (no jump).
 *
 * MODES (reg 77):  1 ALIGN   find the encoder<->MSCNT electrical offset (T1)
 *                  2 TORQUE  field = rotor + Test_Delta                (T1, T2)
 *                  3 DAMP    field = rotor - (B/4)*omega [- Ks*pos]    (T4)
 *                  4 SPIN    open-loop field rotation, speed reg 84    (T3)
 *                  5 CASCADE position -> velocity -> torque            (T5, scaffold)
 *                  6 IDENT   field = entry field angle + log-chirp offset (ABSOLUTE
 *                            field target, no rotor/torque feedback): a field-angle ->
 *                            rotor plant test. The STS loop and its position pull are
 *                            OFF while the test owns the output. Capture records hold
 *                            the rotor angle (enc), the injected offset in ustep (the
 *                            `delta` field, the value in force when the sample was
 *                            taken) and the velocity estimate (`omega`), decimated by
 *                            Id_Decim. Hard-aborts to limp if the rotor leaves Id_Win.
 *
 * UNITS. "ustep" = 1/256 microstep; 1024 ustep = 1 electrical cycle (50 pole
 * pairs). Encoder 16384 counts/rev -> 327.68 counts per electrical cycle ->
 * theta_e[ustep] = counts * 3.125 EXACTLY (25/8), so integer math is exact.
 *
 * COORDINATES. Phi = field angle in "encoder sense" (Phi rises when the encoder
 * rises). out->steps = dir * (change of Phi), dir from the direction probe /
 * Motor_Direction. The TMC2209 MSCNT (reg 0x6A, 0..1023) obeys
 *        MSCNT = (Align_Off + g * Phi) mod 1024,  g = +-1 (Align_Sign 1 / 2)
 * and equilibrium (zero torque) is Phi = theta_rotor_e. ALIGN measures g and
 * Align_Off; both survive power cycles if the magnet has not moved (the host can
 * write them back and set Align_Status = 4).
 */
#ifndef TORQUE_TEST_H
#define TORQUE_TEST_H
#include <stdint.h>
#include <stdbool.h>
#include "control_table.h"
#include "tmc2209.h"

#define TT_MAX_BURST   24
#define TT_CAP_N       3072          /* capture records (36 KB) */
#define TT_CAP_PRE     256           /* pre-trigger records kept */
#define TT_REC_BYTES   12
#define TT_HARD_DMAX   256           /* |delta| never exceeds 90 deg electrical */
#define TT_RING        256           /* regression sample ring */

#if SERVO_USTEPS == 256
#define TT_AVAILABLE 1
#else
#define TT_AVAILABLE 0               /* test mode needs the 1/256 field resolution */
#endif

enum { TT_IDLE = 0, TT_ALIGN = 1, TT_ENTER = 2, TT_RUN = 3, TT_EXIT = 4 };
enum { TT_CAP_IDLE = 0, TT_CAP_ARMED = 1, TT_CAP_TRIG = 2, TT_CAP_DONE = 3 };

enum {                                 /* Test_Fault (reg 94) */
    TT_F_NONE = 0,
    TT_F_REFUSED = 1,         /* entry preconditions not met (benign) */
    TT_F_NOT_ALIGNED = 2,     /* modes 2-5 need Align_Status 2 or 4 (benign) */
    TT_F_RUN_LOST = 3,        /* torque dropped / driver or power lost */
    TT_F_ENCODER = 4,
    TT_F_MSCNT_DRIFT = 5,     /* STEP count and driver MSCNT disagree: LIMP */
    TT_F_RUNAWAY = 6,         /* travel beyond Test_Travel: LIMP */
    TT_F_OVERSPEED = 7,       /* |omega| beyond Test_Vabort: LIMP */
    TT_F_HANDOVER_SPEED = 8,  /* still moving when handing back to STS: LIMP */
    TT_F_BAD_MODE = 9,
    TT_F_MSCNT_TIMEOUT = 10,
    TT_F_ALIGN_STEP = 11,     /* MSCNT did not advance by the 64 ustep commanded */
    TT_F_ALIGN_RETURN = 12,   /* MSCNT / rotor did not return */
    TT_F_ALIGN_DIR = 13,      /* rotor did not follow the field (wrong dir / blocked) */
    TT_F_ALIGN_NOISY = 14,    /* rotor not still at a hold point */
    TT_F_LOST_SYNC = 15,      /* SPIN: rotor fell > ~100 deg behind the field */
    TT_F_DONE = 20,           /* info: run time elapsed */
    TT_F_HOST_EXIT = 21,      /* info: host wrote Test_Mode = 0 */
    TT_F_ALIGN_DONE = 22      /* info */
};

/* capture record, 12 bytes little-endian in the read-out window */
typedef struct {
    uint32_t t_us;        /* sample time (device clock, us) */
    uint16_t enc;         /* raw MT6701 angle 0..16383 */
    int16_t  delta;       /* delta (ustep) in force when the sample was taken (the previous command) */
    int16_t  omega;       /* selected velocity estimate, 0.001 rev/s */
    uint16_t flags;       /* bits 0..9 expected MSCNT, bit 14 delta stepped, bit 15 = the LAST sample of the
                             trigger tick (taken just before the command was computed) */
} tt_rec_t;

/* register snapshot, copied under the servo lock */
typedef struct {
    uint8_t  mode, velmode, win, burst, fast, align_status, align_sign;
    int16_t  delta, spin, casc_target, ks;
    uint16_t b, dmax, align_off, obs_g, travel, dur_ms, cap_thr, casc_kp, casc_vmax, step_ms;
    uint8_t  obs_l1, obs_l2, lp, vabort, cap_ctl, cap_decim;
    uint8_t  id_amp, id_f0, id_f1, id_decim, id_win;
} tt_regs_t;

/* per-tick inputs, built by servo.c */
typedef struct {
    bool     run;           /* torque on, driver ready, no fault, motor power */
    bool     ready;         /* run AND the STS loop has settled (probe/settle done), dir known */
    int8_t   dir;
    bool     enc_ok;
    int32_t  y;             /* unwrapped encoder counts, end of this tick */
    float    v_filt_j;      /* STS-side shaft speed, J/s (entry check) */
    uint32_t now_us;
    uint8_t  n;             /* burst samples this tick (>= 1) */
    int32_t  by[TT_MAX_BURST];       /* unwrapped counts per burst sample */
    uint16_t braw[TT_MAX_BURST];
    uint32_t bt[TT_MAX_BURST];       /* sample time, device clock us (absolute, chronological) */
    bool     mscnt_ok;      /* the last completed MSCNT read was valid */
    uint16_t mscnt;
    uint8_t  mscnt_seq;     /* increments per completed MSCNT read */
    uint32_t mscnt_t_us;    /* when that read started */
    int32_t  max_steps;
    float    dt;
} tt_in_t;

typedef struct {
    bool     own;           /* test mode owns the STEP output this tick */
    int32_t  steps;         /* signed microsteps (direction already applied) */
    bool     want_mscnt;    /* level: keep asking the driver for MSCNT */
    bool     bunch;         /* bunch STEP pulses at ~500 kHz */
    uint8_t  burst_k;       /* encoder reads per tick wanted next tick */
    bool     drop_torque;   /* limp: latch SERVO_FAULT_TEST */
    bool     handover;      /* test mode just ended normally: STS must hold here */
} tt_out_t;

typedef struct {
    tt_regs_t r;
    /* state machine */
    uint8_t  state, mode, sub;
    uint32_t t;                 /* ticks in the current sub-state */
    uint32_t run_ticks;         /* ticks in RUN */
    uint8_t  fault_code;
    bool     clear_mode;        /* write Test_Mode := 0 back */
    uint8_t  exit_code;
    /* field bookkeeping (encoder sense, ustep) */
    bool     phi_valid;
    int32_t  phi;               /* commanded field angle, unwrapped */
    float    phi_f;             /* spin accumulator */
    float    spin_cur;          /* rev/s */
    int32_t  disp;              /* net steps applied since ALIGN start */
    int8_t   g;                 /* MSCNT sense vs encoder angle */
    uint16_t off;
    int32_t  ms_exp;            /* expected MSCNT 0..1023 */
    int32_t  y0;                /* encoder counts at entry */
    int32_t  enter_d0, exit_d0;
    int32_t  prev_di;
    float    last_di;
    bool     first_run;
    /* MSCNT request / quiet check */
    uint32_t ms_req_us;
    uint8_t  ms_seq_req;
    bool     ms_waiting;
    bool     chk_active;
    int32_t  chk_exp;
    uint32_t chk_last_t;
    uint32_t quiet_ticks;
    uint32_t steps_since_req;
    uint16_t ms_last, ms_err;
    /* alignment */
    int8_t   msgn;
    uint8_t  a_pt;
    int64_t  a_sum;
    uint32_t a_n;
    int32_t  a_min, a_max;
    float    a_y[5];
    int32_t  a_m[5];
    /* outputs published by tt_regs_out */
    bool     align_w;
    uint8_t  align_status_w, align_sign_w;
    uint16_t align_off_w;
    /* velocity estimation */
    int32_t  yh[32];
    uint32_t hi, hn;
    float    w_diff4;           /* always-on 4-tick windowed speed, counts/s (safety) */
    float    omega;             /* selected estimate, counts/s */
    float    th_h, w_h, tq_prev;/* observer */
    float    om_lp;
    int32_t  sx[TT_RING], sy[TT_RING];
    uint16_t sn_head;
    uint16_t tick_cnt[16];
    int32_t  x_base_us;
    /* capture */
    tt_rec_t cap[TT_CAP_N];
    uint8_t  cap_state, cap_kind;
    uint16_t cap_wr, cap_pre, cap_count, cap_start;
    uint32_t cap_since, cap_post;
    /* IDENT (mode 6) */
    int32_t  phi_hold;          /* field angle held at RUN entry */
    uint8_t  cap_phase;         /* decimation phase counter */
    float    id_f0_hz, id_ln_k, id_T_s, id_taper_s;
    uint32_t id_dur_ms;         /* clamped at acceptance */
} torque_test_t;

void tt_init(torque_test_t *t);
/* servo lock held: snapshot the registers / publish results */
void tt_regs_in(torque_test_t *t, const sts_ctrl_table_t *ct);
void tt_regs_out(torque_test_t *t, sts_ctrl_table_t *ct);
/* core0 hook: Cap_Idx written -> fill the read-out window */
void tt_fill_window(const torque_test_t *t, sts_ctrl_table_t *ct, uint16_t idx);
/* one control tick (no lock) */
void tt_tick(torque_test_t *t, const tt_in_t *in, tt_out_t *out);
#endif /* TORQUE_TEST_H */
