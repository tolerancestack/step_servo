/* servo.h — the emulated STS3215: control table + dispatcher + motion + telemetry.
 *
 * Portable C, host-testable. Split across the two RP2040 cores:
 *   core0 (bus):    servo_handle_packet() — dispatch under the lock; register
 *                   hooks only set flags.
 *   core1 (motion): servo_tick() every control period — encoder in, steps out,
 *                   telemetry written back. The lock is held only for two short
 *                   copy phases, never during the maths.
 * On the host the lock callbacks are no-ops.
 *
 * Behaviour choices (no-jump safety):
 *  - At boot, Goal Position is set to the measured position.
 *  - On torque enable, if the host hasn't written a goal since torque was last
 *    off, Goal Position is set to the measured position (shaft holds where it is).
 *  - While torque is off, the revolution base follows the shaft, so turning the
 *    joint by hand never makes it spin back a full turn on enable.
 */
#ifndef SERVO_H
#define SERVO_H

#include "control_table.h"
#include "dispatch.h"
#include "motion.h"
#include "tmc2209.h"
#include "torque_test.h"

/* Field resolution: J (0..4095 per rev) per emitted microstep. SERVO_USTEPS lives
 * in tmc2209.h so the driver config and the motion units can never disagree. */
#define SERVO_J_PER_USTEP    (4096.0f / (200.0f * (float)SERVO_USTEPS))
/* Step-burst cap per 0.5 ms tick. stepgen's minimum period is 480 ns (12 PIO
 * cycles at 25 MHz) -> ~1020 pulses fit in the 98% tick budget. 1000/tick at
 * 1/256 = 2 MHz = ~39 rev/s field speed (TMC2209 limit is 6 MHz). */
#define SERVO_MAX_STEPS_TICK (SERVO_USTEPS >= 32 ? 1000 : 400)

/* Servo Status (reg 65) bits. FROM MEMORY of the Feetech status byte —
 * verify against a real STS3215 before relying on exact bit meanings. */
#define SERVO_ST_VOLTAGE  (1u << 0)
#define SERVO_ST_SENSOR   (1u << 1)
#define SERVO_ST_TEMP     (1u << 2)
#define SERVO_ST_CURRENT  (1u << 3)
#define SERVO_ST_OVERLOAD (1u << 5)

/* latched faults (internal) */
#define SERVO_FAULT_ENCODER (1u << 0)
#define SERVO_FAULT_DRIVER  (1u << 1)   /* short / over-temperature shutdown */
#define SERVO_FAULT_TEST    (1u << 3)   /* torque-test mode aborted (torque_test.h): limp */
#define SERVO_FAULT_STALL   (1u << 2)   /* repeated slips: jammed joint OR an encoder
                                           stuck at one value while the motor turns.
                                           Unloading bounds a runaway to a few cycles. */
/* Stall = the loop is actively trying but the shaft makes NO PROGRESS toward the
 * goal for this long (a jam, a dead encoder, or a wrong stored direction -- the
 * cases a dumb open-loop stepper would ram forever). A transient slip from a hand
 * perturbation re-syncs and keeps making progress, so it never trips this; only a
 * sustained can't-get-there does. */
#define SERVO_NOPROGRESS_TICKS 1600u    /* ~0.8 s of trying with essentially no progress -> stall */
#define SERVO_PROGRESS_J       1.0f     /* any improvement >= ~0.4 microstep counts as progress,
                                           so even a slow-but-real move keeps resetting the
                                           watchdog; only a true jam (zero progress) trips it */

/* ---- gear ratio + persisted multi-turn (vendor reg 37 Gear_Ratio, reg 67 Turn_State) ----
 * With N = Gear_Ratio/100 > 1 the host sees JOINT units (4096 per OUTPUT rev) for
 * Present/Goal position, angle limits, Homing_Offset, speed and acceleration; the
 * loop keeps running in motor units. The motor encoder is absolute only within one
 * MOTOR rev, so the firmware counts whole motor revs (enc_accum, 16384 counts/rev)
 * and persists the count M in flash. At boot the encoder angle gives M mod 1 rev and
 * the turn nearest the saved M is chosen: right while the joint moved < 1/2 motor rev
 * (18 deg at 10:1) while unpowered. Flash policy (RP2040 has no hold-up/brownout detect):
 *   ARMED  record written BEFORE the shaft may leave +-SERVO_TURN_BAND of the last clean
 *          M (the move is held at +-SERVO_TURN_HOLD until it is acknowledged);
 *   CLEAN  record written once the shaft has been still SERVO_TURN_CLEAN_TICKS.
 * A boot over an ARMED record (power lost mid-move), a ratio mismatch or a missing
 * block restores the nearest-turn estimate but reports Turn_State = untrusted.
 * Ratio 1 (default) uses none of this: 40-byte records, bit-identical behaviour. */
#define SERVO_NV_LEN            52u     /* 40 EEPROM bytes + 12-byte turn block */
#define SERVO_TURN_BAND         512.0f  /* motor J (1/8 motor rev): leave it -> ARMED first */
#define SERVO_TURN_HOLD         256.0f  /* motor J: target clamp while waiting for ARMED */
#define SERVO_TURN_CLEAN_TICKS  2000u   /* 1 s still before a CLEAN record */
#define SERVO_REC_CLEAN         0       /* turn-block rec_state values */
#define SERVO_REC_ARMED         1
#define SERVO_REC_UNTRUSTED     2

#define SERVO_PL_N 4            /* playout ring: enough for a Hermite tangent on each side */
typedef struct {
    float    tick_s;          /* control period */
    float    vmax_default;    /* J/s when Goal_Speed = 0 */
    float    amax_default;    /* J/s^2 when Acceleration = 0 */
    float    vmax_default_joint; /* joint units/s when Goal_Speed = 0 and geared (x N = motor J/s) */
    float    amax_default_joint; /* joint units/s^2 when Acceleration = 0 and geared */
    float    vmax_ceiling;    /* J/s hard ceiling for a host-written Goal_Speed (and wheel mode) */
    float    amax_ceiling;    /* J/s^2 hard ceiling for a host-written Acceleration */
    uint32_t imax_ma;         /* coil current (RMS) at Torque_Limit = 1000 */
    uint32_t rsense_mohm;     /* TMC2209 sense resistor */
    uint16_t enc_fail_ticks;  /* consecutive bad encoder reads before fault */
    uint16_t min_motor_mv;    /* VSYS below this = no motor power */
    uint8_t  stream_interp;   /* power-up value of reg 73: 0 off, 1 linear segments, 2 jitter-buffered playout (see servo.c) */
    /* playout tuning (STREAM_PLAYOUT.md). Not registers: the bench A/Bs reg 73, the rest are fixed. */
    float    pl_delay_T;      /* playout delay, in goal periods */
    float    pl_kappa;        /* phase-lock gain per goal (how fast the playout clock follows arrivals) */
    float    pl_kappa_stamp;  /* ... when the host sends Stream_Stamp (arrival only trims the phase) */
    float    pl_wn_hz;        /* smoothing follower natural frequency, Hz (0 = none) */
    float    pl_coast_ms;     /* coast after the newest sample (speed fades to zero over this), ms */
    bool     pl_hermite;      /* cubic Hermite through the samples instead of linear */
    float    pl_vcap_x;       /* follower / coast speed cap = this x recent |slope| + pl_vfloor */
    float    pl_vfloor;       /* J/s */
    float    pl_dmin_T;       /* a sample is placed at least this many periods after its arrival */
    bool     pl_lead;         /* feed the follower u + (2/wn) u' so it adds no lag to a ramp */
    float    lead_s;          /* field lead vs planned speed, s (motion.h) */
} servo_cfg_t;

typedef struct {
    bool     enc_ok;          /* CRC ok and field status normal */
    uint16_t enc_angle;       /* 0..16383 */
    uint16_t vsys_mv;
    int16_t  temp_c;          /* board / MCU temperature */
    bool     drv_ready;       /* TMC2209 configured and answering */
    uint32_t drv_status;      /* last DRV_STATUS read */
    /* --- torque-test extras (zero-initialised = legacy behaviour; see torque_test.h) --- */
    uint32_t now_us;          /* device clock at tick start */
    uint8_t  enc_n;           /* encoder burst samples (0 = just enc_angle) */
    uint16_t enc_burst[TT_MAX_BURST];     /* raw angles, CRC-good only, oldest first; the last
                                             one is also enc_angle */
    uint32_t enc_burst_t_us[TT_MAX_BURST];/* when each was taken, device clock us */
    bool     mscnt_ok;        /* last completed TMC2209 MSCNT read was valid */
    uint16_t mscnt;
    uint8_t  mscnt_seq;       /* increments per completed MSCNT read */
    uint32_t mscnt_t_us;      /* when that read started */
} servo_in_t;

typedef struct {
    int32_t  steps;           /* signed microsteps to emit this tick */
    bool     enable;          /* drive EN low */
    uint8_t  irun_cs;         /* desired TMC2209 current scale */
    bool     fan;
    /* --- torque-test extras (all false/1 when test mode is off) --- */
    bool     want_mscnt;      /* keep asking the driver for MSCNT */
    bool     bunch;           /* bunch STEP pulses (low latency) */
    uint8_t  burst_k;         /* encoder reads per tick wanted next tick (>= 1) */
} servo_out_t;

typedef struct {
    sts_ctrl_table_t ct;
    sts_dispatcher_t disp;
    motion_t         mo;
    servo_cfg_t      cfg;

    void (*lock)(void *ctx);
    void (*unlock)(void *ctx);
    void *lock_ctx;

    /* set by register hooks (core0), consumed by servo_tick (core1), under lock */
    volatile bool f_torque;
    volatile bool f_offset;
    volatile bool goal_dirty;
    volatile bool f_goal;     /* a host Goal_Position write happened (stream timing) */
    volatile bool f_stamp;    /* a host Stream_Stamp write happened since the last goal */

    /* streamed-goal interpolation */
    bool     have_goal_tick;
    uint32_t goal_tick;       /* tick of the last host goal write */
    bool     stream_T_valid;
    float    stream_T;        /* filtered goal period, ticks */
    bool     streaming;
    float    seg_start, seg_end;   /* J */
    uint32_t seg_t0;
    float    seg_T;           /* ticks */
    float    interp_j;        /* last interpolated target, J */
    /* jitter-buffered playout (reg 73 = 2). Times are ticks relative to pl_ref, the tick of
     * the last goal arrival, so they stay small and exact in float. */
    uint8_t  stream_mode;     /* reg 73 as last seen */
    uint8_t  pl_n;            /* samples in the ring (0..SERVO_PL_N) */
    uint32_t pl_ref;
    float    pl_P[SERVO_PL_N], pl_g[SERVO_PL_N];   /* playout time (ticks) and value (J) of each sample */
    float    pl_s, pl_sabs;   /* last secant slope and a fast-attack average of |slope|, J/tick */
    uint16_t pl_stamp_prev;   /* Stream_Stamp of the previous goal */
    bool     pl_stamp_ok;     /* ... and it was stamped */
    float    pl_gj_last;      /* newest goal as the loop saw it, J (firmware-set goal detection) */
    float    pl_x, pl_v;      /* follower state, J and J/tick */

    /* motion-core state */
    bool     have_pos;
    bool     boot_goal_set;
    int32_t  enc_prev;
    int32_t  enc_accum;       /* unwrapped encoder counts */
    float    j_meas;          /* unwrapped position, J */
    float    j_prev;
    float    v_filt;          /* J/s */
    int32_t  rev_base;
    bool     torque_on;
    bool     motion_on;
    uint16_t settle;          /* ticks left in the post-enable settle window */
    uint16_t ovl_hold;        /* ticks left to keep reporting overload */
    uint16_t still_ticks;     /* consecutive ticks with the shaft (not the plan) stopped */
    /* motor direction vs encoder, found by a probe on the first torque enable
     * (and again after a stall fault): +1 = positive steps raise the encoder */
    int8_t   dir;
    bool     dir_known;
    bool     dir_stored;      /* direction comes from STS_REG_MOTOR_DIR: no probe, never cleared */
    uint8_t  probe_result;    /* published in STS_REG_PROBE_RESULT */
    uint16_t probe_t;         /* 0 = not probing; else ticks into the probe + 1 */
    int32_t  probe_x;         /* probe microsteps currently applied */
    float    probe_y0;
    float    pn, psx, psy, psxx, psxy;   /* least-squares sums: y = shaft J, x = microsteps */
    float    probe_slope;     /* last result, J per microstep (expect about +-2.56) */
    uint16_t noprog_ticks;    /* consecutive ticks the loop is trying but not getting closer */
    float    best_err;        /* smallest |goal - present| seen this move (progress tracker) */
    bool     prog_valid;      /* best_err is seeded for the current move */
    uint16_t bad_enc;
    uint8_t  fault;
    uint8_t  status;
    uint32_t ticks;
    torque_test_t tt;         /* feasibility test mode; idle unless reg 77 != 0 */
    /* gear ratio + multi-turn (all idle at ratio 1) */
    uint16_t gear_eff;        /* latched Gear_Ratio x100, >= 100 (while !motion_on) */
    bool     geared;          /* gear_eff > 100 */
    float    gear_n;          /* gear_eff / 100 */
    bool     turn_seeded;     /* first-read multi-turn restore done */
    uint8_t  turn_state;      /* STS_TURN_*; published in STS_REG_TURN_STATE */
    bool     hold_valid;      /* firmware wrote Goal = present: hold the exact motor J */
    float    hold_j;
    bool     turn_have_saved; /* a turn block was loaded at boot */
    int32_t  turn_saved_m;
    uint8_t  turn_saved_state;
    uint16_t turn_saved_ratio;
    bool     rec_valid;       /* rec_state/rec_m describe what flash holds */
    uint8_t  rec_state;
    int32_t  rec_m;
    int32_t  clean_m;         /* counts at the last CLEAN record (or boot) */
    float    clean_j;         /* same, motor J */
    bool     armed;           /* flash holds ARMED: shaft free to move */
    bool     clean_pending;   /* a CLEAN record is owed (re-trust / untrusted boot / ratio change) */
    uint8_t  nv_req;          /* 0 none, 1 ARMED, 2 CLEAN: waiting for servo_nv_take */
    bool     nv_inflight;     /* taken, not yet acknowledged */
    uint8_t  nv_kind;
    int32_t  nv_m;
    bool     gate_held;       /* target is clamped to the hold band, waiting for ARMED */
    uint16_t nv_still;        /* consecutive still ticks (capped) */
} servo_t;

void servo_cfg_default(servo_cfg_t *cfg);

void servo_init(servo_t *s, const servo_cfg_t *cfg,
                void (*lock)(void *), void (*unlock)(void *), void *lock_ctx);

/* Overlay persisted EEPROM bytes (addresses 0..len-1). Read-only identity
 * registers (model number, firmware version) keep their defaults. */
void servo_apply_eeprom(servo_t *s, const uint8_t *eeprom, uint8_t len);

/* Overlay the 12-byte turn block (record bytes 40..51) loaded with the EEPROM bytes;
 * call after servo_apply_eeprom, before the first tick. All zeros = no block. */
void servo_apply_turn(servo_t *s, const uint8_t blk[12]);
/* core0 flash service (call every main-loop pass). If a record write is requested,
 * fills the full SERVO_NV_LEN record and returns true: nv_save() it, then call
 * servo_nv_done(). The motion is held until the acknowledge. */
bool servo_nv_take(servo_t *s, uint8_t rec[SERVO_NV_LEN]);
void servo_nv_done(servo_t *s);
/* Full record with the current flash-state, for the EEPROM housekeeping save (geared
 * only; ratio 1 keeps saving the plain 40 EEPROM bytes). While ARMED it says ARMED. */
void servo_nv_snapshot(servo_t *s, uint8_t rec[SERVO_NV_LEN]);
/* core0: handle one parsed packet; returns response length (0 = none).
 * *sync_slot receives the SYNC_READ queue position (0 otherwise). */
size_t servo_handle_packet(servo_t *s, const sts_packet_t *pkt, uint8_t *resp, uint8_t *sync_slot);

/* core1: one control tick. */
void servo_tick(servo_t *s, const servo_in_t *in, servo_out_t *out);

#endif /* SERVO_H */
