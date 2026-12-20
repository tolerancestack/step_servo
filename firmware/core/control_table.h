/* control_table.h — STS3215 control table (register model) for the emulator.
 *
 * Portable C, no hardware deps. A flat 256-byte memory image + per-register
 * metadata (size, R/W, EEPROM vs RAM) + STS3215 defaults. READ/WRITE operate on
 * the image with validation (read-only reject, EEPROM-lock gating). Writes that
 * change a hooked register fire a side-effect callback so the motion/bus layers
 * can react (torque enable, goal position, ID, baud, mode, lock).
 *
 * Register addresses + sizes + sign-magnitude fields + Model_Number=777 + the
 * Lock-gating rule are all SDK-verified (spec task 0.8, design §9).
 */
#ifndef STS_CONTROL_TABLE_H
#define STS_CONTROL_TABLE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define STS_CT_SIZE 256

/* --- EEPROM register addresses --- */
#define STS_REG_MODEL_NUMBER     3   /* 2B, R   — must read 777 (lerobot model-verify) */
#define STS_REG_ID               5   /* 1B, R/W — bus address 0..253 */
#define STS_REG_BAUD_RATE        6   /* 1B, R/W */
#define STS_REG_RETURN_DELAY     7   /* 1B, R/W */
#define STS_REG_RESPONSE_LEVEL   8   /* 1B, R/W — 0 none / 1 reads / 2 all */
#define STS_REG_MIN_ANGLE_LIMIT  9   /* 2B, R/W */
#define STS_REG_MAX_ANGLE_LIMIT  11  /* 2B, R/W */
#define STS_REG_MAX_TEMP_LIMIT   13  /* 1B, R/W */
#define STS_REG_MAX_VOLT_LIMIT   14  /* 1B, R/W */
#define STS_REG_MIN_VOLT_LIMIT   15  /* 1B, R/W */
#define STS_REG_MAX_TORQUE_LIMIT 16  /* 2B, R/W */
#define STS_REG_PHASE            18  /* 1B, R/W */
#define STS_REG_UNLOAD_COND      19  /* 1B, R/W */
#define STS_REG_LED_ALARM        20  /* 1B, R/W */
#define STS_REG_P_COEF           21  /* 1B, R/W */
#define STS_REG_D_COEF           22  /* 1B, R/W */
#define STS_REG_I_COEF           23  /* 1B, R/W */
#define STS_REG_MIN_STARTUP      24  /* 2B, R/W */
#define STS_REG_CW_DEAD_ZONE     26  /* 1B, R/W */
#define STS_REG_CCW_DEAD_ZONE    27  /* 1B, R/W */
#define STS_REG_PROTECT_CURRENT  28  /* 2B, R/W */
#define STS_REG_ANGULAR_RES      30  /* 1B, R/W */
#define STS_REG_POSITION_OFFSET  31  /* 2B, R/W — sign-magnitude bit 11 */
#define STS_REG_MODE             33  /* 1B, R/W — 0 pos / 1 speed / 2 pwm / 3 step */
#define STS_REG_PROTECT_TORQUE   34  /* 1B, R/W */
#define STS_REG_PROTECT_TIME     35  /* 1B, R/W */
#define STS_REG_OVERLOAD_TORQUE  36  /* 1B, R/W */
/* step_servo vendor register (unused address in the STS3215 map, EEPROM block so
 * it persists): motor direction relative to the encoder. 0 = unknown -> probe on
 * the first torque enable (not saved); 1 = forward; 2 = reverse. A real servo's
 * direction is fixed by its wiring; a stepper's depends on the coil cable, so it
 * is measured once (calibration) and stored instead of re-guessed at every boot. */
#define STS_REG_MOTOR_DIR        39  /* 1B, R/W — vendor */
#define STS_MOTOR_DIR_UNKNOWN    0
#define STS_MOTOR_DIR_FORWARD    1
#define STS_MOTOR_DIR_REVERSE    2
/* vendor, EEPROM (Lock-gated): gear ratio between the motor (encoder) shaft and the
 * output, fixed point x100: 1000 = 10.00:1. Values <= 100 (incl. 0) = direct drive,
 * today's behaviour exactly. With N > 1 the host-visible position / speed / accel /
 * limits / Homing_Offset are in JOINT units (4096 per OUTPUT rev), see servo.h. */
#define STS_REG_GEAR_RATIO       37  /* 2B, R/W — vendor */
/* vendor, RAM, R/W: trust in the persisted multi-turn count. 0 = not geared, 1 =
 * trusted, 2 = untrusted (joint angle may be off by whole motor revs: re-home and
 * write 1, or write Homing_Offset). Only a write of 1 (while geared) does anything.
 * Address 67 because 75-76 is Raw_Angle. */
#define STS_REG_TURN_STATE       67
#define STS_TURN_NONE            0
#define STS_TURN_TRUSTED         1
#define STS_TURN_UNTRUSTED       2
/* vendor, RAM, read-only: result of the last direction probe (0 none yet,
 * 1 forward, 2 reverse, 3 inconclusive). Lets the host learn the direction
 * without the USB console; reserved address in the STS3215 map. */
#define STS_REG_PROBE_RESULT     71
#define STS_PROBE_INCONCLUSIVE   3
/* vendor, RAM, R/W tuning knobs (not persisted; defaults from servo_cfg_t):
 *   72 Field_Lead_ms   0..60  field runs ahead of the plan by lead x speed
 *   73 Stream_Interp   0/1/2  streamed Goal_Position writes: 0 = plan-and-stop each goal,
 *                            1 = linear segments (session 7), 2 = jitter-buffered playout
 *                            (STREAM_PLAYOUT.md) */
#define STS_REG_FIELD_LEAD_MS    72
#define STS_REG_STREAM_INTERP    73
/*   74 Field_Damp     0..255 field-angle damping gain (RAM, default 0 = off):
 *                            kdamp [s] = MOTION_DAMP_SCALE x value. Bench-tune live. */
#define STS_REG_FIELD_DAMP       74
/*   75 Raw_Angle      2B, R   last CRC-good MT6701 angle, 0..16383, straight from the
 *                            encoder frame (no unwrap, offset or direction applied).
 *                            Lets the host check Present == wrap4096(raw/4 - offset). */
#define STS_REG_RAW_ANGLE        75

/* ---- TORQUE-FEASIBILITY TEST MODE (vendor, RAM, not persisted; see
 * TORQUE_FEASIBILITY.md and torque_test.h). Test_Mode = 0 (power-up default) leaves
 * the STS servo path untouched. Two-byte registers are little-endian; "i16" =
 * two's complement (NOT sign-magnitude). All reset to the defaults below. */
#define STS_REG_TEST_MODE        77  /* 1B R/W  0 off,1 align,2 torque(delta),3 damp,4 spin,5 cascade,6 ident */
#define STS_REG_TEST_DELTA       78  /* 2B R/W i16  field lead over rotor, microsteps (1024 = 1 electrical cycle) */
#define STS_REG_TEST_B           80  /* 2B R/W      damping gain: delta = -(B/4) * omega[rev/s], ustep */
#define STS_REG_TEST_DMAX        82  /* 2B R/W      |delta| clamp, ustep (default 96 = 34 deg, hard max 256) */
#define STS_REG_TEST_SPIN        84  /* 2B R/W i16  open-loop field speed, 0.01 rev/s (mode 4) */
#define STS_REG_TEST_VELMODE     86  /* 1B R/W  0 windowed diff, 1 burst regression, 2 observer */
#define STS_REG_TEST_WIN         87  /* 1B R/W  window, ticks (1..16, default 4) */
#define STS_REG_TEST_BURST       88  /* 1B R/W  encoder reads per tick (1..16, default 1) */
#define STS_REG_TEST_FAST        89  /* 1B R/W  1 = bunch STEP pulses at 500 kHz (default 1) */
#define STS_REG_ALIGN_STATUS     90  /* 1B R/W  0 none,1 running,2 done,3 failed,4 host-provided */
#define STS_REG_ALIGN_SIGN       91  /* 1B R/W  0 unknown, 1 MSCNT rises with encoder angle, 2 falls */
#define STS_REG_ALIGN_OFF        92  /* 2B R/W  MSCNT - sign*theta_rotor_e at equilibrium, 0..1023 */
#define STS_REG_TEST_FAULT       94  /* 1B R    last exit/fault code (TT_F_*) */
#define STS_REG_TEST_STATE       95  /* 1B R    0 idle, 1 aligning, 2 entering, 3 running, 4 exiting */
#define STS_REG_TEST_MSCNT       96  /* 2B R    last TMC2209 MSCNT read (0xFFFF = none) */
#define STS_REG_TEST_MSERR       98  /* 2B R    max |MSCNT expected - read| at quiet checks, ustep */
#define STS_REG_OBS_G            100 /* 2B R/W  observer accel gain, 0.25 rev/s^2 per unit sin(delta) */
#define STS_REG_OBS_L1           102 /* 1B R/W  observer position gain, /255 per tick */
#define STS_REG_OBS_L2           103 /* 1B R/W  observer velocity gain, x10 1/s */
#define STS_REG_TEST_LP          104 /* 1B R/W  extra velocity low-pass, alpha = v/255 per tick (0 = none) */
#define STS_REG_TEST_VABORT      105 /* 1B R/W  overspeed abort, rev/s (default 10) */
#define STS_REG_TEST_TRAVEL      106 /* 2B R/W  runaway abort, encoder counts from entry (default 300) */
#define STS_REG_TEST_DUR         108 /* 2B R/W  run time limit, ms (default 300; 0 = unlimited in modes 3,5) */
#define STS_REG_CAP_THR          110 /* 2B R/W  capture velocity trigger, 0.001 rev/s (default 50) */
#define STS_REG_CASC_KP          112 /* 2B R/W  mode 5 position gain, 0.01 1/s */
#define STS_REG_CASC_VMAX        114 /* 2B R/W  mode 5 velocity limit, encoder counts/s */
#define STS_REG_CASC_TARGET      116 /* 2B R/W i16 mode 5 target, counts relative to entry position */
#define STS_REG_CAP_CTL          118 /* 1B R/W  1 arm (trigger: delta step), 2 arm + trigger now, 3 arm (velocity trigger), 0 clear */
#define STS_REG_CAP_STATE        119 /* 1B R    0 idle, 1 armed, 2 triggered, 3 done */
#define STS_REG_CAP_COUNT        120 /* 2B R    records captured */
#define STS_REG_CAP_TRIG         122 /* 2B R    index of the trigger record (time order) */
#define STS_REG_CAP_IDX          124 /* 2B R/W  write = load the window below with records idx..idx+7 */
#define STS_REG_TEST_KS          126 /* 2B R/W  mode 3 virtual spring, ustep per 100 counts from entry (0 = none) */
#define STS_REG_CAP_WIN          128 /* 96B R   8 records x 12 bytes (layout in torque_test.h) */
#define STS_CAP_WIN_BYTES        96
#define STS_REG_TEST_STEP_MS     224 /* 2B R/W  mode 2: hold delta = 0 for this long after RUN starts, then step to Test_Delta
                                        (device-timed step for the latency test; 0 = apply Test_Delta at once) */
#define STS_REG_CAP_DECIM        226 /* 1B R/W  1 = capture only the last encoder sample of each tick (long captures with bursts on) */
/* Test_Mode 6 IDENT: log-chirp injected into the FIELD angle (rotor free, no position/torque feedback).
 * All RAM, not persisted. Needs Align_Status 2/4 + torque on, like modes 2-5. */
#define STS_REG_ID_AMP           227 /* 1B R/W  chirp peak amplitude, ustep of field angle; default 10; firmware clamps to 1..48 (17 deg electrical hard max) */
#define STS_REG_ID_F0            228 /* 1B R/W  chirp start frequency, 0.1 Hz units; default 10 = 1.0 Hz; 0 = refused */
#define STS_REG_ID_F1            229 /* 1B R/W  chirp end frequency, Hz; default 30; must be > F0, max 200 (else refused) */
#define STS_REG_ID_DECIM         230 /* 1B R/W  record 1 of every N loop ticks, 1..16 (clamped); default 4 (500 Hz at a 2 kHz loop) */
#define STS_REG_ID_WIN           231 /* 1B R/W  hard-abort window: encoder counts (16384/rev) of rotor travel from the chirp start; default 90 (2 deg); breach = limp, Test_Fault 6 */
#define STS_REG_KP_RANGE         232 /* 1B R/W  kp range: 0 -> kp = 0.0625*P (max 15.9 /s), 1 -> x2 (31.9 /s), 2 -> x4 (63.7 /s); >2 acts as 2. RAM, resets to 0 at power-up. Reaches the report's kp ~18 /s (P ~ 290 at the old scale) without changing the default scale (research report 5.3) */
#define STS_REG_DAMP_DB          233 /* 1B R/W  field-damper deadband, 5 J/s per count (J = 4096/rev); default 12 = 60 J/s; 0 = no deadband. RAM, resets at power-up. Applies when Field_Damp (74) != 0 (report 4.4) */
#define STS_REG_STREAM_STAMP     236 /* 2B R/W  OPT-IN: host sample time, 100 us units, free-running 16 bit (wraps every 6.5 s). Write it BEFORE the Goal_Position it belongs to (a broadcast write covers every ID). Read only by Stream_Interp (73) = 2, which then spaces the goals by stamp differences instead of arrival times. Stock hosts never touch it. See STREAM_PLAYOUT.md */
/* --- RAM register addresses --- */
#define STS_REG_TORQUE_ENABLE    40  /* 1B, R/W */
#define STS_REG_ACCELERATION     41  /* 1B, R/W */
#define STS_REG_GOAL_POSITION    42  /* 2B, R/W — sign-magnitude bit 15 */
#define STS_REG_GOAL_TIME        44  /* 2B, R/W */
#define STS_REG_GOAL_SPEED       46  /* 2B, R/W */
#define STS_REG_TORQUE_LIMIT     48  /* 2B, R/W */
#define STS_REG_LOCK             55  /* 1B, R/W — 0 EEPROM unlocked / 1 locked */
#define STS_REG_PRESENT_POSITION 56  /* 2B, R   — sign-magnitude bit 15 */
#define STS_REG_PRESENT_SPEED    58  /* 2B, R   — sign-magnitude bit 15 */
#define STS_REG_PRESENT_LOAD     60  /* 2B, R   — sign-magnitude bit 10 */
#define STS_REG_PRESENT_VOLTAGE  62  /* 1B, R */
#define STS_REG_PRESENT_TEMP     63  /* 1B, R */
#define STS_REG_ASYNC_WRITE      64  /* 1B, R */
#define STS_REG_SERVO_STATUS     65  /* 1B, R   — error bitmask */
#define STS_REG_MOVING           66  /* 1B, R */
#define STS_REG_PRESENT_CURRENT  69  /* 2B, R */

#define STS_MODEL_NUMBER_VALUE   777 /* STS3215 — lerobot broadcast_ping checks this */

/* Response Level (reg 8) values */
#define STS_RESP_NONE  0
#define STS_RESP_READ  1
#define STS_RESP_ALL   2

/* Which register changed — passed to the side-effect hook. */
typedef void (*sts_ct_hook_fn)(void *ctx, uint8_t reg_addr);

typedef struct {
    uint8_t mem[STS_CT_SIZE];   /* flat register image */
    sts_ct_hook_fn hook;        /* fired after a hooked register is written */
    void *hook_ctx;
} sts_ctrl_table_t;

/* write-status codes */
typedef enum {
    STS_CT_OK = 0,
    STS_CT_ERR_READONLY,     /* target includes a read-only register */
    STS_CT_ERR_LOCKED,       /* target includes an EEPROM register while Lock=1 */
    STS_CT_ERR_RANGE,        /* addr+len out of bounds */
} sts_ct_status_t;

/* Load STS3215 power-on defaults (incl. Model_Number=777, ID=1, baud=0=1Mbps,
 * angle limits 0/4095, response level 1, PID 32/32/0, etc.). */
void sts_ct_init(sts_ctrl_table_t *ct, sts_ct_hook_fn hook, void *hook_ctx);

/* Host-facing READ: copy `len` bytes from `addr` into `out`. Returns bytes
 * copied (0 on range error). Reads never fail on R/O (reads are always allowed). */
uint8_t sts_ct_read(const sts_ctrl_table_t *ct, uint8_t addr, uint8_t len, uint8_t *out);

/* Host-facing WRITE: apply `len` bytes at `addr` with validation + lock gating.
 * On success, commits all bytes then fires the hook once per hooked register
 * touched. On error, commits nothing. */
sts_ct_status_t sts_ct_write(sts_ctrl_table_t *ct, uint8_t addr,
                             const uint8_t *data, uint8_t len);

/* Firmware-side helpers (bypass host validation — used by the motion layer to
 * publish telemetry into the R/O registers). */
void     sts_ct_set_u16(sts_ctrl_table_t *ct, uint8_t addr, uint16_t v);
uint16_t sts_ct_get_u16(const sts_ctrl_table_t *ct, uint8_t addr);
void     sts_ct_set_u8(sts_ctrl_table_t *ct, uint8_t addr, uint8_t v);
uint8_t  sts_ct_get_u8(const sts_ctrl_table_t *ct, uint8_t addr);

/* Convenience accessors used by the dispatch/bus layer. */
uint8_t  sts_ct_id(const sts_ctrl_table_t *ct);            /* current bus ID (reg 5) */
uint8_t  sts_ct_response_level(const sts_ctrl_table_t *ct);/* reg 8 */

#endif /* STS_CONTROL_TABLE_H */
