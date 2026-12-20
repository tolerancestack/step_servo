/* servo_units.h — STS3215 register <-> physical unit conversions (portable C).
 *
 * Confidence notes:
 *  - Baud index map is lerobot's (5=57600, 6=38400, 7=19200), confirmed from
 *    lerobot source in spec task 0.8. [VERIFIED — web, SDK source]
 *  - Goal Speed unit = 1 position unit/s (4096 per rev) and Acceleration unit =
 *    100 units/s^2 are FROM MEMORY of Feetech docs — verify before relying on
 *    exact speeds. Both are scaled through STS_ACCEL_UNIT below so a correction
 *    is a one-line change.
 *  - Present = raw - Homing_Offset (lerobot's STS convention) is FROM MEMORY.
 */
#ifndef SERVO_UNITS_H
#define SERVO_UNITS_H

#include <stdint.h>

#define STS_POS_PER_REV  4096
#define STS_ACCEL_UNIT   100.0f      /* J/s^2 per Acceleration-register count */

/* bits per second for a Baud_Rate register index; 0 if invalid */
uint32_t sts_baud_from_index(uint8_t idx);

/* speed limit in J/s from Goal_Speed: 0 = default_max, otherwise the register value
 * capped at ceiling (NOT at default_max: the default is for an unconfigured host only) */
float sts_speed_limit(uint16_t goal_speed_reg, float default_max, float ceiling);

/* accel limit in J/s^2 from Acceleration: 0 = default_max, otherwise capped at ceiling */
float sts_accel_limit(uint8_t accel_reg, float default_max, float ceiling);

/* clamp goal to [min,max] angle limits; both 0 = no limits (wheel mode) */
int32_t sts_clamp_goal(int32_t goal, uint16_t min_lim, uint16_t max_lim);

/* ---- gear ratio (vendor reg 37, fixed point x100) ----
 * Ratio N = x100/100; values <= 100 (including 0 = a record from before the
 * register existed) mean 1:1. */
float sts_gear_n(uint16_t x100);
/* As sts_speed_limit / sts_accel_limit, but the host register is in JOINT units, so
 * the motor-side limit is reg x n; a 0 register uses default_joint x n (the default
 * is joint-referenced when geared). Both capped at the motor ceiling. */
float sts_speed_limit_geared(uint16_t goal_speed_reg, float n, float default_joint, float ceiling);
float sts_accel_limit_geared(uint8_t accel_reg, float n, float default_joint, float ceiling);
/* Multi-turn restore: the absolute encoder count (16384 per motor rev) that has the
 * given 0..16383 angle and lies nearest saved_counts. Correct while the shaft moved
 * less than half a motor rev since saved_counts was recorded. */
int32_t sts_nearest_turn(int32_t saved_counts, uint16_t angle);
/* Rev base (multiple of 4096) so that j_raw - offset - base lands in [0,4096). */
int32_t sts_rev_base(int32_t j_raw, int32_t offset);

/* Present Load magnitude 0..1000 from following error, where `full_j` of
 * error = 1000 (100%). */
uint16_t sts_load_from_err(float err_j, float full_j);

#endif /* SERVO_UNITS_H */
