/* servo_units.c — see servo_units.h */
#include "servo_units.h"

uint32_t sts_baud_from_index(uint8_t idx)
{
    static const uint32_t map[] = { 1000000u, 500000u, 250000u, 128000u,
                                    115200u, 57600u, 38400u, 19200u };
    return idx < sizeof map / sizeof map[0] ? map[idx] : 0u;
}

float sts_speed_limit(uint16_t goal_speed_reg, float default_max, float ceiling)
{
    uint16_t mag = goal_speed_reg & 0x7FFFu;   /* sign bit irrelevant for a limit */
    if (mag == 0) return default_max;
    float v = (float)mag;
    return v < ceiling ? v : ceiling;
}

float sts_accel_limit(uint8_t accel_reg, float default_max, float ceiling)
{
    if (accel_reg == 0) return default_max;
    float a = (float)accel_reg * STS_ACCEL_UNIT;
    return a < ceiling ? a : ceiling;
}

float sts_gear_n(uint16_t x100)
{
    return x100 <= 100 ? 1.0f : (float)x100 / 100.0f;
}
float sts_speed_limit_geared(uint16_t goal_speed_reg, float n, float default_joint, float ceiling)
{
    uint16_t mag = goal_speed_reg & 0x7FFFu;
    float v = mag == 0 ? default_joint * n : (float)mag * n;
    return v < ceiling ? v : ceiling;
}
float sts_accel_limit_geared(uint8_t accel_reg, float n, float default_joint, float ceiling)
{
    float a = accel_reg == 0 ? default_joint * n : (float)accel_reg * STS_ACCEL_UNIT * n;
    return a < ceiling ? a : ceiling;
}
int32_t sts_nearest_turn(int32_t saved_counts, uint16_t angle)
{
    int32_t x = saved_counts - (int32_t)angle + 8192;    /* round to nearest: floor((d + half) / rev) */
    int32_t q = x / 16384;
    if (x < 0 && q * 16384 != x) q -= 1;
    return (int32_t)angle + q * 16384;
}
int32_t sts_clamp_goal(int32_t goal, uint16_t min_lim, uint16_t max_lim)
{
    if (min_lim == 0 && max_lim == 0) return goal;
    if (min_lim > max_lim) return goal;      /* nonsensical limits: ignore */
    if (goal < (int32_t)min_lim) return min_lim;
    if (goal > (int32_t)max_lim) return max_lim;
    return goal;
}

int32_t sts_rev_base(int32_t j_raw, int32_t offset)
{
    int32_t x = j_raw - offset;
    int32_t q = x / STS_POS_PER_REV;
    if (x < 0 && q * STS_POS_PER_REV != x) q -= 1;   /* floor division */
    return q * STS_POS_PER_REV;
}

uint16_t sts_load_from_err(float err_j, float full_j)
{
    if (full_j <= 0.0f) return 0;
    float e = err_j < 0.0f ? -err_j : err_j;
    float l = e / full_j * 1000.0f;
    if (l > 1000.0f) l = 1000.0f;
    return (uint16_t)(l + 0.5f);
}
