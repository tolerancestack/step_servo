/* golden_scenario.h — deterministic STS-path scenario hashed tick by tick.
 *
 * Uses ONLY the API that existed before the torque-test mode was added, so the
 * same file compiles against the pre-change core (saved copy) and the current one.
 * test_servo.c checks that the hash with Test_Mode = 0 equals the hash recorded
 * from the pre-change sources (GOLDEN_HASH), and that scrambling every test
 * parameter register (Test_Mode still 0) does not change it either.
 *
 * golden_run(2) = the same scenario with the t == 9000 Field_Damp write removed (damper never
 * enabled). The damped scenario's GOLDEN_HASH was RE-RECORDED ON PURPOSE (0x7968A047 -> 0x596CED4F)
 * after the damper's velocity estimate became an LS slope; variant 2 is the unchanged-since-the-
 * torque-test proof for everything outside the damper (its hash was recorded from the old code). */
#ifndef GOLDEN_SCENARIO_H
#define GOLDEN_SCENARIO_H
#include "../core/servo.h"
#include <math.h>
#include <string.h>

typedef struct { float shaft; float field0; int32_t steps, step0; bool en; } gold_plant_t;

static uint32_t gold_fnv(uint32_t h, uint32_t v)
{
    for (int i = 0; i < 4; i++) { h ^= (v >> (8 * i)) & 0xFFu; h *= 16777619u; }
    return h;
}

static void gold_w(servo_t *s, uint8_t addr, uint16_t v, int len)
{
    uint8_t b[2] = { (uint8_t)v, (uint8_t)(v >> 8) };
    (void)sts_ct_write(&s->ct, addr, b, (uint8_t)len);
}

/* < 0: firmware default. 0.030 = the pre-2026-11-21 default, which the recorded LEGACY hashes used. */
static float golden_lead_s = -1.0f;
/* < 0: firmware default for reg 73. 1 = the pre-playout linear mode, which the legacy hashes used. */
static int golden_interp = -1;
static uint32_t golden_run(int scramble)
{
    static servo_t s;
    servo_cfg_t cfg;
    servo_cfg_default(&cfg);
    if (golden_lead_s >= 0.0f) cfg.lead_s = golden_lead_s;
    if (golden_interp >= 0) cfg.stream_interp = (uint8_t)golden_interp;
    servo_init(&s, &cfg, NULL, NULL, NULL);
#ifdef GOLDEN_SCRAMBLE
    if (scramble == 1) {     /* every test parameter register away from its default; Test_Mode stays 0 */
        gold_w(&s, STS_REG_TEST_DELTA, 77, 2);   gold_w(&s, STS_REG_TEST_B, 900, 2);
        gold_w(&s, STS_REG_TEST_DMAX, 200, 2);   gold_w(&s, STS_REG_TEST_SPIN, 321, 2);
        gold_w(&s, STS_REG_TEST_VELMODE, 2, 1);  gold_w(&s, STS_REG_TEST_WIN, 9, 1);
        gold_w(&s, STS_REG_TEST_BURST, 8, 1);    gold_w(&s, STS_REG_TEST_FAST, 0, 1);
        gold_w(&s, STS_REG_ALIGN_STATUS, 2, 1);  gold_w(&s, STS_REG_ALIGN_SIGN, 2, 1);
        gold_w(&s, STS_REG_ALIGN_OFF, 345, 2);   gold_w(&s, STS_REG_OBS_G, 999, 2);
        gold_w(&s, STS_REG_OBS_L1, 33, 1);       gold_w(&s, STS_REG_OBS_L2, 44, 1);
        gold_w(&s, STS_REG_TEST_LP, 55, 1);      gold_w(&s, STS_REG_TEST_VABORT, 3, 1);
        gold_w(&s, STS_REG_TEST_TRAVEL, 50, 2);  gold_w(&s, STS_REG_TEST_DUR, 77, 2);
        gold_w(&s, STS_REG_CAP_THR, 9, 2);       gold_w(&s, STS_REG_CASC_KP, 11, 2);
        gold_w(&s, STS_REG_CASC_VMAX, 22, 2);    gold_w(&s, STS_REG_CASC_TARGET, 33, 2);
        gold_w(&s, STS_REG_CAP_CTL, 1, 1);       gold_w(&s, STS_REG_TEST_KS, 5, 2);
        gold_w(&s, STS_REG_TEST_STEP_MS, 9, 2);  gold_w(&s, STS_REG_CAP_DECIM, 1, 1);
        gold_w(&s, STS_REG_ID_AMP, 200, 1);      gold_w(&s, STS_REG_ID_F0, 77, 1);
        gold_w(&s, STS_REG_ID_F1, 5, 1);         gold_w(&s, STS_REG_ID_DECIM, 13, 1);
        gold_w(&s, STS_REG_ID_WIN, 3, 1);
        gold_w(&s, STS_REG_CAP_IDX, 16, 2);      /* fires the window hook */
    }
#else
    (void)scramble;
#endif
    gold_w(&s, STS_REG_LOCK, 0, 1);
    gold_w(&s, STS_REG_MOTOR_DIR, STS_MOTOR_DIR_FORWARD, 1);
    gold_w(&s, STS_REG_LOCK, 1, 1);
    gold_plant_t p = { .shaft = 1500.0f };
    uint32_t h = 2166136261u;
    for (uint32_t t = 0; t < 26000; t++) {
        /* host script (all through the control table, as a packet would) */
        if (t == 200)  gold_w(&s, STS_REG_TORQUE_ENABLE, 1, 1);
        if (t == 700)  gold_w(&s, STS_REG_GOAL_POSITION, 1700, 2);
        if (t == 2500) { gold_w(&s, STS_REG_GOAL_SPEED, 900, 2); gold_w(&s, STS_REG_ACCELERATION, 40, 1);
                         gold_w(&s, STS_REG_GOAL_POSITION, 1300, 2); }
        if (t >= 4000 && t < 8000 && t % 40 == 0)           /* streamed goals */
            gold_w(&s, STS_REG_GOAL_POSITION, (uint16_t)(1500 + (int)(150.0f * sinf((float)(t - 4000) * 0.004f))), 2);
        if (t == 9000 && scramble != 2) gold_w(&s, STS_REG_FIELD_DAMP, 70, 1);   /* variant 2: damper never enabled */
        if (t == 9500) gold_w(&s, STS_REG_GOAL_POSITION, 2600, 2);
        if (t == 12000) gold_w(&s, STS_REG_TORQUE_LIMIT, 400, 2);
        if (t == 12500) gold_w(&s, STS_REG_GOAL_POSITION, 900, 2);
        if (t == 15000) gold_w(&s, STS_REG_TORQUE_ENABLE, 0, 1);
        if (t == 15400) p.shaft += 120.0f;                    /* hand-turned while limp */
        if (t == 16000) gold_w(&s, STS_REG_TORQUE_ENABLE, 1, 1);
        if (t == 17000) gold_w(&s, STS_REG_POSITION_OFFSET, 100, 2) ;
        if (t == 18000) gold_w(&s, STS_REG_GOAL_POSITION, 1600, 2);
        if (t == 20000) gold_w(&s, STS_REG_MODE, 1, 1);
        if (t == 20400) gold_w(&s, STS_REG_GOAL_SPEED, 1500, 2);
        if (t == 22000) { gold_w(&s, STS_REG_MODE, 0, 1); gold_w(&s, STS_REG_GOAL_POSITION, 2000, 2); }
        servo_in_t in;
        memset(&in, 0, sizeof in);
        int32_t ci = (int32_t)floorf(p.shaft * 4.0f + 0.5f) % 16384;
        if (ci < 0) ci += 16384;
        in.enc_ok = !(t >= 6000 && t < 6003) && !(t >= 19000 && t < 19002);   /* CRC-failed frames */
        in.enc_angle = (uint16_t)ci;
        in.vsys_mv = (t >= 13000 && t < 13400) ? 3000 : 12000;               /* motor power sags */
        in.temp_c = 30;
        in.drv_ready = true;
        servo_out_t out;
        servo_tick(&s, &in, &out);
        if (out.enable && !p.en) { p.field0 = p.shaft; p.step0 = p.steps; }
        p.en = out.enable;
        p.steps += out.steps;
        if (p.en) p.shaft = p.field0 + (float)(p.steps - p.step0) * (4096.0f / (200.0f * (float)SERVO_USTEPS));
        h = gold_fnv(h, (uint32_t)out.steps);
        h = gold_fnv(h, (uint32_t)out.enable | ((uint32_t)out.irun_cs << 8) | ((uint32_t)out.fan << 16));
        for (uint8_t a = 40; a < 77; a++) h = gold_fnv(h, s.ct.mem[a]);
        h = gold_fnv(h, s.fault | ((uint32_t)s.status << 8));
    }
    return h;
}
#endif /* GOLDEN_SCENARIO_H */
