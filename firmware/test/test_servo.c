/* test_servo.c — host tests for the Phase-2 portable modules:
 * mt6701, tmc2209, servo_units, nvstore, motion, servo (end-to-end with a
 * simulated stepper + encoder plant). */
#include "../core/sts_protocol.h"
#include "../core/control_table.h"
#include "../core/dispatch.h"
#include "../core/mt6701.h"
#include "../core/tmc2209.h"
#include "../core/servo_units.h"
#include "../core/nvstore.h"
#include "../core/motion.h"
#include "../core/servo.h"
#define GOLDEN_SCRAMBLE 1
#include "golden_scenario.h"
#include "dyn_plant.h"
#include "stream_sim.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>

static int failures = 0, checks = 0;
#define CHECK(cond, msg) do {                               \
    checks++;                                               \
    if (!(cond)) { failures++; printf("FAIL: %s\n", msg); } \
    else         { printf("ok  : %s\n", msg); }             \
} while (0)

/* ------------------------------------------------------------ mt6701 */
static void test_mt6701(void)
{
    /* vectors from the Python CRC used on hardware (Mode 1 passed 12/12, 16/16) */
    struct { uint8_t b[3]; uint16_t ang; uint8_t st; } v[] = {
        {{0xC3, 0x80, 0x01}, 12512, 0},
        {{0xFF, 0xFC, 0x1F}, 16383, 0},
        {{0x08, 0x38, 0x32}, 526, 0},
        {{0x80, 0x00, 0xAF}, 8192, 2},
        {{0x01, 0x92, 0x26}, 100, 8},
    };
    bool all = true;
    for (size_t i = 0; i < sizeof v / sizeof v[0]; i++) {
        mt6701_frame_t f;
        bool ok = mt6701_decode(v[i].b, &f);
        all = all && ok && f.angle == v[i].ang && f.status == v[i].st;
    }
    CHECK(all, "mt6701: decode + CRC-6 matches hardware-verified vectors");

    mt6701_frame_t f;
    uint8_t bad[3] = {0xC3, 0x80, 0x02};
    CHECK(!mt6701_decode(bad, &f), "mt6701: corrupted CRC rejected");
    uint8_t ff[3] = {0xFF, 0xFF, 0xFF};
    mt6701_decode(ff, &f);
    CHECK(!mt6701_reading_ok(&f), "mt6701: floating MISO (0xFFFFFF, pulled up) not usable");
    uint8_t weak[3] = {0x80, 0x00, 0xAF};
    mt6701_decode(weak, &f);
    CHECK(f.crc_ok && !mt6701_reading_ok(&f), "mt6701: 'field too weak' status -> not usable");
    uint8_t lot[3] = {0x01, 0x92, 0x26};
    mt6701_decode(lot, &f);
    CHECK(f.crc_ok && !mt6701_reading_ok(&f), "mt6701: loss-of-track status -> not usable");
}

/* ------------------------------------------------------------ tmc2209 */
static void test_tmc(void)
{
    uint8_t r[4], w[8];
    tmc_build_read(r, 0, TMC_REG_IOIN);
    CHECK(r[0] == 0x05 && r[1] == 0 && r[2] == 0x06 && r[3] == 0x6F, "tmc: read IOIN datagram = 05 00 06 6F");
    tmc_build_write(w, 0, TMC_REG_GCONF, 0x140);
    CHECK(memcmp(w, "\x05\x00\x80\x00\x00\x01\x40\xF1", 8) == 0, "tmc: write GCONF=0x140 datagram matches bench");
    uint8_t rep[8] = {0x05, 0xFF, 0x06, 0x21, 0x00, 0x00, 0x41, 0xC6};
    uint32_t val = 0;
    CHECK(tmc_parse_reply(rep, TMC_REG_IOIN, &val) && val == 0x21000041, "tmc: parses real IOIN reply 0x21000041");
    rep[7] ^= 1;
    CHECK(!tmc_parse_reply(rep, TMC_REG_IOIN, &val), "tmc: bad reply CRC rejected");
    rep[7] ^= 1;
    CHECK(!tmc_parse_reply(rep, TMC_REG_GCONF, &val), "tmc: reply for wrong register rejected");
    CHECK(tmc_ihold_irun(4, 8, 2) == 0x00020804, "tmc: IHOLD_IRUN packing (bench value 0x20804)");

    CHECK(tmc_cs_from_ma(500, 110) == 8, "tmc: 0.50 A -> CS 8");
    CHECK(tmc_cs_from_ma(1000, 110) == 17, "tmc: 1.00 A -> CS 17");
    CHECK(tmc_cs_from_ma(1660, 110) == 29, "tmc: 1.66 A -> CS 29");
    CHECK(tmc_cs_from_ma(5000, 110) == 31, "tmc: over-range clamps to CS 31");
    uint32_t ma = tmc_ma_from_cs(17, 110);
    CHECK(ma >= 990 && ma <= 998, "tmc: CS 17 -> ~994 mA");
}

/* ------------------------------------------------------------ units */
static void test_units(void)
{
    CHECK(sts_baud_from_index(0) == 1000000 && sts_baud_from_index(5) == 57600
          && sts_baud_from_index(7) == 19200 && sts_baud_from_index(8) == 0,
          "units: lerobot baud index map");
    CHECK(sts_speed_limit(0, 6144.0f, 81920.0f) == 6144.0f, "units: Goal_Speed 0 = default max");
    CHECK(sts_speed_limit(1000, 6144.0f, 81920.0f) == 1000.0f, "units: Goal_Speed limits speed");
    CHECK(sts_speed_limit(20000, 1638.0f, 81920.0f) == 20000.0f,
          "units: Goal_Speed ABOVE the default is honoured (default is not a ceiling)");
    CHECK(sts_speed_limit(20000, 1638.0f, 8000.0f) == 8000.0f, "units: Goal_Speed capped at the ceiling");
    CHECK(sts_accel_limit(254, 4096.0f, 1e9f) == 25400.0f,
          "units: Acceleration 254 -> 25400 J/s^2 even above the 4096 default");
    CHECK(sts_accel_limit(0, 4096.0f, 1e9f) == 4096.0f, "units: Acceleration 0 = default");
    CHECK(sts_accel_limit(254, 4096.0f, 10000.0f) == 10000.0f, "units: Acceleration capped at the ceiling");
    CHECK(sts_clamp_goal(5000, 0, 4095) == 4095 && sts_clamp_goal(-3, 0, 4095) == 0,
          "units: goal clamped to angle limits");
    CHECK(sts_clamp_goal(5000, 0, 0) == 5000, "units: 0/0 limits = no clamp");
    CHECK(sts_rev_base(5000, 0) == 4096 && sts_rev_base(-1, 0) == -4096 && sts_rev_base(100, 200) == -4096,
          "units: revolution base uses floor division");
    CHECK(sts_load_from_err(20.48f, 20.48f) == 1000 && sts_load_from_err(-10.24f, 20.48f) == 500,
          "units: load from following error");
    CHECK(sts_gear_n(0) == 1.0f && sts_gear_n(100) == 1.0f && sts_gear_n(1000) == 10.0f && sts_gear_n(250) == 2.5f,
          "units: gear ratio x100 -> N (<= 100 and 0 mean 1:1)");
    CHECK(sts_speed_limit_geared(0, 10.0f, 800.0f, 81920.0f) == 8000.0f
          && sts_speed_limit_geared(500, 10.0f, 800.0f, 81920.0f) == 5000.0f
          && sts_speed_limit_geared(0x8000u | 500u, 10.0f, 800.0f, 81920.0f) == 5000.0f
          && sts_speed_limit_geared(20000, 10.0f, 800.0f, 81920.0f) == 81920.0f,
          "units: geared Goal_Speed is joint units/s (x N), default joint-referenced, capped at the ceiling");
    CHECK(sts_accel_limit_geared(0, 10.0f, 2540.0f, 1e9f) == 25400.0f
          && sts_accel_limit_geared(254, 10.0f, 2540.0f, 1e9f) == 254000.0f
          && sts_accel_limit_geared(254, 10.0f, 2540.0f, 100000.0f) == 100000.0f,
          "units: geared Acceleration is joint units/s^2 (x N), default 2540 joint, capped");
    CHECK(sts_nearest_turn(40000, 40000 % 16384) == 40000
          && sts_nearest_turn(40000, (40000 + 8000) % 16384) == 48000
          && sts_nearest_turn(40000, (40000 - 8000 + 16384) % 16384) == 32000
          && sts_nearest_turn(40000, (40000 + 8200) % 16384) == 40000 + 8200 - 16384
          && sts_nearest_turn(-5000, 16383 - 4999) == -5000 && sts_nearest_turn(16380, 3) == 16387
          && sts_nearest_turn(-3, 16383) == -1 && sts_nearest_turn(100, 16000) == -384,
          "units: nearest-turn restore (+-0.49/0.51 rev, negatives, wrap at 16383/0)");
}

/* ------------------------------------------------------------ nvstore */
typedef struct {
    uint8_t mem[2][NV_SECTOR];
    int     erases;
    int     cut_after_bytes;   /* <0 = no power cut; else program stops after N bytes */
} fakeflash_t;

static const uint8_t *ff_ptr(void *ctx, int s) { return ((fakeflash_t *)ctx)->mem[s]; }
static void ff_erase(void *ctx, int s) { fakeflash_t *f = ctx; memset(f->mem[s], 0xFF, NV_SECTOR); f->erases++; }
static void ff_prog(void *ctx, int s, uint32_t off, const uint8_t pg[NV_PAGE])
{
    fakeflash_t *f = ctx;
    uint32_t n = NV_PAGE;
    if (f->cut_after_bytes >= 0 && (uint32_t)f->cut_after_bytes < n) n = (uint32_t)f->cut_after_bytes;
    for (uint32_t i = 0; i < n; i++) f->mem[s][off + i] &= pg[i];   /* NOR: 1 -> 0 only */
}

static void test_nvstore(void)
{
    static fakeflash_t fl;
    memset(&fl, 0xFF, sizeof fl.mem);
    fl.erases = 0;
    fl.cut_after_bytes = -1;
    nv_flash_ops_t ops = { ff_ptr, ff_erase, ff_prog, &fl };

    uint8_t buf[40];
    CHECK(!nv_load(&ops, buf, sizeof buf, NULL), "nv: blank flash -> no record");

    uint8_t rec[40];
    uint32_t seq = 0;
    bool ok = true;
    for (int i = 0; i < 40; i++) {           /* 40 saves: wraps across both sectors */
        memset(rec, i, sizeof rec);
        ok = ok && nv_save(&ops, rec, sizeof rec);
        memset(buf, 0, sizeof buf);
        ok = ok && nv_load(&ops, buf, sizeof buf, &seq) && buf[0] == i && buf[39] == i;
    }
    CHECK(ok && seq == 40, "nv: 40 save/load cycles across sector wrap, newest always wins");
    CHECK(fl.erases >= 2, "nv: sectors were erased and reused");

    memset(rec, 0xAB, sizeof rec);
    fl.cut_after_bytes = 100;                 /* power cut mid-program */
    nv_save(&ops, rec, sizeof rec);
    fl.cut_after_bytes = -1;
    memset(buf, 0, sizeof buf);
    CHECK(nv_load(&ops, buf, sizeof buf, &seq) && buf[0] == 39 && seq == 40,
          "nv: torn write ignored, previous record survives");

    memset(rec, 0xCD, sizeof rec);
    nv_save(&ops, rec, sizeof rec);
    CHECK(nv_load(&ops, buf, sizeof buf, &seq) && buf[0] == 0xCD && seq == 41,
          "nv: next save after a torn write succeeds");
}

/* ------------------------------------------------------------ motion
 * The new motion core is a continuous closed-loop stepper servo: it reads the
 * rotor every tick and commands a bounded field-advance (load angle) that is a
 * function of the MEASURED error. A zero-inertia "shaft == field" plant is
 * therefore no longer a valid fixture — a load-angle law on an instantaneous
 * follower has discrete loop gain kp > 1 and is unconditionally unstable, which
 * is physical nonsense (a real rotor has inertia and integrates torque). So these
 * unit tests drive the core through a minimal INERTIAL rotor plant: the stepper
 * pulls the rotor with a sinusoidal torque-angle (one electrical cycle), with
 * velocity damping and an optional constant load torque (gravity). This is the
 * same physics as the arm_t plant below, lighter and well damped so the intent of
 * each original check (lands on target, speed limit, trapezoid time, slip detect,
 * static-load correction, no dither, velocity ramp, disabled anchors) is tested
 * on something the closed loop can actually servo. */
typedef struct {
    float th, w, f;        /* rotor J, J/s; physical field J */
    bool  enabled;
    float A, beta, load;   /* peak torque/inertia, damping, constant load torque (J/s^2) */
    float snap_j;          /* field offset at enable (0 = aligned) */
    float vfilt, jprev;    /* 25 ms velocity filter fed to the loop as vmeas */
    bool  vinit;
} mplant_t;

static float mplant_step(mplant_t *p, motion_t *m, float dt)
{
    const float cyc = m->cycle_j;
    /* feed the loop the measured rotor and the filtered velocity it damps on */
    if (!p->vinit) { p->vfilt = 0.0f; p->jprev = p->th; p->vinit = true; }
    float vinst = (p->th - p->jprev) / dt; p->jprev = p->th;
    p->vfilt += 0.02f * (vinst - p->vfilt);
    m->vmeas = p->vfilt;
    bool was_en = p->enabled;
    int32_t n = motion_tick(m, p->th);
    if (m->enabled && !was_en) p->f = p->th + p->snap_j;   /* field energises here on enable */
    p->enabled = m->enabled;
    if (p->enabled) p->f += (float)n * m->j_per_ustep;
    const int sub = 20; float h = dt / (float)sub;
    for (int i = 0; i < sub; i++) {
        float acc = p->enabled
            ? p->A * sinf(6.2831853f * (p->f - p->th) / cyc) - p->beta * p->w + p->load
            : -0.2f * p->w;
        p->w += acc * h; p->th += p->w * h;
    }
    return (float)n * m->j_per_ustep / dt;   /* commanded field speed this tick */
}

static void test_motion(void)
{
    motion_t m;
    const float jpu = 4096.0f / 1600.0f;
    const float dt = 0.0005f;
    motion_init(&m, dt, jpu, jpu * 32.0f);
    m.field_adv_max = 0.25f * jpu * 32.0f;   /* Torque_Limit = 1000 */
    motion_anchor(&m, 1000.0f);
    m.enabled = true;
    m.mode = MOTION_POSITION;
    m.vmax = 2.0f * 4096.0f;
    m.amax = 20.0f * 4096.0f;
    m.target = 1000.0f + 4096.0f;            /* one rev */

    /* strong, lightly-damped plant: terminal speed A/beta ~= 10000 J/s > vmax, so
     * the 2 rev/s speed limit is actually reachable and meaningful */
    mplant_t p = { .th = 1000.0f, .f = 1000.0f, .A = 2000000.0f, .beta = 200.0f };
    float vpeak = 0;
    int t;
    for (t = 0; t < 20000; t++) {
        mplant_step(&p, &m, dt);
        if (fabsf(p.w) > vpeak) vpeak = fabsf(p.w);   /* measure ROTOR speed */
        if (!motion_moving(&m) && t > 10) break;
    }
    /* let the rotor settle onto the final target */
    for (int k = 0; k < 2000; k++) mplant_step(&p, &m, dt);
    CHECK(fabsf(p.th - (1000.0f + 4096.0f)) <= jpu, "motion: 1-rev move lands within 1 microstep");
    CHECK(vpeak <= 2.0f * 4096.0f * 1.10f, "motion: speed limit respected");
    float t_s = t * 0.0005f;
    /* triangle-free trapezoid time: d/v + v/a = 0.5 + 0.1 = 0.6 s (+ settle) */
    CHECK(t_s > 0.55f && t_s < 0.75f, "motion: move time ~= trapezoid prediction (0.6 s)");
    CHECK(m.slips == 0, "motion: no false slip on an inertial plant");

    /* slip: rotor falls back one electrical cycle mid-move */
    motion_init(&m, dt, jpu, jpu * 32.0f);
    m.field_adv_max = 0.25f * jpu * 32.0f;
    motion_anchor(&m, 0.0f);
    m.enabled = true; m.vmax = 4096.0f; m.amax = 40960.0f; m.target = 4096.0f;
    p = (mplant_t){ .th = 0.0f, .f = 0.0f, .A = 2000000.0f, .beta = 200.0f };
    for (t = 0; t < 40000; t++) {
        if (t == 300) { p.th -= jpu * 32.0f; p.f -= jpu * 32.0f; }   /* one electrical cycle back */
        mplant_step(&p, &m, dt);
        if (!motion_moving(&m) && t > 400) break;
    }
    for (int k = 0; k < 2000; k++) mplant_step(&p, &m, dt);
    CHECK(m.slips == 1, "motion: slip of one electrical cycle detected once");
    CHECK(fabsf(p.th - 4096.0f) <= jpu, "motion: after slip, shaft still lands on target");

    /* static load: a constant load torque (gravity) holds the rotor off target;
     * the rest-only holding integrator must pull it back onto the goal. */
    motion_init(&m, dt, jpu, jpu * 32.0f);
    m.field_adv_max = 0.25f * jpu * 32.0f;
    motion_anchor(&m, 0.0f);
    m.enabled = true; m.target = 0.0f;
    p = (mplant_t){ .th = 0.0f, .f = 0.0f, .A = 2000000.0f, .beta = 200.0f, .load = -8000.0f };
    for (t = 0; t < 8000; t++) mplant_step(&p, &m, dt);
    CHECK(fabsf(p.th) <= jpu, "motion: integral correction pulls a lagging shaft onto target");
    CHECK(m.slips == 0, "motion: load lag is not mistaken for a slip");

    /* standstill between microsteps: no endless dither */
    motion_init(&m, dt, jpu, jpu * 32.0f);
    m.field_adv_max = 0.25f * jpu * 32.0f;
    motion_anchor(&m, 0.0f);
    m.enabled = true; m.target = 0.4f * jpu * 3.0f;      /* not on the microstep grid */
    p = (mplant_t){ .th = 0.0f, .f = 0.0f, .A = 2000000.0f, .beta = 200.0f };
    int changes = 0;
    for (t = 0; t < 4000; t++) {
        float vcmd = mplant_step(&p, &m, dt);
        if (t > 2000 && vcmd != 0.0f) changes++;
    }
    CHECK(changes == 0, "motion: holds still when the target is between microsteps (no dither)");

    /* velocity mode ramps to speed (the reference generator ramp) */
    motion_init(&m, dt, jpu, jpu * 32.0f);
    m.field_adv_max = 0.25f * jpu * 32.0f;
    motion_anchor(&m, 0.0f);
    m.enabled = true; m.mode = MOTION_VELOCITY; m.vmax = 8192.0f; m.amax = 40960.0f; m.vcmd = 2048.0f;
    p = (mplant_t){ .th = 0.0f, .f = 0.0f, .A = 2000000.0f, .beta = 200.0f };
    for (t = 0; t < 2000; t++) mplant_step(&p, &m, dt);
    CHECK(fabsf(m.v - 2048.0f) < 1.0f, "motion: velocity mode reaches commanded speed");

    /* disabled: anchors, emits nothing */
    m.enabled = false;
    CHECK(motion_tick(&m, 123.0f) == 0 && m.p == 123.0f, "motion: disabled -> no steps, tracks shaft");
}

/* ------------------------------------------------------------ servo end-to-end */
typedef struct {
    float   shaft_j;       /* true shaft position, J (unwrapped) */
    float   w;             /* rotor speed, J/s */
    int32_t steps;         /* steps the driver has received */
    float   field0;        /* field (shaft frame) when it was last aligned */
    int32_t step0;
    bool    enabled;
    bool    jammed;
    bool    enc_stuck;
    float   ring;          /* extra encoder-seen displacement, J (rotor ringing) */
    bool    inverted;      /* motor wired so +steps turn the shaft the encoder's negative way */
} plant_t;

/* Inertial rotor. The old "shaft == field" plant was an instantaneous follower;
 * the new closed-loop core (bounded load angle, encoder in the loop) is a
 * load-angle servo and a zero-inertia follower is both unphysical and loop-gain
 * unstable for it. The rotor now has inertia: the stepper pulls it with the same
 * sinusoidal torque-angle as arm_t, strong and well damped so it tracks tightly
 * (so the existing position/Moving/goal assertions keep their tolerances). An
 * inverted motor turns the encoder the opposite way to the emitted field steps. */
static void plant_apply(plant_t *p, const servo_out_t *o)
{
    const float jpu = SERVO_J_PER_USTEP, cyc = 4096.0f / 1600.0f * 32.0f, dt = 0.0005f;
    const float A = 800000.0f, beta = 120.0f;     /* terminal ~6600 J/s, well damped */
    float sgn = p->inverted ? -1.0f : 1.0f;
    if (o->enable && !p->enabled) {               /* field energises near the rotor on enable */
        p->field0 = sgn * p->shaft_j;
        p->step0 = p->steps;
    }
    p->enabled = o->enable;
    p->steps += o->steps;
    /* physical field in the shaft's own frame (undo the invert so torque pulls the
     * right way): f_shaft = sgn*(field0 + (steps-step0)*jpu) */
    float f_shaft = sgn * (p->field0 + (float)(p->steps - p->step0) * jpu);
    if (!p->enabled) { p->w *= 0.98f; return; }   /* limp: coast to rest, hand-turnable */
    if (p->jammed) { p->w = 0.0f; return; }        /* jam: rotor pinned */
    const int sub = 20; float h = dt / (float)sub;
    for (int i = 0; i < sub; i++) {
        float acc = A * sinf(6.2831853f * (f_shaft - p->shaft_j) / cyc) - beta * p->w;
        p->w += acc * h; p->shaft_j += p->w * h;
    }
}

static void plant_in(const plant_t *p, servo_in_t *in)
{
    float c = p->enc_stuck ? 0.0f : (p->shaft_j + p->ring) * 4.0f;
    int32_t ci = (int32_t)floorf(c + 0.5f);
    ci %= 16384; if (ci < 0) ci += 16384;
    in->enc_ok = true;
    in->enc_angle = (uint16_t)ci;
    in->vsys_mv = 12000;
    in->temp_c = 30;
    in->drv_ready = true;
    in->drv_status = 0;
}

static int g_step_changes;   /* ticks with nonzero steps in the last run */

static void run_ticks(servo_t *s, plant_t *p, int n)
{
    g_step_changes = 0;
    for (int i = 0; i < n; i++) {
        servo_in_t in; servo_out_t out;
        plant_in(p, &in);
        servo_tick(s, &in, &out);
        plant_apply(p, &out);
        if (out.steps) g_step_changes++;
    }
}

static size_t host_write(servo_t *s, uint8_t id, uint8_t addr, const uint8_t *d, uint8_t n, uint8_t *resp)
{
    sts_packet_t pkt;
    pkt.id = id; pkt.instruction = STS_INST_WRITE; pkt.param_count = (uint8_t)(n + 1);
    pkt.params[0] = addr; memcpy(&pkt.params[1], d, n);
    uint8_t slot;
    return servo_handle_packet(s, &pkt, resp, &slot);
}

static uint16_t host_read16(servo_t *s, uint8_t addr)
{
    return sts_ct_get_u16(&s->ct, addr);
}

static void test_servo(void)
{
    static servo_t s;
    servo_cfg_t cfg;
    servo_cfg_default(&cfg);
    servo_init(&s, &cfg, NULL, NULL, NULL);
    plant_t p = { .shaft_j = 1234.0f };
    uint8_t resp[STS_MAX_PACKET];

    run_ticks(&s, &p, 10);
    uint16_t pp = host_read16(&s, STS_REG_PRESENT_POSITION);
    CHECK(pp == 1234, "servo: Present_Position reports the encoder at boot");
    CHECK(sts_sign_mag_decode(host_read16(&s, STS_REG_GOAL_POSITION), 15) == 1234,
          "servo: boot sets Goal_Position = present (no jump on enable)");
    CHECK(s.ct.mem[STS_REG_TORQUE_ENABLE] == 0 && !p.enabled, "servo: boots limp");

    /* torque on without a goal: holds position */
    uint8_t one = 1;
    host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
    run_ticks(&s, &p, 1500);                       /* first enable runs the direction probe */
    CHECK(s.dir_known && s.dir == 1, "servo: direction probe -> +1 on a normal motor");
    CHECK(p.enabled && fabsf(p.shaft_j - 1234.0f) < 3.0f, "servo: torque on -> holds where it is");

    /* goal move: 1234 -> 3000 */
    uint8_t g[2]; sts_le_write16(g, sts_sign_mag_encode(3000, 15));
    host_write(&s, 1, STS_REG_GOAL_POSITION, g, 2, resp);
    run_ticks(&s, &p, 4);
    CHECK(s.ct.mem[STS_REG_MOVING] == 1, "servo: Moving = 1 during a move");
    run_ticks(&s, &p, 6000);
    pp = host_read16(&s, STS_REG_PRESENT_POSITION);
    CHECK(pp >= 2999 && pp <= 3001, "servo: reaches Goal_Position 3000");
    CHECK(s.ct.mem[STS_REG_MOVING] == 0, "servo: Moving = 0 when settled");

    /* plan finished but the rotor is physically kicked and rings: Moving must stay
     * 1 until the shaft is actually still (bench 2026-11-07), then clear. On the
     * inertial plant we inject a real velocity kick and let the closed loop ring it
     * down (rather than faking an encoder-only oscillation, which the loop would
     * read as a disturbance to drive). */
    p.w += 800.0f;                                 /* a shove on the rotor */
    run_ticks(&s, &p, 20);
    CHECK(s.ct.mem[STS_REG_MOVING] == 1, "servo: Moving stays 1 while the shaft rings after the plan ends");
    run_ticks(&s, &p, 1500);
    CHECK(s.ct.mem[STS_REG_MOVING] == 0, "servo: Moving clears once the shaft is still");
    run_ticks(&s, &p, 2000);
    CHECK(g_step_changes == 0, "servo: no stepping while holding a settled goal");
    CHECK(s.ct.mem[STS_REG_PRESENT_VOLTAGE] == 120, "servo: Present_Voltage = 12.0 V");

    /* goal clamp: min/max limits respected (limits are EEPROM: unlock first) */
    uint8_t zero = 0;
    host_write(&s, 1, STS_REG_LOCK, &zero, 1, resp);
    uint8_t lim[2]; sts_le_write16(lim, 3500);
    host_write(&s, 1, STS_REG_MAX_ANGLE_LIMIT, lim, 2, resp);
    sts_le_write16(g, sts_sign_mag_encode(4000, 15));
    host_write(&s, 1, STS_REG_GOAL_POSITION, g, 2, resp);
    run_ticks(&s, &p, 6000);
    pp = host_read16(&s, STS_REG_PRESENT_POSITION);
    CHECK(pp >= 3499 && pp <= 3501, "servo: goal beyond Max_Angle_Limit stops at the limit");

    /* torque off: limp; rotate by hand past a rev boundary; torque on: no spin-back */
    host_write(&s, 1, STS_REG_TORQUE_ENABLE, &zero, 1, resp);
    run_ticks(&s, &p, 10);
    CHECK(!p.enabled, "servo: torque off -> driver disabled");
    p.shaft_j += 1000.0f;                    /* hand-turn: 3500 -> 4500 = wraps to 404 */
    run_ticks(&s, &p, 10);
    pp = host_read16(&s, STS_REG_PRESENT_POSITION);
    CHECK(pp == 404, "servo: Present_Position wraps across 4096 while limp");
    float before = p.shaft_j;
    host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
    run_ticks(&s, &p, 2000);
    CHECK(fabsf(p.shaft_j - before) < 3.0f, "servo: re-enable after hand-turn holds (no full-rev spin back)");

    /* jam the joint: repeated slips -> stall fault, torque drops */
    sts_le_write16(g, sts_sign_mag_encode(2000, 15));
    host_write(&s, 1, STS_REG_GOAL_POSITION, g, 2, resp);
    p.jammed = true;
    run_ticks(&s, &p, 4000);
    CHECK((s.fault & SERVO_FAULT_STALL) != 0, "servo: jammed joint -> stall fault");
    CHECK(s.ct.mem[STS_REG_TORQUE_ENABLE] == 0 && !p.enabled, "servo: stall fault drops torque");
    CHECK(s.ct.mem[STS_REG_SERVO_STATUS] & SERVO_ST_OVERLOAD, "servo: Servo_Status overload bit set");

    /* un-jam, re-enable clears the fault and the move completes */
    p.jammed = false;
    host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
    sts_le_write16(g, sts_sign_mag_encode(2000, 15));
    host_write(&s, 1, STS_REG_GOAL_POSITION, g, 2, resp);
    run_ticks(&s, &p, 8000);
    pp = host_read16(&s, STS_REG_PRESENT_POSITION);
    CHECK(s.fault == 0 && pp >= 1999 && pp <= 2001, "servo: torque re-enable clears fault; move completes");

    /* encoder stuck at one value while the motor turns: runaway is bounded */
    sts_le_write16(g, sts_sign_mag_encode(500, 15));
    host_write(&s, 1, STS_REG_GOAL_POSITION, g, 2, resp);
    p.enc_stuck = true;
    float start = p.shaft_j;
    run_ticks(&s, &p, 8000);
    CHECK((s.fault & SERVO_FAULT_STALL) && !p.enabled, "servo: stuck encoder -> fault, torque off");
    CHECK(fabsf(p.shaft_j - start) < 1500.0f, "servo: stuck-encoder runaway bounded (< 1/3 rev)");
    p.enc_stuck = false;

    /* SYNC_READ queue position */
    sts_packet_t pkt;
    uint8_t sr[] = { STS_REG_PRESENT_POSITION, 2, 4, 7, 1, 9 };
    pkt.id = STS_BROADCAST_ID; pkt.instruction = STS_INST_SYNC_READ; pkt.param_count = sizeof sr;
    memcpy(pkt.params, sr, sizeof sr);
    uint8_t slot = 99;
    size_t n = servo_handle_packet(&s, &pkt, resp, &slot);
    CHECK(n > 0 && slot == 2, "servo: SYNC_READ answers with queue slot 2 (third in list)");

    /* low VSYS (USB only) -> torque request does not drive the motor */
    servo_init(&s, &cfg, NULL, NULL, NULL);
    plant_t q = { .shaft_j = 100.0f };
    host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
    for (int i = 0; i < 200; i++) {
        servo_in_t in; servo_out_t out;
        plant_in(&q, &in);
        in.vsys_mv = 4800;
        servo_tick(&s, &in, &out);
        plant_apply(&q, &out);
    }
    CHECK(!q.enabled, "servo: no motor power (VSYS 4.8 V) -> driver stays off");

    /* host keeps streaming goals during the outage; power returns -> hold, no swing */
    q.shaft_j = 100.0f;
    uint8_t far[2]; sts_le_write16(far, sts_sign_mag_encode(3000, 15));
    host_write(&s, 1, STS_REG_GOAL_POSITION, far, 2, resp);
    for (int i = 0; i < 200; i++) {
        servo_in_t in; servo_out_t out;
        plant_in(&q, &in); in.vsys_mv = 4800;
        servo_tick(&s, &in, &out); plant_apply(&q, &out);
    }
    run_ticks(&s, &q, 3000);                       /* 12 V back (plant_in = 12 V) */
    CHECK(q.enabled && fabsf(q.shaft_j - 100.0f) < 3.0f,
          "servo: motor power returns with torque on -> holds, ignores the stale goal");

    /* EEPROM overlay keeps identity registers */
    uint8_t ee[40];
    memset(ee, 0, sizeof ee);
    ee[STS_REG_ID] = 2;
    servo_apply_eeprom(&s, ee, sizeof ee);
    CHECK(sts_ct_id(&s.ct) == 2 && sts_ct_get_u16(&s.ct, STS_REG_MODEL_NUMBER) == 777,
          "servo: EEPROM overlay applies ID, keeps Model_Number 777");
}

/* Direction probe: a motor whose coils make +steps turn the shaft the encoder's
 * negative way (bench 2026-11-07, arm shoulder) must be detected on the first
 * enable and then behave normally; a jammed joint must not be guessed. */
static void test_direction(void)
{
    static servo_t s;
    servo_cfg_t cfg;
    servo_cfg_default(&cfg);
    servo_init(&s, &cfg, NULL, NULL, NULL);
    plant_t p = { .shaft_j = 2000.0f, .inverted = true };
    uint8_t resp[STS_MAX_PACKET], one = 1, zero = 0, g[2];
    run_ticks(&s, &p, 10);
    host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
    run_ticks(&s, &p, 400);
    CHECK(s.ct.mem[STS_REG_MOVING] == 1, "dir: Moving = 1 while the probe runs");
    run_ticks(&s, &p, 1100);
    CHECK(s.dir_known && s.dir == -1, "dir: inverted motor detected (dir = -1)");
    CHECK(fabsf(p.shaft_j - 2000.0f) < 3.0f, "dir: probe returns the shaft to where it started");
    sts_le_write16(g, sts_sign_mag_encode(3000, 15));
    host_write(&s, 1, STS_REG_GOAL_POSITION, g, 2, resp);
    run_ticks(&s, &p, 6000);
    uint16_t pp = host_read16(&s, STS_REG_PRESENT_POSITION);
    CHECK(pp >= 2999 && pp <= 3001 && s.fault == 0 && s.mo.slips == 0,
          "dir: inverted motor reaches the goal, no slips, no fault");
    /* re-enable: no second probe */
    host_write(&s, 1, STS_REG_TORQUE_ENABLE, &zero, 1, resp);
    run_ticks(&s, &p, 10);
    host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
    run_ticks(&s, &p, 5);
    CHECK(s.probe_t == 0, "dir: known direction -> no probe on re-enable");

    /* jammed during the probe: inconclusive, direction stays unknown */
    servo_init(&s, &cfg, NULL, NULL, NULL);
    plant_t q = { .shaft_j = 1000.0f, .jammed = true };
    run_ticks(&s, &q, 10);
    host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
    run_ticks(&s, &q, 1300);
    CHECK(!s.dir_known && s.probe_t == 0, "dir: jammed joint -> probe inconclusive, not guessed");
}

/* Stored direction (vendor reg 39): calibration writes it once; then no probe
 * runs on enable, and a stall fault doesn't throw it away (bench 2026-11-08: the
 * shoulder probe read -1 on a +1 motor while the arm rang on its coupling). */
static void test_stored_dir(void)
{
    static servo_t s;
    servo_cfg_t cfg;
    servo_cfg_default(&cfg);
    servo_init(&s, &cfg, NULL, NULL, NULL);
    plant_t p = { .shaft_j = 2000.0f, .inverted = true };
    uint8_t resp[STS_MAX_PACKET], one = 1, zero = 0, rev = STS_MOTOR_DIR_REVERSE, unk = 0, g[2];
    run_ticks(&s, &p, 10);
    CHECK(s.ct.mem[STS_REG_MOTOR_DIR] == STS_MOTOR_DIR_UNKNOWN, "sdir: defaults to unknown");
    host_write(&s, 1, STS_REG_LOCK, &zero, 1, resp);
    host_write(&s, 1, STS_REG_MOTOR_DIR, &rev, 1, resp);
    run_ticks(&s, &p, 2);
    CHECK(s.dir_stored && s.dir == -1 && s.dir_known, "sdir: REVERSE applied while limp");
    host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
    run_ticks(&s, &p, 5);
    CHECK(s.probe_t == 0, "sdir: stored direction -> no probe on enable");
    sts_le_write16(g, sts_sign_mag_encode(3000, 15));
    host_write(&s, 1, STS_REG_GOAL_POSITION, g, 2, resp);
    run_ticks(&s, &p, 6000);
    uint16_t pp = host_read16(&s, STS_REG_PRESENT_POSITION);
    CHECK(pp >= 2999 && pp <= 3001 && s.mo.slips == 0, "sdir: inverted motor with stored REVERSE reaches goal");

    p.jammed = true;                                   /* stall fault keeps the stored dir */
    sts_le_write16(g, sts_sign_mag_encode(2000, 15));
    host_write(&s, 1, STS_REG_GOAL_POSITION, g, 2, resp);
    run_ticks(&s, &p, 4000);
    CHECK((s.fault & SERVO_FAULT_STALL) && s.dir_known && s.dir == -1, "sdir: stall fault keeps the stored direction");
    p.jammed = false;
    host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
    run_ticks(&s, &p, 5);
    CHECK(s.probe_t == 0 && s.fault == 0, "sdir: re-enable after stall: fault cleared, still no probe");

    host_write(&s, 1, STS_REG_TORQUE_ENABLE, &zero, 1, resp);
    run_ticks(&s, &p, 10);
    host_write(&s, 1, STS_REG_MOTOR_DIR, &unk, 1, resp);
    run_ticks(&s, &p, 2);
    CHECK(!s.dir_stored && !s.dir_known, "sdir: clearing the register -> direction unknown again");
    host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
    run_ticks(&s, &p, 1500);
    CHECK(s.dir == -1 && s.ct.mem[STS_REG_PROBE_RESULT] == STS_MOTOR_DIR_REVERSE,
          "sdir: probe runs again and publishes REVERSE in reg 71");

    /* writing a stored dir while torque is on waits until limp */
    servo_init(&s, &cfg, NULL, NULL, NULL);
    plant_t q = { .shaft_j = 1000.0f };
    uint8_t fwd = STS_MOTOR_DIR_FORWARD;
    run_ticks(&s, &q, 10);
    host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
    run_ticks(&s, &q, 1500);                           /* probe -> +1 */
    host_write(&s, 1, STS_REG_LOCK, &zero, 1, resp);
    host_write(&s, 1, STS_REG_MOTOR_DIR, &rev, 1, resp); /* wrong on purpose, while running */
    run_ticks(&s, &q, 50);
    CHECK(s.dir == 1 && !s.dir_stored, "sdir: not applied while torque is on");
    host_write(&s, 1, STS_REG_TORQUE_ENABLE, &zero, 1, resp);
    run_ticks(&s, &q, 5);
    CHECK(s.dir == -1 && s.dir_stored, "sdir: applied once limp");
    host_write(&s, 1, STS_REG_MOTOR_DIR, &fwd, 1, resp);
    run_ticks(&s, &q, 2);
    CHECK(s.dir == 1, "sdir: FORWARD applied");
}

/* ------------------------------------------------------------ inertial arm plant
 * The ideal plant (shaft == field) can't show what happened on the arm
 * 2026-11-07: hold at the start position, the closed loop threw the arm at ~3x
 * the speed limit, it slipped, and it coasted on at ~650 counts/s after torque
 * off. This plant has inertia: the stepper pulls the rotor toward the field with
 * a sinusoidal torque (period = one electrical cycle), plus velocity damping
 * while energized (back-EMF / chopper) and almost none when unpowered.
 *   A    = peak torque / inertia, J/s^2 (arm can't accelerate faster than this)
 *   beta = damping / inertia while energized, 1/s
 * On enable the field comes up where the driver's microstep counter happens to
 * be, not where the rotor is: snap_j models that offset (bench: 7..26 counts). */
typedef struct {
    float th, w;            /* shaft J, J/s */
    float f;                /* physical field position, J */
    bool  enabled;
    float A, beta, snap_j;
    float load;             /* constant load torque (gravity), J/s^2; 0 = none */
    float vmax_seen;        /* largest |w| while energized */
} arm_t;

static void arm_in(const arm_t *a, servo_in_t *in)
{
    int32_t ci = (int32_t)floorf(a->th * 4.0f + 0.5f) % 16384;
    if (ci < 0) ci += 16384;
    in->enc_ok = true; in->enc_angle = (uint16_t)ci;
    in->vsys_mv = 12000; in->temp_c = 30; in->drv_ready = true; in->drv_status = 0;
}

static void arm_apply(arm_t *a, const servo_out_t *o, float dt)
{
    const float cyc = 4096.0f / 1600.0f * 32.0f;
    if (o->enable && !a->enabled) a->f = a->th + a->snap_j;
    a->enabled = o->enable;
    if (a->enabled) a->f += (float)o->steps * SERVO_J_PER_USTEP;
    const int sub = 20;
    float h = dt / (float)sub;
    for (int i = 0; i < sub; i++) {
        float acc = a->enabled
            ? a->A * sinf(6.2831853f * (a->f - a->th) / cyc) - a->beta * a->w + a->load
            : -0.2f * a->w + a->load;                        /* coasts (+ gravity) when limp */
        a->w += acc * h;
        a->th += a->w * h;
    }
}

/* Hold, then the same moves as the bench test, on one arm parameter set. */
static bool arm_run(float A, float beta, bool verbose)
{
    static servo_t s;
    servo_cfg_t cfg;
    servo_cfg_default(&cfg);
    servo_init(&s, &cfg, NULL, NULL, NULL);
    s.dir_known = true;                                      /* direction probe tested elsewhere */
    arm_t a = { .th = 3000.0f, .A = A, .beta = beta, .snap_j = -25.0f };
    uint8_t resp[STS_MAX_PACKET], one = 1, g[2], sp[2];
    servo_in_t in; servo_out_t out;
    for (int i = 0; i < 10; i++) { arm_in(&a, &in); servo_tick(&s, &in, &out); arm_apply(&a, &out, cfg.tick_s); }
    sts_le_write16(sp, 200);                                 /* Goal_Speed 200 counts/s, as on the bench */
    host_write(&s, 1, STS_REG_GOAL_SPEED, sp, 2, resp);
    host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);

    float worst_hold = 0.0f, worst_err = 0.0f;
    const float goals[] = { 3000, 3114, 3000, 2886, 3000 };
    for (unsigned k = 0; k < sizeof goals / sizeof goals[0]; k++) {
        sts_le_write16(g, sts_sign_mag_encode((int32_t)goals[k], 15));
        host_write(&s, 1, STS_REG_GOAL_POSITION, g, 2, resp);
        for (int i = 0; i < 4000; i++) {                     /* 2 s per leg */
            arm_in(&a, &in); servo_tick(&s, &in, &out); arm_apply(&a, &out, cfg.tick_s);
            if (k == 0) { float e = fabsf(a.th - 3000.0f); if (e > worst_hold) worst_hold = e; }
            /* peak speed once the loop runs (the enable snap itself is physics, not control) */
            if ((k > 0 || i > 400) && a.enabled && fabsf(a.w) > a.vmax_seen) a.vmax_seen = fabsf(a.w);
        }
        float e = fabsf(a.th - goals[k]);
        if (e > worst_err) worst_err = e;
    }
    bool ok = s.fault == 0 && s.mo.slips == 0 && worst_err < 3.0f && worst_hold < 35.0f
              && a.vmax_seen < 400.0f;
    if (verbose || !ok)
        printf("    arm A=%6.0f beta=%5.0f: fault=0x%X slips=%lu end-error %.1f hold-excursion %.1f "
               "peak speed %.0f J/s %s\n", A, beta, s.fault, (unsigned long)s.mo.slips, worst_err,
               worst_hold, a.vmax_seen, ok ? "ok" : "FAIL");
    return ok;
}

/* ------------------------------------------------------------ compliant coupling
 * The arm_t plant above is rigid: the encoder-read shaft IS the arm. The real
 * shoulder is not. Topology (bench 2026-11-07, confirmed from project docs):
 *
 *     field f --(stepper torque-angle)--> motor rotor thm  [THE ENCODER READS thm]
 *     thm --(flex coupling: spring k, damping c)--> arm tha  [the mass that swings]
 *
 * So the encoder is on the MOTOR side of the spring. The arm resonates on the
 * coupling at f_res = (1/2pi) sqrt(k/Ja); that reflects a torque back onto the
 * motor, perturbing what the encoder sees — attenuated, not direct. This is the
 * plant the continuous corrector ran away on. We reproduce it here so the A/B is
 * honest instead of from memory.
 *
 *   Jm   motor-rotor inertia (J units: accel = torque/J, torque in J/s^2 * Jm)
 *   Ja   arm inertia
 *   Km   stepper torque-angle gain: accel-of-rotor per J of (f - thm), shaped
 *        sinusoidally over one electrical cycle (same as arm_t)
 *   k    coupling stiffness: arm accel per J of (thm - tha)
 *   c    coupling damping: arm accel per (J/s) of (wm - wa)
 * f_res = sqrt(k)/2pi.  k = (2 pi f_res)^2 gives a target resonance. */
typedef struct {
    float thm, wm;     /* motor rotor (encoder reads this), J and J/s */
    float tha, wa;     /* arm, J and J/s */
    float f;           /* physical field position, J */
    bool  enabled;
    float Jm, Ja, Km, k, c, snap_j;
    float wm_peak, wa_peak;
} coupler_t;

static void coupler_in(const coupler_t *a, servo_in_t *in)
{
    int32_t ci = (int32_t)floorf(a->thm * 4.0f + 0.5f) % 16384;   /* ENCODER = motor side */
    if (ci < 0) ci += 16384;
    in->enc_ok = true; in->enc_angle = (uint16_t)ci;
    in->vsys_mv = 12000; in->temp_c = 30; in->drv_ready = true; in->drv_status = 0;
}

static void coupler_apply(coupler_t *a, const servo_out_t *o, float dt)
{
    const float cyc = 4096.0f / 1600.0f * 32.0f;
    if (o->enable && !a->enabled) a->f = a->thm + a->snap_j;
    a->enabled = o->enable;
    if (a->enabled) a->f += (float)o->steps * SERVO_J_PER_USTEP;
    /* Stiff spring at kHz-scale step rates: integrate finely and semi-implicitly
     * (update velocity from current position, then position from new velocity) so
     * the oscillator is energy-stable rather than diverging as forward Euler does. */
    const int sub = 200;
    float h = dt / (float)sub;
    for (int i = 0; i < sub; i++) {
        /* spring+damper torque (per-unit so accel = torque / inertia directly).
         * tt = k_phys*(thm-tha) + c_phys*(wm-wa); here k,c already fold in the
         * spring constant, and we split the reaction between the two inertias. */
        float tt = a->k * (a->thm - a->tha) + a->c * (a->wm - a->wa);
        float motor = a->enabled
            ? a->Km * sinf(6.2831853f * (a->f - a->thm) / cyc)
            : -0.2f * a->wm;                                 /* coast when limp */
        float accm = motor - tt / a->Jm;                     /* spring pulls motor toward arm */
        float acca = tt / a->Ja;                             /* and arm toward motor */
        a->wm += accm * h; a->thm += a->wm * h;              /* semi-implicit: pos uses new vel */
        a->wa += acca * h; a->tha += a->wa * h;
    }
    if (a->enabled) {
        if (fabsf(a->wm) > a->wm_peak) a->wm_peak = fabsf(a->wm);
        if (fabsf(a->wa) > a->wa_peak) a->wa_peak = fabsf(a->wa);
    }
}

/* Run hold + the bench move sequence on the compliant plant with a given loop
 * mode. Returns false if it faulted, slipped, or the motor ran away. */
static bool coupler_run(bool corr_in_motion, float f_res_hz, bool verbose)
{
    static servo_t s;
    servo_cfg_t cfg;
    servo_cfg_default(&cfg);
    servo_init(&s, &cfg, NULL, NULL, NULL);
    s.dir_known = true;
    s.mo.corr_in_motion = corr_in_motion;     /* the A/B knob */

    /* Arm resonates at f_res on the spring: (k/Ja) = (2 pi f_res)^2, so
     * k_phys = Ja * w^2. Damping ratio zeta ~= 0.08 (lightly damped, as a bare
     * flex coupling is): c_phys = 2*zeta*sqrt(k_phys*Ja). */
    const float Jm = 1.0f, Ja = 8.0f, zeta = 0.08f;
    float w = 6.2831853f * f_res_hz;
    float k_phys = Ja * w * w;
    float c_phys = 2.0f * zeta * sqrtf(k_phys * Ja);
    coupler_t a = { .thm = 3000.0f, .tha = 3000.0f,
                    .Jm = Jm, .Ja = Ja,       /* arm much heavier than the rotor */
                    .Km = 60000.0f,           /* ~15 rev/s^2 pull-in, mid of the arm grid */
                    .k = k_phys, .c = c_phys,
                    .snap_j = -25.0f };
    uint8_t resp[STS_MAX_PACKET], one = 1, g[2], sp[2];
    servo_in_t in; servo_out_t out;
    for (int i = 0; i < 10; i++) { coupler_in(&a, &in); servo_tick(&s, &in, &out); coupler_apply(&a, &out, cfg.tick_s); }
    sts_le_write16(sp, 200);
    host_write(&s, 1, STS_REG_GOAL_SPEED, sp, 2, resp);
    host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);

    float worst_hold = 0.0f, worst_err = 0.0f;
    const float goals[] = { 3000, 3114, 3000, 2886, 3000 };
    for (unsigned k = 0; k < sizeof goals / sizeof goals[0]; k++) {
        sts_le_write16(g, sts_sign_mag_encode((int32_t)goals[k], 15));
        host_write(&s, 1, STS_REG_GOAL_POSITION, g, 2, resp);
        for (int i = 0; i < 4000; i++) {
            coupler_in(&a, &in); servo_tick(&s, &in, &out); coupler_apply(&a, &out, cfg.tick_s);
            if (k == 0 && i > 200) { float e = fabsf(a.tha - 3000.0f); if (e > worst_hold) worst_hold = e; }
        }
        float e = fabsf(a.tha - goals[k]);
        if (e > worst_err) worst_err = e;
    }
    /* "Survives" = no slip, no fault, and the arm actually settles near each goal.
     * The motor-side peak speed is the spring reaction during a move (it is on the
     * stiff side of the coupling), not a control runaway — a runaway shows up as a
     * stall fault or a slip, which the firmware's own supervisor catches. */
    bool ok = s.fault == 0 && s.mo.slips == 0 && worst_err < 30.0f;
    if (verbose)
        printf("    coupler f_res=%.1fHz corr_in_motion=%d: fault=0x%X slips=%lu end-err %.1fJ (%.1f deg) "
               "hold-swing %.1fJ (%.1f deg) peak motor %.0f arm %.0f J/s %s\n",
               f_res_hz, corr_in_motion, s.fault, (unsigned long)s.mo.slips,
               worst_err, worst_err * 360.0f / 4096.0f,
               worst_hold, worst_hold * 360.0f / 4096.0f, a.wm_peak, a.wa_peak,
               ok ? "settles" : "FAIL");
    return ok;
}

/* ------------------------------------------------------------ streamed goals
 * Teleop / LeRobot write Goal_Position at ~40 Hz. Stream a smooth joint motion
 * (sine, 120 counts amplitude, 2.5 s period -> ~300 counts/s peak) into the
 * inertial-arm plant with +-6 ms timing jitter and one 120 ms host stall, with the
 * bench settings (Goal_Speed 600, Acceleration 30 = 3000 counts/s^2). Measure the
 * effective delay (best-fit shift of the shaft vs the true path), the residual
 * position error after removing it, the shaft speed ripple, slips, and overshoot
 * past the last goal once the stream stops. */
typedef struct { float delay_ms, resid, ripple, overshoot; uint32_t slips; uint8_t fault; } stream_res_t;

static float sgoal(float t)  { return 3000.0f + 120.0f * sinf(6.2831853f * t / 2.5f); }
static float sgoald(float t) { return 120.0f * 6.2831853f / 2.5f * cosf(6.2831853f * t / 2.5f); }

static stream_res_t stream_run(bool interp, float lead_s)
{
    enum { N = 7 * 2000 };
    static float th[N], w[N];
    static servo_t s;
    servo_cfg_t cfg;
    servo_cfg_default(&cfg);
    cfg.stream_interp = interp;
    cfg.lead_s = lead_s;
    servo_init(&s, &cfg, NULL, NULL, NULL);
    s.dir_known = true;
    arm_t a = { .th = 3000.0f, .A = 60000.0f, .beta = 0.003f * 60000.0f, .snap_j = 0.0f };
    uint8_t resp[STS_MAX_PACKET], one = 1, g[2], sp[2];
    servo_in_t in; servo_out_t out;
    for (int i = 0; i < 10; i++) { arm_in(&a, &in); servo_tick(&s, &in, &out); arm_apply(&a, &out, cfg.tick_s); }
    sts_le_write16(sp, 600);
    host_write(&s, 1, STS_REG_GOAL_SPEED, sp, 2, resp);
    uint8_t acc = 30;
    host_write(&s, 1, STS_REG_ACCELERATION, &acc, 1, resp);
    host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
    for (int i = 0; i < 1000; i++) { arm_in(&a, &in); servo_tick(&s, &in, &out); arm_apply(&a, &out, cfg.tick_s); }

    const float dt = cfg.tick_s;
    float next_send = 0.0f;
    uint32_t lcg = 12345u;
    float last_goal = 3000.0f;
    for (int i = 0; i < N; i++) {
        float t = (float)i * dt;
        if (t < 6.0f && t >= next_send) {                   /* host sends a goal */
            last_goal = sgoal(t);
            sts_le_write16(g, sts_sign_mag_encode((int32_t)lroundf(last_goal), 15));
            host_write(&s, 1, STS_REG_GOAL_POSITION, g, 2, resp);
            lcg = lcg * 1103515245u + 12345u;
            float jitter = ((float)((lcg >> 16) % 1201u) - 600.0f) * 1e-5f;   /* +-6 ms */
            next_send = t + 0.025f + jitter;
            if (t >= 3.0f && t < 3.03f) next_send = t + 0.120f;              /* one host stall */
        }
        arm_in(&a, &in); servo_tick(&s, &in, &out); arm_apply(&a, &out, dt);
        th[i] = a.th; w[i] = a.w;
    }
    stream_res_t r = { 0 };
    float best = 1e9f;
    for (int lag = 0; lag <= 300; lag += 2) {               /* 0..150 ms */
        double se = 0; int n = 0;
        for (int i = 2000; i < 12000; i++) {
            float e = th[i] - sgoal((float)(i - lag) * dt);
            se += (double)e * e; n++;
        }
        float rms = (float)sqrt(se / n);
        if (rms < best) { best = rms; r.delay_ms = (float)lag * 0.5f; }
    }
    r.resid = best;
    int lag = (int)(r.delay_ms * 2.0f);
    double sv = 0; int n = 0;
    for (int i = 2000; i < 12000; i++) {
        if (i >= 6000 && i < 6600) continue;                /* skip the stall: that's a deliberate hitch */
        float e = w[i] - sgoald((float)(i - lag) * dt);
        sv += (double)e * e; n++;
    }
    r.ripple = (float)sqrt(sv / n);
    float os = 0.0f, dir = sgoald(6.0f) > 0 ? 1.0f : -1.0f;
    for (int i = 12000; i < N; i++) {
        float e = (th[i] - last_goal) * dir;
        if (e > os) os = e;
    }
    r.overshoot = os;
    r.slips = s.mo.slips;
    r.fault = s.fault;
    return r;
}


/* 10:1 geared motor, bare output (bench 2026-11-21): a light rotor on the magnetic
 * spring (~100 Hz, ident), moving well above the old 0.4 rev/s default. The 30 ms field
 * lead used to exceed the 1/4-cycle clamp above ~700 J/s and pin the field at full
 * forward torque relative to the rotor: the shaft ran to ~14000-20000 J/s and the
 * stall watchdog cut it. Returns peak speed while energized, overshoot, and the fault. */
typedef struct { float vpk, over; uint8_t fault; uint32_t slips; } geared_res_t;
static geared_res_t geared_run(float lead_s, int goal_speed, uint8_t accel)
{
    static servo_t s;
    servo_cfg_t cfg;
    servo_cfg_default(&cfg);
    cfg.lead_s = lead_s;
    servo_init(&s, &cfg, NULL, NULL, NULL);
    s.dir_known = true;
    arm_t a = { .th = 300.0f, .A = 5.0e6f, .beta = 50.0f, .snap_j = 0.0f };
    uint8_t resp[STS_MAX_PACKET], one = 1, g[2], sp[2];
    servo_in_t in; servo_out_t out;
    for (int i = 0; i < 10; i++) { arm_in(&a, &in); servo_tick(&s, &in, &out); arm_apply(&a, &out, cfg.tick_s); }
    sts_le_write16(sp, (uint16_t)goal_speed);
    host_write(&s, 1, STS_REG_GOAL_SPEED, sp, 2, resp);
    host_write(&s, 1, STS_REG_ACCELERATION, &accel, 1, resp);
    host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
    for (int i = 0; i < 1000; i++) { arm_in(&a, &in); servo_tick(&s, &in, &out); arm_apply(&a, &out, cfg.tick_s); }
    sts_le_write16(g, sts_sign_mag_encode(1500, 15));
    host_write(&s, 1, STS_REG_GOAL_POSITION, g, 2, resp);
    geared_res_t r = { 0 };
    for (int i = 0; i < 4000; i++) {
        arm_in(&a, &in); servo_tick(&s, &in, &out); arm_apply(&a, &out, cfg.tick_s);
        if (a.enabled && fabsf(a.w) > r.vpk) r.vpk = fabsf(a.w);
        if (a.th - 1500.0f > r.over) r.over = a.th - 1500.0f;
        if (a.th > 3500.0f || a.th < -1500.0f) break;         /* clearly gone */
    }
    r.fault = s.fault; r.slips = s.mo.slips;
    return r;
}
static void test_geared(void)
{
    servo_cfg_t dc; servo_cfg_default(&dc);
    CHECK(dc.lead_s == 0.0f, "geared: field lead defaults OFF");
    geared_res_t def = geared_run(dc.lead_s, 4000, 100);
    geared_res_t ld = geared_run(0.030f, 4000, 100);
    printf("  --- 10:1 geared bare motor, 300->1500 at Goal_Speed 4000 / Accel 100 ---\n");
    printf("    default (lead 0): peak %6.0f J/s  overshoot %5.1f  fault 0x%X slips %lu\n",
           def.vpk, def.over, def.fault, (unsigned long)def.slips);
    printf("    lead 30 ms      : peak %6.0f J/s  overshoot %5.1f  fault 0x%X slips %lu\n",
           ld.vpk, ld.over, ld.fault, (unsigned long)ld.slips);
    CHECK(def.vpk > 3000.0f, "geared: Goal_Speed 4000 is honoured (not capped at the 1638 default)");
    CHECK(def.vpk < 5200.0f && def.over < 10.0f && def.fault == 0,
          "geared: default config, no runaway, overshoot < 10 counts, no fault");
    CHECK(ld.vpk < 5200.0f && ld.over < 20.0f && ld.fault == 0,
          "geared: 30 ms lead is bounded, no runaway (was 14000-20000 J/s on the bench)");
}
static void test_stream(void)
{
    stream_res_t old = stream_run(false, 0.0f), mid = stream_run(true, 0.0f);
    servo_cfg_t dc; servo_cfg_default(&dc);
    (void)dc;
    stream_res_t neu = stream_run(true, 0.030f);   /* lead is opt-in now (default 0); test the 30 ms it was tuned at */
    printf("  --- streamed goals, 40 Hz +-6 ms jitter, one 120 ms stall (inertial arm) ---\n");
    const struct { const char *n; stream_res_t *r; } rows[] = {
        { "old follower           ", &old }, { "interpolation, no lead ", &mid }, { "interpolation + lead   ", &neu } };
    for (unsigned k = 0; k < 3; k++)
        printf("    %s delay %5.1f ms  resid %5.2f  speed ripple %6.1f counts/s  overshoot %4.1f  slips %lu fault 0x%X\n",
               rows[k].n, rows[k].r->delay_ms, rows[k].r->resid, rows[k].r->ripple, rows[k].r->overshoot,
               (unsigned long)rows[k].r->slips, rows[k].r->fault);
    float lead_delay_lo = 1e9f, lead_delay_hi = 0.0f;
    for (float ls = 0.010f; ls < 0.0451f; ls += 0.005f) {
        stream_res_t r = stream_run(true, ls);
        if (r.delay_ms < lead_delay_lo) lead_delay_lo = r.delay_ms;
        if (r.delay_ms > lead_delay_hi) lead_delay_hi = r.delay_ms;
        printf("      lead %2.0f ms: delay %5.1f ms  resid %4.2f  ripple %5.1f  overshoot %4.1f  slips %lu\n",
               ls * 1000.0f, r.delay_ms, r.resid, r.ripple, r.overshoot, (unsigned long)r.slips);
    }
    /* Field lead (the kff_v velocity feed-forward) removes load-angle delay: more
     * lead => less delay, and the lead meaningfully beats the no-lead case. The new
     * closed loop already tracks far tighter than the old follower (resid ~0.77 vs
     * ~1.95, delay 34 vs 72 ms), so there is less load-angle delay for the lead to
     * remove than the old open-loop-field follower had — the feed-forward mechanism
     * is still clearly effective (delay falls monotonically across the lead sweep
     * and neu beats both the no-lead interp case and the old follower). */
    CHECK(lead_delay_lo < lead_delay_hi - 5.0f && neu.delay_ms < mid.delay_ms - 3.0f
          && neu.delay_ms < old.delay_ms - 20.0f,
          "stream: field lead removes load-angle delay (and the loop tracks tighter than the old follower)");
    CHECK(neu.slips == 0 && neu.fault == 0, "stream: new follower: no slips, no fault");
    CHECK(neu.ripple < old.ripple, "stream: new follower has less speed ripple than the old one");
    /* The stream stops dead at ~240 counts/s here. With feed-forward the plan reaches
     * the last goal still moving and has to brake past it: v^2/2a ~ 10 counts at
     * Acceleration 30 is the ceiling; ~4 counts (0.35 deg) is what it costs. */
    CHECK(neu.overshoot < 6.0f, "stream: overshoot past the last goal after an abrupt stop < 6 counts");
}


/* ------------------------------------------------------------ jitter-buffered playout (reg 73 = 2)
 * Host timing from the 2026-11-22 bench: goals ~25 ms apart, sd 6 ms, stalls of 120 and 182 ms.
 * Path: +-140 counts at 6 s/lap (peak 147 counts/s, the bench elbow circle), 1 count goal
 * quantisation. Both host kinds (see stream_sim.h). Numbers and tables: STREAM_PLAYOUT.md. */
static ss_out_t pl_case(uint8_t mode, float hz, bool jit, bool tb, int plant, bool stamps)
{
    ss_in_t in = { .mode = mode, .rate_hz = hz, .jitter = jit, .sd_ms = 6.0f, .stalls = true, .time_based = tb,
                   .amp = 280.0f, .period_s = 6.0f, .dur_s = 13.5f, .plant = plant, .stamps = stamps };
    return ss_run(&in);
}
/* tick-by-tick run of a few goals on the stiff plant; returns a hash of the steps emitted and keeps the extremes */
typedef struct { uint32_t h; float max_dtgt, max_vff, final_err; bool streaming_seen, streaming_end; float vff_end; uint32_t slips; uint8_t fault; } pl_trace_t;
static pl_trace_t pl_trace(uint8_t mode, int kind)
{
    static servo_t s;
    servo_cfg_t cfg; servo_cfg_default(&cfg);
    cfg.stream_interp = mode;
    servo_init(&s, &cfg, NULL, NULL, NULL);
    s.dir_known = true;
    ss_plant_t a = { .th = 3000.0f, .A = 2000000.0f, .beta = 200.0f };
    servo_in_t in; servo_out_t out;
    memset(&in, 0, sizeof in);
    pl_trace_t r; memset(&r, 0, sizeof r);
    r.h = 2166136261u;
    for (int i = 0; i < 10; i++) { ss_plant_in(&a, &in); servo_tick(&s, &in, &out); ss_plant_apply(&a, &out, cfg.tick_s); }
    ss_w(&s, STS_REG_GOAL_SPEED, 600, 2);
    ss_w(&s, STS_REG_ACCELERATION, 30, 1);
    ss_w(&s, STS_REG_TORQUE_ENABLE, 1, 1);
    float last = 3000.0f, prev_t = 3000.0f;
    bool was_streaming = false;
    int n = 12000;
    for (int i = 0; i < n; i++) {
        if (kind == 0) {                       /* lone goals: 300 ms and more apart (beyond the stream window) */
            if (i == 2000) { last = 3100.0f; ss_w(&s, STS_REG_GOAL_POSITION, 3100, 2); }
            if (i == 5000) { last = 3020.0f; ss_w(&s, STS_REG_GOAL_POSITION, 3020, 2); }
        } else if (kind == 1) {                /* stream start from rest, 25 ms apart, 2 counts each (80 counts/s), 40 goals */
            if (i >= 2000 && i < 4000 && (i - 2000) % 50 == 0) {
                last = 3000.0f + 2.0f * (float)(1 + (i - 2000) / 50);
                ss_w(&s, STS_REG_GOAL_POSITION, sts_sign_mag_encode((int32_t)last, 15), 2);
            }
        }
        ss_plant_in(&a, &in); servo_tick(&s, &in, &out); ss_plant_apply(&a, &out, cfg.tick_s);
        r.h = (r.h ^ (uint32_t)out.steps) * 16777619u;
        r.h = (r.h ^ (uint32_t)out.enable) * 16777619u;
        if (s.streaming) r.streaming_seen = true;
        float dt_ = fabsf(s.mo.target - prev_t);
        if (s.streaming && was_streaming && dt_ > r.max_dtgt) r.max_dtgt = dt_;   /* while streaming only: a lone goal / the stream's end move the target by plan-and-stop */
        was_streaming = s.streaming;
        prev_t = s.mo.target;
        if (fabsf(s.mo.vff) > r.max_vff) r.max_vff = fabsf(s.mo.vff);
    }
    r.streaming_end = s.streaming;
    r.vff_end = s.mo.vff;
    r.final_err = fabsf(a.th - last);
    r.slips = s.mo.slips; r.fault = s.fault;
    return r;
}
static void test_playout(void)
{
    printf("  --- jitter-buffered playout vs linear segments (plant: stiff/geared; 280-count sine, 6 s) ---\n");
    printf("    case                    mode  tgt-vrip sh-vrip sh-jerk  tgt-vpk  stall+v  delay(sh)  overshoot\n");
    struct { const char *n; float hz; bool jit, tb; } sc[] = {
        { "steady 40 Hz", 40, false, true }, { "jitter 40 Hz time-based", 40, true, true }, { "jitter 40 Hz index-based", 40, true, false },
        { "jitter 15 Hz time-based", 15, true, true }, { "jitter 15 Hz index-based", 15, true, false } };
    ss_out_t L[5], P[5], Pd[5];
    bool clean = true;
    for (unsigned k = 0; k < 5; k++) {
        L[k] = pl_case(1, sc[k].hz, sc[k].jit, sc[k].tb, 1, false);
        P[k] = pl_case(2, sc[k].hz, sc[k].jit, sc[k].tb, 1, false);
        Pd[k] = pl_case(2, sc[k].hz, sc[k].jit, sc[k].tb, 0, false);
        const ss_out_t *rr[2] = { &L[k], &P[k] };
        for (int m = 0; m < 2; m++)
            printf("    %-24s  %d   %6.1f  %6.1f  %7.0f  %6.0f  %6.0f  %6.0f ms  %5.1f\n", sc[k].n, m + 1, rr[m]->tgt_vrip, rr[m]->shaft_vrip,
                   rr[m]->shaft_jrip, rr[m]->tgt_vpeak, rr[m]->stall_over, rr[m]->shaft_delay_ms, rr[m]->overshoot);
        clean = clean && P[k].slips == 0 && P[k].fault == 0 && Pd[k].slips == 0 && Pd[k].fault == 0;
    }
    CHECK(clean, "playout: no slips and no fault in any host-timing case, on both plants");
    CHECK(P[0].shaft_vrip < 0.6f * L[0].shaft_vrip && P[0].tgt_vrip < 0.6f * L[0].tgt_vrip,
          "playout: steady 40 Hz goals: target and shaft speed ripple < 0.6 x the linear-segment ripple (goal quantisation alone)");
    CHECK(P[1].shaft_vrip < 0.8f * L[1].shaft_vrip && P[1].tgt_vrip < 0.75f * L[1].tgt_vrip,
          "playout: jittered 40 Hz, time-based host: shaft ripple < 0.8 x, target ripple < 0.75 x linear");
    CHECK(P[2].shaft_vrip < 0.45f * L[2].shaft_vrip && P[2].tgt_vrip < 0.4f * L[2].tgt_vrip,
          "playout: jittered 40 Hz, index-based host: shaft ripple < 0.45 x, target ripple < 0.4 x linear");
    CHECK(P[4].tgt_vrip < 0.3f * L[4].tgt_vrip && P[4].shaft_vrip < 0.6f * L[4].shaft_vrip,
          "playout: jittered 15 Hz, index-based host: target ripple < 0.3 x, shaft ripple < 0.6 x linear");
    CHECK(P[1].shaft_jrip < 0.6f * L[1].shaft_jrip && P[2].shaft_jrip < 0.6f * L[2].shaft_jrip && P[3].shaft_jrip < 0.8f * L[3].shaft_jrip,
          "playout: shaft jerk (rms, 10 ms differences) well below linear segments at 40 Hz and 15 Hz");
    bool dly = true;
    for (unsigned k = 0; k < 5; k++) {
        dly = dly && P[k].shaft_delay_ms <= L[k].shaft_delay_ms + 3.0f && Pd[k].shaft_delay_ms <= 100.0f
              && P[k].shaft_delay_ms <= (sc[k].hz > 20.0f ? 40.0f : 100.0f);
    }
    CHECK(dly, "playout: added delay bounded: shaft delay <= linear + 3 ms, <= 40 ms at 40 Hz, <= 100 ms at 15 Hz (direct-drive arm too)");
    bool lurch = true;
    for (unsigned k = 1; k < 5; k++)
        lurch = lurch && P[k].tgt_vpeak < 1.6f * 147.0f && P[k].stall_over < 0.65f * L[k].stall_over;
    CHECK(lurch && L[1].tgt_vpeak > 400.0f,
          "playout: no lurch after a stall: feed-forward peak < 1.6 x the path's peak speed (linear segments hit the 600 cap), post-stall excess speed < 0.65 x linear");
    CHECK(P[1].overshoot < 9.0f && P[2].overshoot < 9.0f && P[4].overshoot < 9.0f,
          "playout: stream stopped dead at peak speed: overshoot past the last goal < 9 counts (cost of the coast; linear: 3-6)");
    ss_out_t Ps = pl_case(2, 40.0f, true, true, 1, true);
    CHECK(Ps.tgt_vrip < 0.75f * P[1].tgt_vrip && Ps.slips == 0 && Ps.fault == 0,
          "playout + Stream_Stamp, time-based host, jittered 40 Hz: target ripple < 0.75 x the arrival-timed playout");
    ss_out_t Pi = pl_case(2, 40.0f, true, false, 1, true);
    CHECK(Pi.tgt_vrip < 1.5f * P[2].tgt_vrip && Pi.shaft_delay_ms < 40.0f && Pi.fault == 0,
          "playout + Stream_Stamp, index-based host: no worse than unstamped (ripple < 1.5 x, delay < 40 ms)");
    /* lone goals and mode mapping */
    pl_trace_t t0 = pl_trace(0, 0), t1 = pl_trace(1, 0), t2 = pl_trace(2, 0);
    CHECK(t1.h == t2.h && t0.h == t1.h && !t2.streaming_seen && t2.final_err < 3.0f,
          "playout: lone goals (> 200 ms apart) are plan-and-stop exactly as before: tick-for-tick identical output in modes 0, 1, 2");
    pl_trace_t s2 = pl_trace(2, 1), s1 = pl_trace(1, 1), s0 = pl_trace(0, 1);
    CHECK(s2.streaming_seen && s1.streaming_seen && !s0.streaming_seen, "playout: reg 73 = 0 never streams; 1 and 2 do");
    printf("    start from rest: max |d target| %.3f J/tick, max |vff| %.1f J/s, slips %lu fault 0x%X (linear: %.3f, %.1f)\n", s2.max_dtgt, s2.max_vff, (unsigned long)s2.slips, s2.fault, s1.max_dtgt, s1.max_vff);
    CHECK(s2.max_dtgt < 0.15f && s2.max_vff < 1.3f * 80.0f + 40.0f && s2.fault == 0 && s2.slips == 0,
          "playout: stream start from rest: target moves continuously (< 0.15 J/tick = 300 J/s per tick), feed-forward <= 1.3 x the stream speed + 40");
    CHECK(!s2.streaming_end && s2.vff_end == 0.0f && s2.final_err < 3.0f,
          "playout: stream end: the stream is dropped after the window, feed-forward is exactly 0 and the shaft is on the last goal (< 3 counts)");
    servo_cfg_t dc; servo_cfg_default(&dc);
    static servo_t sd; servo_init(&sd, &dc, NULL, NULL, NULL);
    CHECK(sd.ct.mem[STS_REG_STREAM_INTERP] == 2 && sd.ct.mem[STS_REG_STREAM_STAMP] == 0 && sd.ct.mem[STS_REG_STREAM_STAMP + 1] == 0,
          "playout: reg 73 powers up as 2 (jitter-buffered playout, so stock hosts get it) and Stream_Stamp (236) as 0");
}
/* a goal the firmware sets itself while streaming drops the stream; the first goal after an enable is never streamed */
static void test_playout_drop(void)
{
    static servo_t s;
    servo_cfg_t cfg; servo_cfg_default(&cfg);
    cfg.stream_interp = 2;
    servo_init(&s, &cfg, NULL, NULL, NULL);
    s.dir_known = true;
    ss_plant_t a = { .th = 3000.0f, .A = 2000000.0f, .beta = 200.0f };
    servo_in_t in; servo_out_t out;
    memset(&in, 0, sizeof in);
    for (int i = 0; i < 10; i++) { ss_plant_in(&a, &in); servo_tick(&s, &in, &out); ss_plant_apply(&a, &out, cfg.tick_s); }
    ss_w(&s, STS_REG_TORQUE_ENABLE, 1, 1);
    for (int i = 0; i < 1500; i++) { ss_plant_in(&a, &in); servo_tick(&s, &in, &out); ss_plant_apply(&a, &out, cfg.tick_s); }
    bool streaming = false;
    for (int g = 0; g < 12; g++) {
        ss_w(&s, STS_REG_GOAL_POSITION, sts_sign_mag_encode(3000 + 3 * g, 15), 2);
        for (int i = 0; i < 50; i++) { ss_plant_in(&a, &in); servo_tick(&s, &in, &out); ss_plant_apply(&a, &out, cfg.tick_s); }
        if (g == 8) streaming = s.streaming;
    }
    CHECK(streaming, "playout drop: streaming while 25 ms goals arrive");
    ss_w(&s, STS_REG_LOCK, 0, 1);
    ss_w(&s, STS_REG_POSITION_OFFSET, 40, 2);                    /* moves the goal under the stream */
    ss_plant_in(&a, &in); servo_tick(&s, &in, &out); ss_plant_apply(&a, &out, cfg.tick_s);
    CHECK(!s.streaming, "playout drop: a firmware-side goal change (Homing_Offset) drops the stream");
    ss_w(&s, STS_REG_TORQUE_ENABLE, 0, 1);
    for (int i = 0; i < 200; i++) { ss_plant_in(&a, &in); servo_tick(&s, &in, &out); ss_plant_apply(&a, &out, cfg.tick_s); }
    ss_w(&s, STS_REG_TORQUE_ENABLE, 1, 1);
    for (int i = 0; i < 400; i++) { ss_plant_in(&a, &in); servo_tick(&s, &in, &out); ss_plant_apply(&a, &out, cfg.tick_s); }
    ss_w(&s, STS_REG_GOAL_POSITION, sts_sign_mag_encode(3010, 15), 2);
    ss_plant_in(&a, &in); servo_tick(&s, &in, &out); ss_plant_apply(&a, &out, cfg.tick_s);
    CHECK(!s.streaming, "playout drop: the first goal after a torque enable is a lone goal, never streamed");
}
static void test_coupler(void)
{
    printf("  --- compliant-coupling A/B (shoulder resonance 1.3-2.3 Hz) ---\n");
    /* Shipping loop (at-rest correction only) must survive the resonance. */
    bool rest_18 = coupler_run(false, 1.8f, true);
    bool rest_13 = coupler_run(false, 1.3f, true);
    bool rest_23 = coupler_run(false, 2.3f, true);
    CHECK(rest_18 && rest_13 && rest_23,
          "coupler: shipping loop (at-rest only) survives the shoulder resonance");
    /* Continuous correction is the thing we suspect ran away. Record what it does
     * across the band — this is diagnostic, not a pass/fail gate on shipping fw. */
    bool cont_18 = coupler_run(true, 1.8f, true);
    bool cont_13 = coupler_run(true, 1.3f, true);
    bool cont_23 = coupler_run(true, 2.3f, true);
    printf("    continuous-correction verdict across 1.3/1.8/2.3 Hz: %s / %s / %s\n",
           cont_13 ? "ok" : "unstable", cont_18 ? "ok" : "unstable", cont_23 ? "ok" : "unstable");
}

static void test_arm(void)
{
    /* A (peak torque / inertia) from 5 to 40 rev/s^2. Damping is tied to the bench
     * measurement: during the direction probe the arm lagged the field by ~8 counts
     * at 205 counts/s, i.e. beta/A ~ 0.003 s (lag = beta*v*cycle/(2*pi*A)).
     * Cover 0.5x..1.5x of that. (2x is physically infeasible at 200 counts/s:
     * beta*v/A > 1 means the motor can't overcome its own damping, any loop slips.) */
    const float As[] = { 20000.0f, 60000.0f, 160000.0f };
    const float ratio[] = { 0.0015f, 0.003f, 0.0045f };
    int pass = 0, total = 0;
    for (unsigned i = 0; i < 3; i++)
        for (unsigned j = 0; j < 3; j++) {
            total++;
            if (arm_run(As[i], ratio[j] * As[i], false)) pass++;
        }
    printf("    arm grid: %d/%d parameter sets hold + move cleanly\n", pass, total);
    CHECK(pass == total, "arm: closed loop stable on an inertial arm (hold, +-114 moves, no slips)");
}

/* Homing_Offset (reg 31, sign-mag bit 11): Present = Actual - Offset (LeRobot's
 * convention, feetech.py _get_half_turn_homings). LeRobot writes it and reads
 * Present straight back, so the new value must be visible with NO tick between. */
static void test_homing(void)
{
    static servo_t s;
    servo_cfg_t cfg;
    servo_cfg_default(&cfg);
    servo_init(&s, &cfg, NULL, NULL, NULL);
    plant_t p = { .shaft_j = 3000.0f };
    uint8_t resp[STS_MAX_PACKET], zero = 0, one = 1, b[2];
    run_ticks(&s, &p, 10);
    host_write(&s, 1, STS_REG_LOCK, &zero, 1, resp);

    sts_le_write16(b, sts_sign_mag_encode(953, 11));         /* 3000 -> 2047 */
    host_write(&s, 1, STS_REG_POSITION_OFFSET, b, 2, resp);
    CHECK(host_read16(&s, STS_REG_PRESENT_POSITION) == 2047, "homing: +offset visible immediately (no tick)");
    run_ticks(&s, &p, 10);
    CHECK(host_read16(&s, STS_REG_PRESENT_POSITION) == 2047, "homing: +offset holds after ticks");

    sts_le_write16(b, sts_sign_mag_encode(-1448, 11));       /* 3000 -> 4448 -> wraps 352 */
    host_write(&s, 1, STS_REG_POSITION_OFFSET, b, 2, resp);
    CHECK(host_read16(&s, STS_REG_PRESENT_POSITION) == 352, "homing: -offset (sign bit 11) visible immediately");
    run_ticks(&s, &p, 10);
    CHECK(host_read16(&s, STS_REG_PRESENT_POSITION) == 352, "homing: -offset holds after ticks");

    /* goals are in the offset frame: goal 452 = +100 J of real shaft */
    host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
    run_ticks(&s, &p, 200);
    sts_le_write16(b, sts_sign_mag_encode(452, 15));
    host_write(&s, 1, STS_REG_GOAL_POSITION, b, 2, resp);
    run_ticks(&s, &p, 4000);
    CHECK(fabsf(p.shaft_j - 3100.0f) < 3.0f, "homing: goal is interpreted in the offset frame");
    uint16_t pp = host_read16(&s, STS_REG_PRESENT_POSITION);
    CHECK(pp >= 451 && pp <= 453, "homing: present reports the offset frame after a move");
}

/* ------------------------------------------------------------ zero-shift invariant
 * Rules the firmware out (or in) as the cause of an apparent joint-zero shift:
 * Present_Position must ALWAYS equal wrap4096(raw/4 - offset), whatever the
 * history: many revolutions, jumps near a half turn, CRC-failed frames, a
 * CRC-escaped garbage frame, offset rewrites. +-1 count is allowed for rounding
 * of raw/4 on negative unwrapped totals (not a shift). Also checks Raw_Angle (reg 75). */
static uint32_t inv_rng = 12345u;
static uint32_t inv_rand(void) { inv_rng = inv_rng * 1664525u + 1013904223u; return inv_rng >> 8; }
static void test_zero_invariant(void)
{
    static servo_t s;
    servo_cfg_t cfg;
    servo_cfg_default(&cfg);
    servo_init(&s, &cfg, NULL, NULL, NULL);
    uint8_t resp[STS_MAX_PACKET], zero = 0, b[2];
    servo_in_t in; servo_out_t o;
    memset(&in, 0, sizeof in);
    in.vsys_mv = 12000; in.temp_c = 30; in.drv_ready = true;
    host_write(&s, 1, STS_REG_LOCK, &zero, 1, resp);
    int32_t raw = 5000, offset = 0, worst = 0, raw_bad = 0;
    for (int t = 0; t < 200000; t++) {
        uint32_t r = inv_rand();
        int32_t step;
        if (r % 1000 == 0)      step = (int32_t)(inv_rand() % 16000) - 8000;   /* near-half-turn jump */
        else                    step = (int32_t)(inv_rand() % 401) - 200;      /* normal motion */
        raw = ((raw + step) % 16384 + 16384) % 16384;
        in.enc_ok = (r % 97) != 0;                                     /* CRC-failed frames */
        in.enc_angle = (uint16_t)raw;
        bool garbage = (r % 5003) == 0;                                 /* CRC-escaped bad frame */
        if (garbage) { in.enc_ok = true; in.enc_angle = (uint16_t)(inv_rand() % 16384); }
        servo_tick(&s, &in, &o);
        if (garbage) { in.enc_ok = true; in.enc_angle = (uint16_t)raw; servo_tick(&s, &in, &o); }
        if (r % 20011 == 0) {                                           /* host rewrites the offset */
            offset = (int32_t)(inv_rand() % 4095) - 2047;
            sts_le_write16(b, sts_sign_mag_encode(offset, 11));
            host_write(&s, 1, STS_REG_POSITION_OFFSET, b, 2, resp);
        }
        if (!in.enc_ok) continue;
        int32_t expect = (int32_t)lroundf((float)raw / 4.0f) - offset;
        expect = ((expect % 4096) + 4096) % 4096;
        int32_t got = (int32_t)host_read16(&s, STS_REG_PRESENT_POSITION);
        int32_t d = got - expect;
        if (d > 2048) d -= 4096;
        if (d < -2048) d += 4096;
        if (abs(d) > abs(worst)) worst = d;
        if (host_read16(&s, STS_REG_RAW_ANGLE) != (uint16_t)raw) raw_bad++;
    }
    printf("      zero invariant: worst |Present - (raw/4 - offset)| = %d counts\n", (int)worst);
    CHECK(abs(worst) <= 1, "zero invariant: Present == wrap4096(raw/4 - offset) +-1 through 200k randomized ticks");
    CHECK(raw_bad == 0, "zero invariant: Raw_Angle (reg 75) == last good encoder frame");
}

/* ------------------------------------------------------------ standstill plant
 * Reproduces the bench buzz of 2026-11-08 (BENCH_HOLD_BUZZ_2026-11-08.md). The
 * arm_t / coupler_t plants hide it because they carry heavy velocity damping
 * (beta=200), which a REAL stepper does not have near standstill: back-EMF (and
 * thus chopper damping) scales with speed, so at a hold the only passive torque
 * is weak detent/cogging. With almost no damping the quarter-cycle-authority PD,
 * when it never enters the at_rest deadband, slams the field +-1/4 cycle tick to
 * tick and the rotor rings on it -> the buzz (load pinned at +-1000, ~5 deg span,
 * untunable by P/D; only shrinking field authority quieted it on the bench).
 *
 *   th,w   rotor J and J/s (encoder reads th)
 *   f      microstep-quantized physical field (advances by o->steps * J_PER_USTEP)
 *   A      peak stepper torque / inertia, J/s^2
 *   det    detent torque amplitude / inertia, J/s^2 (pulls toward nearest full step)
 *   beta   residual damping, 1/s  (TINY at standstill, unlike arm_t) */
typedef struct {
    float th, w, f;
    bool  enabled;
    float A, det, beta, snap_j;
} still_t;

static void still_in(const still_t *a, servo_in_t *in)
{
    int32_t ci = (int32_t)floorf(a->th * 4.0f + 0.5f) % 16384;
    if (ci < 0) ci += 16384;
    in->enc_ok = true; in->enc_angle = (uint16_t)ci;
    in->vsys_mv = 12000; in->temp_c = 30; in->drv_ready = true; in->drv_status = 0;
}

static void still_apply(still_t *a, const servo_out_t *o, float dt)
{
    const float cyc = 4096.0f / 1600.0f * 32.0f;   /* electrical cycle = 4 full steps */
    const float fs  = 4096.0f / 1600.0f * 8.0f;    /* one full step in J */
    if (o->enable && !a->enabled) a->f = a->th + a->snap_j;
    a->enabled = o->enable;
    if (a->enabled) a->f += (float)o->steps * SERVO_J_PER_USTEP;
    const int sub = 20;
    float h = dt / (float)sub;
    for (int i = 0; i < sub; i++) {
        float drive = a->enabled ? a->A * sinf(6.2831853f * (a->f - a->th) / cyc) : 0.0f;
        float detent = -a->det * sinf(6.2831853f * a->th / fs);   /* pulls to nearest full step */
        float acc = drive + detent - a->beta * a->w;
        a->w += acc * h;
        a->th += a->w * h;
    }
}

/* ------------------------------------------------------------ closed-loop obligations
 * The brief's explicit new checks for the rewritten continuous closed-loop core,
 * reusing the inertial arm_t and compliant coupler_t plants. */
static void test_closed_loop(void)
{
    uint8_t resp[STS_MAX_PACKET], one = 1, g[2];
    servo_cfg_t cfg; servo_cfg_default(&cfg);
    servo_in_t in; servo_out_t out;

    /* (0) BENCH REGRESSION: quiet hold on a realistically-undamped standstill
     * plant at the DEFAULT gains (P=32 D=32 I=0). This failed on the as-flashed
     * 2026-11-08 firmware (load pinned at +-1000, span ~5 deg, audible buzz). A
     * correct hold settles: the loop stops commanding a sustained field swing, so
     * the commanded load angle (Present_Load) stays small and the rotor sits still
     * within ~1 full step of target. */
    {
        static servo_t s; servo_init(&s, &cfg, NULL, NULL, NULL); s.dir_known = true;
        /* A ~ bench motor at 1.0 A (full step ~0.12 N.m over rotor J), detent a few
         * percent of that, near-zero standstill damping. Goal between microsteps. */
        still_t a = { .th = 1000.3f, .A = 90000.0f, .det = 3000.0f, .beta = 3.0f, .snap_j = 0.0f };
        for (int i = 0; i < 10; i++) { still_in(&a, &in); servo_tick(&s, &in, &out); still_apply(&a, &out, cfg.tick_s); }
        host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
        sts_le_write16(g, sts_sign_mag_encode(1000, 15));
        host_write(&s, 1, STS_REG_GOAL_POSITION, g, 2, resp);
        for (int i = 0; i < 4000; i++) { still_in(&a, &in); servo_tick(&s, &in, &out); still_apply(&a, &out, cfg.tick_s); }
        /* measure the settled hold over 1 s */
        int steps_cmd = 0, sat = 0, n = 0; float th_min = 1e9f, th_max = -1e9f;
        for (int i = 0; i < 2000; i++) {
            still_in(&a, &in); servo_tick(&s, &in, &out); still_apply(&a, &out, cfg.tick_s);
            if (out.steps) steps_cmd++;
            int32_t load = s.mo.enabled ? (int32_t)(fabsf(s.mo.last_err) * 1000.0f / (4096.0f/1600.0f*8.0f)) : 0;
            if (load >= 900) sat++;
            if (a.th < th_min) th_min = a.th;
            if (a.th > th_max) th_max = a.th;
            n++;
        }
        float span = th_max - th_min;
        bool quiet = sat == 0 && span < 10.0f && fabsf(a.th - 1000.0f) < 8.0f && s.fault == 0;
        if (!quiet)
            printf("    standstill hold: steps_cmd=%d sat=%d/%d span=%.1fJ (%.2f deg) th_err=%.1f fault=0x%X\n",
                   steps_cmd, sat, n, span, span * 360.0f / 4096.0f, fabsf(a.th - 1000.0f), s.fault);
        CHECK(quiet, "closed-loop: quiet hold on an undamped standstill plant (no buzz, bench regression)");
    }

    /* (1) Hold without dither on the inertial arm, at a goal between microsteps:
     * once settled the loop emits no steps and the arm sits within ~1 count. */
    {
        static servo_t s; servo_init(&s, &cfg, NULL, NULL, NULL); s.dir_known = true;
        arm_t a = { .th = 3000.4f, .A = 2000000.0f, .beta = 200.0f, .snap_j = 0.0f };
        for (int i = 0; i < 10; i++) { arm_in(&a, &in); servo_tick(&s, &in, &out); arm_apply(&a, &out, cfg.tick_s); }
        host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
        int32_t gj = sts_sign_mag_encode(3000, 15);        /* 3000 is between microsteps */
        sts_le_write16(g, gj); host_write(&s, 1, STS_REG_GOAL_POSITION, g, 2, resp);
        for (int i = 0; i < 4000; i++) { arm_in(&a, &in); servo_tick(&s, &in, &out); arm_apply(&a, &out, cfg.tick_s); }
        int changes = 0;
        for (int i = 0; i < 4000; i++) {
            arm_in(&a, &in); servo_tick(&s, &in, &out); arm_apply(&a, &out, cfg.tick_s);
            if (out.steps) changes++;
        }
        CHECK(changes == 0 && fabsf(a.th - 3000.0f) < 2.6f,
              "closed-loop: holds a between-microsteps goal on the inertial arm with no dither");
    }

    /* (4) Torque-enable from an arbitrary rotor angle (the field energises offset
     * from the rotor by snap_j) must emit no large step burst and must settle. */
    {
        /* Offsets within the drive's torque authority (+-1/4 electrical cycle =
         * +-20.5 J). A field/rotor offset beyond ~1/4 cycle in the opposing
         * direction is not holdable by ANY quarter-cycle-clamped stepper servo
         * (torque there is zero or negative) and correctly faults as a loss of sync
         * (covered by the jam / stuck-encoder tests); within authority the loop must
         * settle with no commanded jump, which is what this gates. */
        const float snaps[] = { 7.0f, 26.0f, -20.0f };
        bool ok = true;
        for (unsigned k = 0; k < 3; k++) {
            static servo_t s; servo_init(&s, &cfg, NULL, NULL, NULL); s.dir_known = true;
            const float Jm = 1.0f, Ja = 8.0f, zeta = 0.08f, w = 6.2831853f * 1.8f;
            float kphys = Ja * w * w, cphys = 2.0f * zeta * sqrtf(kphys * Ja);
            coupler_t a = { .thm = 3000.0f, .tha = 3000.0f, .Jm = Jm, .Ja = Ja, .Km = 60000.0f,
                            .k = kphys, .c = cphys, .snap_j = snaps[k] };
            for (int i = 0; i < 10; i++) { coupler_in(&a, &in); servo_tick(&s, &in, &out); coupler_apply(&a, &out, cfg.tick_s); }
            host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
            int32_t maxburst = 0;
            for (int i = 0; i < 3000; i++) {
                coupler_in(&a, &in); servo_tick(&s, &in, &out); coupler_apply(&a, &out, cfg.tick_s);
                /* skip the settle/probe window; once the loop is live, no step this
                 * tick may command more than a couple of full steps of field jump */
                if (i > 200) { int32_t n = out.steps < 0 ? -out.steps : out.steps; if (n > maxburst) maxburst = n; }
            }
            bool leg = s.fault == 0 && s.mo.slips == 0 && maxburst <= 16        /* <= 2 full steps */
                       && fabsf(a.tha - 3000.0f) < 30.0f;
            if (!leg) printf("    enable-snap %.0f: fault=0x%X slips=%lu maxburst=%d arm_err=%.1f\n",
                             snaps[k], s.fault, (unsigned long)s.mo.slips, maxburst, fabsf(a.tha - 3000.0f));
            ok = ok && leg;
        }
        CHECK(ok, "closed-loop: torque-enable from an arbitrary rotor angle - no jump, settles, no slip");
    }

    /* (5) A long dropped-goal gap (beyond the stream window) degrades gracefully to
     * "go to the last goal and hold" - no slip, no fault, bounded overshoot. */
    {
        static servo_t s; servo_init(&s, &cfg, NULL, NULL, NULL); s.dir_known = true;
        arm_t a = { .th = 3000.0f, .A = 60000.0f, .beta = 180.0f, .snap_j = 0.0f };
        uint8_t sp[2];
        for (int i = 0; i < 10; i++) { arm_in(&a, &in); servo_tick(&s, &in, &out); arm_apply(&a, &out, cfg.tick_s); }
        sts_le_write16(sp, 600); host_write(&s, 1, STS_REG_GOAL_SPEED, sp, 2, resp);
        host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
        for (int i = 0; i < 1000; i++) { arm_in(&a, &in); servo_tick(&s, &in, &out); arm_apply(&a, &out, cfg.tick_s); }
        /* stream a few goals, then drop out for 300 ms (> STREAM_MAX_GAP) */
        float last = 3000.0f;
        for (int seg = 0; seg < 5; seg++) {
            last = 3000.0f + 40.0f * (float)seg;
            sts_le_write16(g, sts_sign_mag_encode((int32_t)last, 15));
            host_write(&s, 1, STS_REG_GOAL_POSITION, g, 2, resp);
            for (int i = 0; i < 50; i++) { arm_in(&a, &in); servo_tick(&s, &in, &out); arm_apply(&a, &out, cfg.tick_s); }
        }
        for (int i = 0; i < 2000; i++) { arm_in(&a, &in); servo_tick(&s, &in, &out); arm_apply(&a, &out, cfg.tick_s); }  /* 1 s gap, then hold */
        CHECK(s.fault == 0 && s.mo.slips == 0 && fabsf(a.th - last) < 8.0f,
              "closed-loop: a long dropped-goal gap degrades to hold-last-goal, no slip/fault, bounded");
    }

    /* (6) Present_Load reports the commanded load angle: nonzero while holding a
     * loaded (gravity-biased) arm, sign per the Feetech convention, ~0 unloaded. */
    {
        /* loaded: a constant load torque (gravity pulling the shaft in -) makes the
         * loop hold with a real + field lead => u>0 => last_err<0 => Present_Load
         * signed +. */
        static servo_t s; servo_init(&s, &cfg, NULL, NULL, NULL); s.dir_known = true;
        arm_t a = { .th = 3000.0f, .A = 2000000.0f, .beta = 200.0f, .snap_j = 0.0f, .load = -20000.0f };
        for (int i = 0; i < 10; i++) { arm_in(&a, &in); servo_tick(&s, &in, &out); arm_apply(&a, &out, cfg.tick_s); }
        host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
        sts_le_write16(g, sts_sign_mag_encode(3000, 15)); host_write(&s, 1, STS_REG_GOAL_POSITION, g, 2, resp);
        for (int i = 0; i < 8000; i++) { arm_in(&a, &in); servo_tick(&s, &in, &out); arm_apply(&a, &out, cfg.tick_s); }
        int32_t load = sts_sign_mag_decode(host_read16(&s, STS_REG_PRESENT_LOAD), 10);
        CHECK(load > 0 && fabsf(a.th - 3000.0f) < 5.0f,
              "closed-loop: Present_Load is nonzero and signed + while holding against a + load");

        /* unloaded ideal hold: Present_Load ~ 0 */
        static servo_t s2; servo_init(&s2, &cfg, NULL, NULL, NULL); s2.dir_known = true;
        plant_t q = { .shaft_j = 1000.0f };
        run_ticks(&s2, &q, 10);
        host_write(&s2, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
        run_ticks(&s2, &q, 2000);
        int32_t load0 = sts_sign_mag_decode(host_read16(&s2, STS_REG_PRESENT_LOAD), 10);
        CHECK(load0 >= -20 && load0 <= 20, "closed-loop: Present_Load ~ 0 on an unloaded settled hold");
    }
}


/* ============================================================ torque-feasibility test mode
 * Host SCREEN of core/torque_test.c on the dynamic plant (test/dyn_plant.h). Catches logic
 * and crash bugs; the bench is the verdict (see TORQUE_FEASIBILITY.md). */
/* RE-RECORDED 2026-11-21 for the field-lead fix (default lead 30 ms -> 0, lead term bounded to
 * 1/2 field_adv_max). Before re-recording it was checked that this change is the ONLY cause: with
 * golden_lead_s = 0.030 and the bound temporarily removed, all three hashes reproduced the previous
 * values exactly (0x596CED4F / 0x596CED4F / 0x459126E1). The Goal_Speed/Acceleration ceiling change
 * does not touch this scenario (its speeds 900/1500 and accel 40 are under the old caps).
 * Previous: GOLDEN_HASH_NODAMP 0x459126E1, GOLDEN_HASH 0x596CED4F. */
/* RE-RECORDED 2026-11-22 for the reg 73 default 1 -> 2 (playout). The scenario streams goals at
 * t = 4000-8000 and hashes registers 40-76 (includes reg 73). Proof that reg 73 is the ONLY cause:
 * test_torque_off_unchanged forces reg 73 = 1 (golden_interp) and gets the old values back
 * (0x062849CD / 0x15EACBAB). Previous: GOLDEN_HASH_NODAMP 0x15EACBAB, GOLDEN_HASH 0x062849CD. */
/* PER-ARCHITECTURE since 2026-12-20. The recorded values came from an x86_64 Mac; arm64 (Apple
 * Silicon) gives different float results in the playout path, so the hashes differ. Proof that the
 * CPU is the ONLY cause: the same sources built with -arch x86_64 on the arm64 Mac (Rosetta)
 * reproduce the x86_64 values exactly, and the reg-73 = 1 LINEAR hashes below match on both.
 * The arm64 values were recorded from that same source tree. */
#if defined(__aarch64__) || defined(__arm64__)
#define GOLDEN_HASH_NODAMP 0xE7E7A16EU   /* damper never enabled (arm64) */
#else
#define GOLDEN_HASH_NODAMP 0x48D544E5U   /* damper never enabled (x86_64) */
#endif
#define GOLDEN_HASH_LINEAR 0x062849CDU   /* default-1 (linear) hashes, reproduced by forcing reg 73 = 1 */
#define GOLDEN_HASH_NODAMP_LINEAR 0x15EACBABU
/* GOLDEN_HASH was 0x7968A047 (recorded from the PRE-torque-test sources). It was RE-RECORDED ON PURPOSE
 * when the field-angle damper's 4-tick-difference + low-pass velocity estimate became a 12-tick
 * least-squares slope with a delay-matched reference: this scenario enables Field_Damp at t = 9000 so
 * the damped part legitimately changed. The proof that nothing else moved is GOLDEN_HASH_NODAMP (same
 * scenario, damper never enabled), recorded from the old code BEFORE the estimator change and still
 * equal to it. */
#if defined(__aarch64__) || defined(__arm64__)
#define GOLDEN_HASH 0x66711845U          /* arm64, see the per-architecture note above */
#else
#define GOLDEN_HASH 0xFFD28C86U          /* x86_64 */
#endif
static void test_torque_off_unchanged(void)
{
    uint32_t h0 = golden_run(0), h1 = golden_run(1), h2 = golden_run(2);
    printf("      STS-path damper-OFF hash: 0x%08X (recorded 0x%08X)\n", (unsigned)h2, (unsigned)GOLDEN_HASH_NODAMP);
    printf("      STS-path scenario hash: now 0x%08X, test regs scrambled 0x%08X, recorded (LS-slope damper) 0x%08X\n",
           (unsigned)h0, (unsigned)h1, (unsigned)GOLDEN_HASH);
    CHECK(h0 == GOLDEN_HASH,
          "torque-test OFF: 26000-tick STS scenario (moves, streaming, damper, limp, offset, power sag) identical to the recorded hash (damper re-recorded for the LS-slope estimator)");
    CHECK(h1 == GOLDEN_HASH,
          "torque-test OFF: every test parameter register + capture armed + window hook change nothing while Test_Mode = 0");
    CHECK(h2 == GOLDEN_HASH_NODAMP,
          "damper OFF: 26000-tick STS scenario without enabling Field_Damp identical to the recorded hash (reg 73 default 2)");
    golden_interp = 1;
    uint32_t l0 = golden_run(0), l2 = golden_run(2);
    golden_interp = -1;
    CHECK(l0 == GOLDEN_HASH_LINEAR && l2 == GOLDEN_HASH_NODAMP_LINEAR,
          "golden proof: forcing reg 73 = 1 reproduces the pre-playout hashes 0x062849CD / 0x15EACBAB, so the default 1 -> 2 is the only change");
}

typedef struct { servo_t *s; dyn_t *p; uint8_t burst_k; servo_out_t o; uint32_t n; } dsim_t;
static void dsim_tick(dsim_t *d)
{
    servo_in_t in;
    memset(&in, 0, sizeof in);
    in.enc_ok = true; in.vsys_mv = 12000; in.temp_c = 30; in.drv_ready = true;
    in.now_us = d->p->now_us;
    in.enc_angle = dyn_raw(d->p, 0.0);
    if (d->burst_k > 1) {                            /* like the HAL: the newest K frames, 12 us apart, ending now */
        in.enc_n = d->burst_k;
        for (uint8_t k = 0; k < d->burst_k; k++) {
            uint32_t tk = d->p->now_us - (uint32_t)(d->burst_k - 1u - k) * 12u;
            in.enc_burst[k] = dyn_raw_at(d->p, tk);
            in.enc_burst_t_us[k] = tk;
        }
        in.enc_angle = in.enc_burst[d->burst_k - 1];
    }
    in.mscnt_ok = d->p->ms_ok; in.mscnt = d->p->ms_val; in.mscnt_seq = d->p->ms_seq; in.mscnt_t_us = d->p->ms_t_us;
    servo_tick(d->s, &in, &d->o);
    dyn_mscnt_service(d->p, d->o.want_mscnt);
    dyn_tick(d->p, d->o.enable, d->o.steps, d->o.bunch, d->o.irun_cs, 0.0005);
    d->burst_k = d->o.burst_k;
    d->n++;
}
static void dsim_run(dsim_t *d, int n) { for (int i = 0; i < n; i++) dsim_tick(d); }
static void tw(servo_t *s, uint8_t addr, int v, int len)
{
    uint8_t b[2] = { (uint8_t)v, (uint8_t)(v >> 8) }, resp[STS_MAX_PACKET];
    host_write(s, 1, addr, b, (uint8_t)len, resp);
}
static int tr8(servo_t *s, uint8_t a) { return s->ct.mem[a]; }
static int tr16(servo_t *s, uint8_t a) { return (int16_t)sts_ct_get_u16(&s->ct, a); }
/* run until Test_Mode reads 0 again (test finished/refused/aborted), at most `max` ticks */
static int dsim_wait_idle(dsim_t *d, int max)
{
    int i = 0;
    while (i < max && (tr8(d->s, STS_REG_TEST_MODE) != 0 || d->s->tt.state != TT_IDLE)) { dsim_tick(d); i++; }
    return i;
}
static void dsim_start(dsim_t *d, servo_t *s, dyn_t *p, int dir_true, int msgn, double a_full, int tl)
{
    servo_cfg_t cfg;
    servo_cfg_default(&cfg);
    servo_init(s, &cfg, NULL, NULL, NULL);
    dyn_init(p, 300.0 / 3.125);                    /* rotor starts on the field: no enable snap */
    p->dir_true = dir_true; p->msgn = msgn; p->a_full = a_full; p->visc = 15.0;
    memset(d, 0, sizeof *d);
    d->s = s; d->p = p; d->burst_k = 1;
    tw(s, STS_REG_LOCK, 0, 1);
    tw(s, STS_REG_MOTOR_DIR, dir_true > 0 ? STS_MOTOR_DIR_FORWARD : STS_MOTOR_DIR_REVERSE, 1);
    tw(s, STS_REG_LOCK, 1, 1);
    tw(s, STS_REG_TORQUE_LIMIT, tl, 2);
    dsim_run(d, 20);
    tw(s, STS_REG_TORQUE_ENABLE, 1, 1);
    dsim_run(d, 1500);                              /* settle window + hold */
}
static int circ(int a, int b) { int d = ((a - b) % 1024 + 1024) % 1024; return d > 512 ? d - 1024 : d; }
static void do_align(dsim_t *d)
{
    tw(d->s, STS_REG_TEST_MODE, 1, 1);
    dsim_wait_idle(d, 8000);
}

static void test_tt_align(void)
{
    int dirs[4] = { 1, 1, -1, -1 }, ms[4] = { 1, -1, 1, -1 };
    bool all_ok = true;
    for (int c = 0; c < 4; c++) {
        static servo_t s; static dyn_t p; dsim_t d;
        dsim_start(&d, &s, &p, dirs[c], ms[c], 14000.0, 300);
        do_align(&d);
        int st = tr8(&s, STS_REG_ALIGN_STATUS), sg = tr8(&s, STS_REG_ALIGN_SIGN), off = tr16(&s, STS_REG_ALIGN_OFF) & 1023;
        int g = dirs[c] * ms[c], want_off = dyn_true_off(&p);
        int err = circ(off, want_off);
        printf("      align dir_true=%+d msgn=%+d: status %d sign %d off %d (truth %d, err %d ustep) fault %d spread %d\n",
               dirs[c], ms[c], st, sg, off, want_off, err, tr8(&s, STS_REG_TEST_FAULT), tr16(&s, STS_REG_TEST_MSERR));
        all_ok = all_ok && st == 2 && sg == (g > 0 ? 1 : 2) && abs(err) <= 8 && !(s.fault) && tr8(&s, STS_REG_TORQUE_ENABLE) == 1;
    }
    CHECK(all_ok, "tt align: finds Align_Sign and Align_Off within 8 ustep for all four dir x MSCNT-sense combinations");
}

static void test_tt_torque_curve(void)
{
    static servo_t s; static dyn_t p; dsim_t d;
    int combos[2][2] = { { 1, 1 }, { -1, -1 } };
    bool ok = true; double worst = 0;
    for (int c = 0; c < 2; c++) {
        dsim_start(&d, &s, &p, combos[c][0], combos[c][1], 14000.0, 300);
        do_align(&d);
        p.blocked = true;
        tw(&s, STS_REG_TEST_DMAX, 256, 2);
        tw(&s, STS_REG_TEST_DUR, 250, 2);
        int deltas[] = { -256, -192, -128, -64, -32, 0, 32, 64, 128, 192, 256 };
        double peak = p.a_full * (double)(tmc_cs_from_ma(300, 110) + 1) / 32.0;
        for (size_t i = 0; i < sizeof deltas / sizeof deltas[0]; i++) {
            tw(&s, STS_REG_TEST_DELTA, deltas[i], 2);
            tw(&s, STS_REG_TEST_MODE, 2, 1);
            double sum = 0; int n = 0;
            for (int t = 0; t < 700 && (tr8(&s, STS_REG_TEST_MODE) || s.tt.state != TT_IDLE); t++) {
                dsim_tick(&d);
                if (s.tt.state == TT_RUN && s.tt.run_ticks > 100 && s.tt.run_ticks < 240) { sum += p.torque_avg; n++; }
            }
            double meas = n ? sum / n : 1e9, pred = peak * sin(2.0 * DYN_PI * deltas[i] / 1024.0);
            double e = fabs(meas - pred) / peak;
            if (e > worst) worst = e;
            if (e > 0.03) { ok = false; printf("      delta %d: measured %.1f predicted %.1f rev/s^2\n", deltas[i], meas, pred); }
        }
        p.blocked = false;
        ok = ok && !s.fault;
    }
    printf("      torque vs delta on a blocked rotor: worst |measured - sin law| = %.2f%% of peak\n", worst * 100.0);
    CHECK(ok, "tt torque: blocked-rotor torque follows peak*sin(2*pi*delta/1024) within 3% for +-256 ustep, both signs of dir/MSCNT");
}

static double std_of(const double *x, int n)
{
    double m = 0, v = 0;
    for (int i = 0; i < n; i++) m += x[i];
    m /= n;
    for (int i = 0; i < n; i++) v += (x[i] - m) * (x[i] - m);
    return sqrt(v / n);
}

static void test_tt_capture_latency(void)
{
    static servo_t s; static dyn_t p; dsim_t d;
    dsim_start(&d, &s, &p, 1, 1, 14000.0, 300);
    do_align(&d);
    double lat_us[2] = { 0, 0 };
    bool ok = true;
    for (int variant = 0; variant < 2; variant++) {
        uint8_t k = variant ? 24 : 1;
        tw(&s, STS_REG_TEST_BURST, k, 1);
        tw(&s, STS_REG_TEST_DELTA, 0, 2);
        tw(&s, STS_REG_TEST_DUR, 60, 2);
        tw(&s, STS_REG_TEST_VABORT, 20, 1);
        tw(&s, STS_REG_TORQUE_ENABLE, 1, 1);
        dsim_run(&d, 1500);                                 /* back to a settled STS hold between variants */
        ok = ok && s.motion_on && !s.fault;
        tw(&s, STS_REG_CAP_CTL, 0, 1);
        tw(&s, STS_REG_CAP_CTL, 1, 1);
        tw(&s, STS_REG_TEST_MODE, 2, 1);
        int guard = 0;
        while (!(s.tt.state == TT_RUN && s.tt.run_ticks >= 40) && guard++ < 2000) dsim_tick(&d);
        tw(&s, STS_REG_TEST_DELTA, 16, 2);                 /* the step */
        dsim_wait_idle(&d, 2000);
        int cs = tr8(&s, STS_REG_CAP_STATE), cnt = tr16(&s, STS_REG_CAP_COUNT), tri = tr16(&s, STS_REG_CAP_TRIG);
        ok = ok && cs == TT_CAP_DONE && cnt > 50 && tri >= 20 && tri < cnt;
        /* read the whole capture through the register window, like the host tool does */
        static tt_rec_t rec[TT_CAP_N];
        int got = 0;
        for (int i = 0; i < cnt; i += 8) {
            tw(&s, STS_REG_CAP_IDX, i, 2);
            for (int j = 0; j < 8 && i + j < cnt; j++) {
                const uint8_t *q = &s.ct.mem[STS_REG_CAP_WIN + 12 * j];
                rec[i + j].t_us = (uint32_t)q[0] | (uint32_t)q[1] << 8 | (uint32_t)q[2] << 16 | (uint32_t)q[3] << 24;
                rec[i + j].enc = (uint16_t)(q[4] | q[5] << 8);
                rec[i + j].delta = (int16_t)(q[6] | q[7] << 8);
                rec[i + j].omega = (int16_t)(q[8] | q[9] << 8);
                rec[i + j].flags = (uint16_t)(q[10] | q[11] << 8);
                got++;
            }
        }
        printf("      capture k=%d: state %d count %d trig %d got %d flags 0x%04X delta %d prev %d\n", k, cs, cnt, tri, got,
               (unsigned)rec[tri].flags, rec[tri].delta, rec[tri - 1].delta);
        ok = ok && got == cnt && (rec[tri + k - 1].flags & 0x8000) && rec[tri + k - 1].delta == 0 && rec[tri + k].delta == 16;
        bool mono = true;
        for (int i = 1; i < cnt; i++) if ((int32_t)(rec[i].t_us - rec[i - 1].t_us) < 0) mono = false;
        ok = ok && mono;
        double base = 0; int nb = 0;
        for (int i = 0; i < tri; i++) { base += rec[i].enc; nb++; }
        base /= nb;
        int on = -1;
        for (int i = tri; i < cnt; i++) if (rec[i].enc - base >= 3.0) { on = i; break; }
        if (on < 0) { ok = false; continue; }
        lat_us[variant] = (double)(int32_t)(rec[on].t_us - rec[tri + k - 1].t_us);
    }
    printf("      sim command->3-count onset: %.0f us at 1 sample/tick, %.0f us with 24-sample bursts (plant lag tau 150 us)\n", lat_us[0], lat_us[1]);
    CHECK(ok && lat_us[1] > 100.0 && lat_us[1] < 3000.0 && lat_us[0] < 3500.0,
          "tt capture: pre-trigger ring + trigger flag + window read-out via packets + onset latency in a sane range");
}

static void test_tt_damp_spin_vel(void)
{
    static servo_t s; static dyn_t p; dsim_t d;
    /* heavy "arm-like" rotor so the loop delay is small against the dynamics */
    dsim_start(&d, &s, &p, 1, 1, 300.0, 1000);
    do_align(&d);
    CHECK(tr8(&s, STS_REG_ALIGN_STATUS) == 2, "tt damp: align on the arm-like plant");
    double decay[3] = { 0, 0, 0 };
    int Bs[3] = { 0, 300, 1200 };
    bool ok = true;
    for (int i = 0; i < 3; i++) {
        tw(&s, STS_REG_TEST_B, Bs[i], 2);
        tw(&s, STS_REG_TEST_DUR, 300, 2);
        tw(&s, STS_REG_TEST_TRAVEL, 20000, 2);
        tw(&s, STS_REG_TEST_VABORT, 10, 1);
        tw(&s, STS_REG_TEST_MODE, 3, 1);
        int g = 0;
        while (!(s.tt.state == TT_RUN && s.tt.run_ticks > 20) && g++ < 800) dsim_tick(&d);
        p.w = 1.0 * 16384.0;                                 /* hand flick, 1 rev/s, once the test is running */
        dsim_tick(&d);
        double w0 = p.w;
        for (int t = 0; t < 40; t++) dsim_tick(&d);           /* 20 ms of damping */
        decay[i] = fabs(p.w) / (fabs(w0) + 1e-9);
        for (int t = 0; t < 360; t++) dsim_tick(&d);
        dsim_wait_idle(&d, 4000);
        ok = ok && !s.fault;
        /* let it stop and re-hold so the next flick starts from the same state */
        p.w = 0.0;
        dsim_run(&d, 1200);
        tw(&s, STS_REG_TORQUE_ENABLE, 1, 1);
    }
    printf("      sim velocity left after 20 ms of damping (loop delay alone already damps a little): B=0 %.3f, B=300 %.3f, B=1200 %.3f\n", decay[0], decay[1], decay[2]);
    CHECK(ok && decay[0] < 1.0 && decay[1] < decay[0] - 0.1 && decay[2] < decay[1],
          "tt damp: velocity decays faster as B rises; no fault on the way");

    /* SPIN + velocity estimators */
    dsim_start(&d, &s, &p, 1, 1, 14000.0, 300);
    do_align(&d);
    double sd[2] = { 0, 0 }, mean_rev = 0;
    for (int variant = 0; variant < 2; variant++) {
        tw(&s, STS_REG_TORQUE_ENABLE, 1, 1);
        dsim_run(&d, 1500);                                  /* settled STS hold between variants */
        tw(&s, STS_REG_TEST_SPIN, 100, 2);                   /* 1.00 rev/s */
        tw(&s, STS_REG_TEST_DUR, 1500, 2);
        tw(&s, STS_REG_TEST_VELMODE, variant ? 1 : 0, 1);
        tw(&s, STS_REG_TEST_WIN, variant ? 4 : 1, 1);
        tw(&s, STS_REG_TEST_BURST, variant ? 24 : 1, 1);
        tw(&s, STS_REG_CAP_CTL, 0, 1);
        tw(&s, STS_REG_CAP_CTL, 1, 1);
        tw(&s, STS_REG_TEST_MODE, 4, 1);
        int g = 0;
        while (!(s.tt.state == TT_RUN && s.tt.run_ticks > 800) && g++ < 6000) dsim_tick(&d);   /* up to speed (5 rev/s^2 ramp) */
        tw(&s, STS_REG_CAP_CTL, 2, 1);                       /* manual trigger */
        dsim_wait_idle(&d, 4000);
        int cnt = tr16(&s, STS_REG_CAP_COUNT), tri = tr16(&s, STS_REG_CAP_TRIG);
        static double w[TT_CAP_N];
        int nw = 0;
        for (int i = 0; i < cnt; i += 8) {
            tw(&s, STS_REG_CAP_IDX, i, 2);
            for (int j = 0; j < 8 && i + j < cnt; j++) {
                const uint8_t *q = &s.ct.mem[STS_REG_CAP_WIN + 12 * j];
                if (i + j >= tri + 20) w[nw++] = (double)(int16_t)(q[8] | q[9] << 8) / 1000.0;
            }
        }
        double m = 0; for (int i = 0; i < nw; i++) m += w[i];
        if (nw) m /= nw;
        if (variant == 0) mean_rev = m;
        sd[variant] = nw > 10 ? std_of(w, nw) : 1e9;
        ok = ok && !s.fault;
    }
    printf("      sim SPIN 1 rev/s: mean estimate %.4f rev/s; std %.4f (window 1 tick, 1 read) vs %.4f (regression, 4 ticks x 24 reads) rev/s\n", mean_rev, sd[0], sd[1]);
    CHECK(fabs(mean_rev - 1.0) < 0.03 && sd[1] < sd[0] && ok, "tt spin/velocity: open-loop spin reaches 1 rev/s; burst regression is quieter than the 1-tick difference");
}

static void test_tt_handover_after_turns(void)
{
    /* the test drives the shaft across revolution boundaries (SPIN ~2.5 turns); on handover the
     * STS loop must hold where the shaft IS, not spin back to the old revolution */
    static servo_t s; static dyn_t p; dsim_t d;
    dsim_start(&d, &s, &p, 1, 1, 14000.0, 300);
    do_align(&d);
    tw(&s, STS_REG_TEST_SPIN, 150, 2);
    tw(&s, STS_REG_TEST_DUR, 1600, 2);
    tw(&s, STS_REG_TEST_MODE, 4, 1);
    double th0 = p.th;
    dsim_wait_idle(&d, 8000);
    double th1 = p.th;
    dsim_run(&d, 3000);
    printf("      spin travelled %.2f rev; 1.5 s after handover the shaft moved %.1f counts more, speed %.0f counts/s\n",
           (th1 - th0) / 16384.0, p.th - th1, p.w);
    CHECK(fabs(th1 - th0) > 16384.0 && fabs(p.th - th1) < 200.0 && fabs(p.w) < 100.0 && !s.fault
          && tr8(&s, STS_REG_TEST_FAULT) == TT_F_DONE,
          "tt handover: after > 1 rev of test-driven travel the STS loop holds in place (no spin-back to the old revolution)");
}

static void test_tt_faults_and_handover(void)
{
    static servo_t s; static dyn_t p; dsim_t d;
    /* refusals leave the STS loop running */
    dsim_start(&d, &s, &p, 1, 1, 14000.0, 300);
    tw(&s, STS_REG_TEST_MODE, 2, 1);
    dsim_run(&d, 20);
    CHECK(tr8(&s, STS_REG_TEST_MODE) == 0 && tr8(&s, STS_REG_TEST_FAULT) == TT_F_NOT_ALIGNED
          && tr8(&s, STS_REG_TORQUE_ENABLE) == 1 && !s.fault && d.o.enable,
          "tt faults: torque test without an alignment is refused; torque stays on, STS keeps holding");
    tw(&s, STS_REG_TORQUE_ENABLE, 0, 1);
    dsim_run(&d, 20);
    tw(&s, STS_REG_TEST_MODE, 1, 1);
    dsim_run(&d, 20);
    CHECK(tr8(&s, STS_REG_TEST_MODE) == 0 && tr8(&s, STS_REG_TEST_FAULT) == TT_F_REFUSED && !d.o.enable,
          "tt faults: entry with torque off is refused (test mode never turns torque on)");
    tw(&s, STS_REG_TEST_MODE, 9, 1);
    tw(&s, STS_REG_TORQUE_ENABLE, 1, 1);
    dsim_run(&d, 1500);
    CHECK(tr8(&s, STS_REG_TEST_MODE) == 0 && tr8(&s, STS_REG_TEST_FAULT) == TT_F_BAD_MODE, "tt faults: unknown mode refused");

    /* host-provided alignment (restore after a power cycle) then a normal end + handover to STS */
    do_align(&d);
    int off = tr16(&s, STS_REG_ALIGN_OFF), sg = tr8(&s, STS_REG_ALIGN_SIGN);
    dsim_start(&d, &s, &p, 1, 1, 14000.0, 300);
    tw(&s, STS_REG_ALIGN_OFF, off, 2); tw(&s, STS_REG_ALIGN_SIGN, sg, 1); tw(&s, STS_REG_ALIGN_STATUS, 4, 1);
    tw(&s, STS_REG_TEST_DELTA, 0, 2); tw(&s, STS_REG_TEST_DUR, 200, 2);
    tw(&s, STS_REG_TEST_MODE, 2, 1);
    int n = dsim_wait_idle(&d, 3000);
    dsim_run(&d, 3000);
    int pos = tr16(&s, STS_REG_PRESENT_POSITION), goal = tr16(&s, STS_REG_GOAL_POSITION);
    CHECK(n < 3000 && tr8(&s, STS_REG_TEST_FAULT) == TT_F_DONE && !s.fault && fabs((double)(pos - goal)) < 4.0 && d.o.enable
          && s.tt.state == TT_IDLE,
          "tt handover: host-provided alignment accepted; run ends on its timer; STS holds the shaft with Goal := present");

    /* limp faults */
    dsim_start(&d, &s, &p, 1, 1, 14000.0, 300);
    do_align(&d);
    tw(&s, STS_REG_TEST_DELTA, 200, 2); tw(&s, STS_REG_TEST_DMAX, 256, 2); tw(&s, STS_REG_TEST_DUR, 2000, 2);
    tw(&s, STS_REG_TEST_VABORT, 20, 1);
    tw(&s, STS_REG_TEST_TRAVEL, 300, 2);
    tw(&s, STS_REG_TEST_MODE, 2, 1);
    dsim_wait_idle(&d, 6000);
    int fc = tr8(&s, STS_REG_TEST_FAULT);
    dsim_run(&d, 10);
    CHECK((fc == TT_F_RUNAWAY || fc == TT_F_OVERSPEED) && tr8(&s, STS_REG_TORQUE_ENABLE) == 0 && (s.fault & SERVO_FAULT_TEST) && !d.o.enable,
          "tt faults: free rotor under constant torque aborts (runaway/overspeed) -> limp, torque off, EN released");
    printf("      runaway abort code %d, rotor travelled %.0f counts\n", fc, p.th - 300.0 / 3.125);
    tw(&s, STS_REG_TORQUE_ENABLE, 1, 1);                      /* explicit host re-enable clears the latch */
    dsim_run(&d, 50);
    CHECK(!(s.fault & SERVO_FAULT_TEST), "tt faults: a fresh torque-enable clears the test fault");

    dsim_start(&d, &s, &p, 1, 1, 14000.0, 300);
    do_align(&d);
    p.blocked = true;
    tw(&s, STS_REG_TEST_DELTA, 0, 2); tw(&s, STS_REG_TEST_DUR, 2000, 2);
    tw(&s, STS_REG_TEST_MODE, 2, 1);
    int g = 0;
    while (!(s.tt.state == TT_RUN && s.tt.run_ticks > 30) && g++ < 2000) dsim_tick(&d);
    p.ms_corrupt = 40;                                       /* driver and STEP count now disagree */
    dsim_wait_idle(&d, 3000);
    dsim_run(&d, 10);
    CHECK(tr8(&s, STS_REG_TEST_FAULT) == TT_F_MSCNT_DRIFT && tr8(&s, STS_REG_TORQUE_ENABLE) == 0,
          "tt faults: MSCNT vs STEP-count mismatch at a quiet moment -> limp");
    p.ms_corrupt = 0; p.blocked = false;

    dsim_start(&d, &s, &p, 1, 1, 14000.0, 300);
    do_align(&d);
    tw(&s, STS_REG_TEST_DUR, 2000, 2);
    tw(&s, STS_REG_TEST_MODE, 2, 1);
    g = 0;
    while (!(s.tt.state == TT_RUN && s.tt.run_ticks > 30) && g++ < 2000) dsim_tick(&d);
    tw(&s, STS_REG_TORQUE_ENABLE, 0, 1);                     /* host drops torque mid-test */
    dsim_run(&d, 20);
    CHECK(s.tt.state == TT_IDLE && tr8(&s, STS_REG_TEST_MODE) == 0 && tr8(&s, STS_REG_TEST_FAULT) == TT_F_RUN_LOST && !d.o.enable,
          "tt faults: host torque-off during a test ends it immediately (limp)");
}


/* ============================================================ Test_Mode 6 IDENT */
static int read_cap_all(servo_t *s, tt_rec_t *rec, int cnt)
{
    int got = 0;
    for (int i = 0; i < cnt; i += 8) {
        tw(s, STS_REG_CAP_IDX, i, 2);
        for (int j = 0; j < 8 && i + j < cnt; j++) {
            const uint8_t *q = &s->ct.mem[STS_REG_CAP_WIN + 12 * j];
            rec[i + j].t_us = (uint32_t)q[0] | (uint32_t)q[1] << 8 | (uint32_t)q[2] << 16 | (uint32_t)q[3] << 24;
            rec[i + j].enc = (uint16_t)(q[4] | q[5] << 8);
            rec[i + j].delta = (int16_t)(q[6] | q[7] << 8);
            rec[i + j].omega = (int16_t)(q[8] | q[9] << 8);
            rec[i + j].flags = (uint16_t)(q[10] | q[11] << 8);
            got++;
        }
    }
    return got;
}
/* closed-form chirp offset, same formula and float ops as run_step() mode 6 */
static int ident_off(int tick, int amp, int f0_reg, int f1, int dur_ms)
{
    float dt = 0.0005f, T = (float)dur_ms * 0.001f, f0 = (float)f0_reg * 0.1f;
    float ln_k = logf((float)f1 / f0), tsec = (float)tick * dt;
    float taper = 0.2f * T < 0.25f ? 0.2f * T : 0.25f;
    float phase = 6.2831853f * f0 * T / ln_k * (expf(ln_k * tsec / T) - 1.0f), env = 1.0f;
    if (tsec < taper) env = 0.5f * (1.0f - cosf(3.14159265f * tsec / taper));
    else if (tsec > T - taper) { float u = (T - tsec) / taper; env = u <= 0.0f ? 0.0f : 0.5f * (1.0f - cosf(3.14159265f * u)); }
    float x = (float)amp * env * sinf(phase);
    return (int)(x >= 0.0f ? x + 0.5f : x - 0.5f);
}
static void ident_setup(dsim_t *d, servo_t *s, dyn_t *p, int amp, int f0, int f1, int dur, int decim, int win)
{
    dsim_start(d, s, p, 1, 1, 300.0, 1000);
    do_align(d);
    tw(s, STS_REG_ID_AMP, amp, 1); tw(s, STS_REG_ID_F0, f0, 1); tw(s, STS_REG_ID_F1, f1, 1);
    tw(s, STS_REG_ID_DECIM, decim, 1); tw(s, STS_REG_ID_WIN, win, 1);
    tw(s, STS_REG_TEST_DUR, dur, 2); tw(s, STS_REG_TEST_VABORT, 20, 1);
    tw(s, STS_REG_CAP_CTL, 0, 1); tw(s, STS_REG_CAP_CTL, 2, 1);
    tw(s, STS_REG_TEST_MODE, 6, 1);
}

static void test_tt_ident_gating(void)
{
    static servo_t s; static dyn_t p; dsim_t d;
    dsim_start(&d, &s, &p, 1, 1, 300.0, 1000);
    tw(&s, STS_REG_ID_AMP, 200, 1); tw(&s, STS_REG_ID_F0, 77, 1); tw(&s, STS_REG_ID_F1, 5, 1);
    tw(&s, STS_REG_ID_DECIM, 13, 1); tw(&s, STS_REG_ID_WIN, 3, 1); tw(&s, STS_REG_CAP_CTL, 2, 1);
    dsim_run(&d, 3000);
    CHECK(s.tt.state == TT_IDLE && tr8(&s, STS_REG_TEST_FAULT) == 0 && tr8(&s, STS_REG_TORQUE_ENABLE) == 1
          && !s.fault && s.tt.disp == 0 && s.tt.cap_count == 0,
          "tt ident gating: Test_Mode = 0 with every ident register scrambled runs nothing");
    tw(&s, STS_REG_ID_AMP, 10, 1); tw(&s, STS_REG_ID_F0, 10, 1); tw(&s, STS_REG_ID_F1, 30, 1);
    tw(&s, STS_REG_TEST_MODE, 6, 1);
    dsim_run(&d, 20);
    CHECK(tr8(&s, STS_REG_TEST_MODE) == 0 && tr8(&s, STS_REG_TEST_FAULT) == TT_F_NOT_ALIGNED
          && tr8(&s, STS_REG_TORQUE_ENABLE) == 1 && !s.fault && s.tt.disp == 0,
          "tt ident gating: mode 6 without an alignment is refused (Test_Fault 2), torque stays on");
    do_align(&d);
    tw(&s, STS_REG_ID_F0, 100, 1); tw(&s, STS_REG_ID_F1, 10, 1);          /* 10 Hz -> 10 Hz */
    tw(&s, STS_REG_TEST_MODE, 6, 1);
    dsim_run(&d, 20);
    bool a = tr8(&s, STS_REG_TEST_MODE) == 0 && tr8(&s, STS_REG_TEST_FAULT) == TT_F_BAD_MODE && tr8(&s, STS_REG_TORQUE_ENABLE) == 1;
    tw(&s, STS_REG_ID_F0, 0, 1); tw(&s, STS_REG_ID_F1, 30, 1);
    tw(&s, STS_REG_TEST_MODE, 6, 1);
    dsim_run(&d, 20);
    a = a && tr8(&s, STS_REG_TEST_FAULT) == TT_F_BAD_MODE;
    tw(&s, STS_REG_ID_F0, 10, 1); tw(&s, STS_REG_ID_F1, 201, 1);
    tw(&s, STS_REG_TEST_MODE, 6, 1);
    dsim_run(&d, 20);
    a = a && tr8(&s, STS_REG_TEST_FAULT) == TT_F_BAD_MODE;
    CHECK(a && !s.fault, "tt ident gating: F1 <= F0, F0 = 0 and F1 > 200 are refused (BAD_MODE 9), torque stays on");
    tw(&s, STS_REG_TEST_MODE, 7, 1);
    dsim_run(&d, 20);
    CHECK(tr8(&s, STS_REG_TEST_MODE) == 0 && tr8(&s, STS_REG_TEST_FAULT) == TT_F_BAD_MODE && !s.fault && s.tt.disp == 0,
          "tt ident gating: Test_Mode 7 is refused");
    tw(&s, STS_REG_ID_F1, 30, 1);
    tw(&s, STS_REG_TORQUE_ENABLE, 0, 1);
    dsim_run(&d, 20);
    tw(&s, STS_REG_TEST_MODE, 6, 1);
    dsim_run(&d, 20);
    CHECK(tr8(&s, STS_REG_TEST_MODE) == 0 && tr8(&s, STS_REG_TEST_FAULT) == TT_F_REFUSED && !d.o.enable,
          "tt ident gating: mode 6 with torque off is refused (Test_Fault 1)");
}

static void test_tt_ident_run(void)
{
    static servo_t s; static dyn_t p; dsim_t d;
    ident_setup(&d, &s, &p, 10, 20, 12, 3000, 2, 90);
    dsim_wait_idle(&d, 12000);
    int cnt = tr16(&s, STS_REG_CAP_COUNT);
    static tt_rec_t rec[TT_CAP_N];
    int fault = tr8(&s, STS_REG_TEST_FAULT), cs = tr8(&s, STS_REG_CAP_STATE);
    int got = (cnt > 0 && cnt <= TT_CAP_N) ? read_cap_all(&s, rec, cnt) : 0;
    bool spacing = got == cnt && cnt > 0, deltas_ok = true, taper = true;
    int maxd = 0, emin = 99999, emax = -1;
    for (int i = 0; i < got; i++) {
        if (i > 0 && abs((int)(rec[i].t_us - rec[i - 1].t_us) - 1000) > 12) spacing = false;
        int tick = i * 2, m = tick > 0 ? tick - 1 : 0;        /* delta = the offset in force before this tick's command */
        if (abs(rec[i].delta - ident_off(m, 10, 20, 12, 3000)) > 1) deltas_ok = false;
        if (abs(rec[i].delta) > maxd) maxd = abs(rec[i].delta);
        if ((i < 50 || i >= got - 50) && abs(rec[i].delta) > 2) taper = false;
        if (rec[i].enc < emin) emin = rec[i].enc;
        if (rec[i].enc > emax) emax = rec[i].enc;
    }
    printf("      ident run: fault %d cap_state %d count %d max|delta| %d enc p-p %d\n", fault, cs, cnt, maxd, emax - emin);
    CHECK(fault == TT_F_DONE && cs == TT_CAP_DONE && cnt > 2900 && cnt <= TT_CAP_N,
          "tt ident run: ends with Test_Fault 20, capture DONE, ~3000 decimated records");
    CHECK(spacing, "tt ident run: every decimated record is 1000 us after the previous one");
    CHECK(deltas_ok, "tt ident run: logged delta equals the closed-form chirp offset within 1 ustep");
    CHECK(maxd <= 10 && maxd >= 9 && taper, "tt ident run: amplitude peaks at 9..10 ustep; raised-cosine taper at both ends");
    CHECK(emax - emin > 3, "tt ident run: the rotor responds to the injected field offset (enc p-p > 3 counts)");
    int y0 = (int)p.th;
    dsim_run(&d, 1500);
    int pos = tr16(&s, STS_REG_PRESENT_POSITION), goal = tr16(&s, STS_REG_GOAL_POSITION);
    (void)y0;
    CHECK(tr8(&s, STS_REG_TORQUE_ENABLE) == 1 && !s.fault && abs(pos - goal) <= 8 && s.tt.state == TT_IDLE,
          "tt ident run: STS loop holds afterwards (torque on, no fault, goal = present within 8 J)");
}

static void test_tt_ident_abort_window(void)
{
    static servo_t s; static dyn_t p; dsim_t d;
    ident_setup(&d, &s, &p, 40, 20, 12, 3000, 2, 4);
    dsim_wait_idle(&d, 12000);
    int cnt = tr16(&s, STS_REG_CAP_COUNT);
    static tt_rec_t rec[TT_CAP_N];
    int got = (cnt > 0 && cnt <= TT_CAP_N) ? read_cap_all(&s, rec, cnt) : 0;
    dsim_run(&d, 10);
    CHECK(tr8(&s, STS_REG_TEST_FAULT) == TT_F_RUNAWAY && tr8(&s, STS_REG_TORQUE_ENABLE) == 0 && (s.fault & SERVO_FAULT_TEST)
          && !d.o.enable && cnt > 0 && got == cnt,
          "tt ident abort: rotor leaving the Id_Win window -> Test_Fault 6, limp, SERVO_FAULT_TEST latched, capture readable");
    tw(&s, STS_REG_TORQUE_ENABLE, 1, 1);
    dsim_run(&d, 50);
    CHECK(!(s.fault & SERVO_FAULT_TEST), "tt ident abort: a fresh torque-enable clears the test fault");
}

static void test_tt_ident_clamps(void)
{
    static servo_t s; static dyn_t p; dsim_t d;
    ident_setup(&d, &s, &p, 255, 20, 12, 100, 4, 90);
    dsim_wait_idle(&d, 12000);
    int cnt = tr16(&s, STS_REG_CAP_COUNT);
    static tt_rec_t rec[TT_CAP_N];
    int got = (cnt > 0 && cnt <= TT_CAP_N) ? read_cap_all(&s, rec, cnt) : 0;
    int maxd = 0;
    for (int i = 0; i < got; i++) if (abs(rec[i].delta) > maxd) maxd = abs(rec[i].delta);
    double run_ms = (double)s.tt.run_ticks * 0.5;
    printf("      ident clamps: AMP 255 -> max|delta| %d ustep; DUR 100 -> run %.0f ms\n", maxd, run_ms);
    CHECK(tr8(&s, STS_REG_TEST_FAULT) == TT_F_DONE && maxd <= 48 && maxd >= 45,
          "tt ident clamps: amplitude register 255 is clamped to 48 ustep in firmware");
    CHECK(run_ms >= 1000.0 && run_ms < 1100.0, "tt ident clamps: duration register 100 ms is clamped up to 1000 ms");
}

/* ============================================================ LS-slope damper estimator, Damp_DB, KP_Range */
static void test_ls_slope_quantized(void)
{
    const float dt = 0.0005f, PI2 = 6.2831853f;
    const float cnts[3] = { 1.0f, 3.0f, 8.0f }, hz[3] = { 5.7f, 5.7f, 3.0f };
    bool ok_ratio = true; double ls3 = 0.0;
    for (int c = 0; c < 3; c++) {
        /* ring of N quantized samples (0.25 J steps), compared at the window centre */
        float ring[MOTION_DAMP_N], ring4[4];
        double se_ls = 0, se_old = 0; int n = 0;
        float A = cnts[c] * 0.25f, w = PI2 * hz[c];
        for (int k = 0; k < 8000; k++) {
            float t = (float)k * dt;
            float y = floorf((1000.0f + A * sinf(w * t + 0.7f)) * 4.0f + 0.5f) * 0.25f;
            ring[k % MOTION_DAMP_N] = y; ring4[k % 4] = y;
            if (k >= MOTION_DAMP_N) {
                float ls = motion_ls_slope(ring, (uint8_t)((k + 1) % MOTION_DAMP_N), MOTION_DAMP_N, dt);
                float tc = t - 0.5f * (float)(MOTION_DAMP_N - 1) * dt;
                float e = ls - A * w * cosf(w * tc + 0.7f);
                se_ls += (double)e * e;
                /* old estimator: (y[k]-y[k-4])/(4 dt), centred 2 ticks back (ring of the last 5 -> keep 5) */
                float ya = floorf((1000.0f + A * sinf(w * (t - 4.0f * dt) + 0.7f)) * 4.0f + 0.5f) * 0.25f;
                float old = (y - ya) / (4.0f * dt);
                float e2 = old - A * w * cosf(w * (t - 2.0f * dt) + 0.7f);
                se_old += (double)e2 * e2; n++;
            }
        }
        (void)ring4;
        double r_ls = sqrt(se_ls / n), r_old = sqrt(se_old / n);
        printf("      ls slope: %.0f count %.1f Hz: LS rms %.1f J/s vs old 4-tick %.1f J/s (ratio %.2f)\n",
               cnts[c], hz[c], r_ls, r_old, r_ls / r_old);
        if (r_ls > 0.65 * r_old) ok_ratio = false;
        if (c == 1) ls3 = r_ls;
    }
    CHECK(ok_ratio, "ls slope: rms error <= 0.65x the old 4-tick difference on quantized sinusoids (1/3/8 counts; measured 0.47-0.60)");
    CHECK(ls3 < 25.0, "ls slope: < 25 J/s rms on a 3-count 5.7 Hz ring");
    float line[MOTION_DAMP_N];
    for (int i = 0; i < MOTION_DAMP_N; i++) line[(i + 5) % MOTION_DAMP_N] = 12345.0f + 321.5f * (float)i * dt;
    float sl = motion_ls_slope(line, 5 % MOTION_DAMP_N, MOTION_DAMP_N, dt);
    CHECK(fabsf(sl - 321.5f) < 321.5f * 1e-3f, "ls slope: an exact line returns its slope (rotated ring, large offset)");
}
static void test_damper_delay_match(void)
{
    motion_t m;
    const float jpu = 4096.0f / 1600.0f, dt = 0.0005f;
    motion_init(&m, dt, jpu, jpu * 32.0f);
    m.field_adv_max = 0.25f * jpu * 32.0f;
    motion_anchor(&m, 1000.0f);
    m.enabled = true; m.mode = MOTION_POSITION;
    m.vmax = 4096.0f; m.amax = 2.0f * 4096.0f;
    m.target = 1000.0f + 2000.0f;
    m.kdamp = 0.0002f * 190.0f;
    m.damp_db = 0.0f;                           /* deadband off so the phase match is what is tested */
    float j = 1000.0f, worst = 0.0f, vmax_seen = 0.0f;
    for (int k = 0; k < 8000; k++) {
        motion_tick(&m, j);
        j = m.pref;                              /* rotor follows the reference exactly (1-tick lag) */
        if (m.hist_n >= MOTION_DAMP_N && k < 2000 && fabsf(m.damp_off) > worst) worst = fabsf(m.damp_off);
        if (fabsf(m.vref) > vmax_seen) vmax_seen = fabsf(m.vref);
    }
    printf("      damper delay match: peak |damp_off| %.3f J while accelerating (peak vref %.0f J/s), rest %.4f J\n",
           worst, vmax_seen, fabsf(m.damp_off));
    CHECK(vmax_seen > 3000.0f && worst < 1.0f, "damper delay match: |damp_off| < 1 J through a constant-acceleration ramp");
    CHECK(fabsf(m.damp_off) < 0.01f, "damper delay match: damper returns to ~0 at rest");
}
static void test_damper_deadband_reg(void)
{
    uint8_t resp[STS_MAX_PACKET], one = 1, d = 100;
    float off[2] = { 0, 0 };
    for (int pass = 0; pass < 2; pass++) {
        static servo_t s; servo_cfg_t cfg; servo_cfg_default(&cfg);
        servo_init(&s, &cfg, NULL, NULL, NULL); s.dir_known = true;
        servo_in_t in; servo_out_t out;
        arm_t a = { .th = 3000.0f };
        host_write(&s, 1, STS_REG_FIELD_DAMP, &d, 1, resp);
        uint8_t db = pass == 0 ? 12 : 0;
        host_write(&s, 1, STS_REG_DAMP_DB, &db, 1, resp);
        for (int i = 0; i < 10; i++) { arm_in(&a, &in); servo_tick(&s, &in, &out); }
        host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
        float peak = 0.0f;
        for (int i = 0; i < 300; i++) {
            a.th += 25.0f * cfg.tick_s;           /* steady 25 J/s rotor velocity, goal fixed */
            arm_in(&a, &in); servo_tick(&s, &in, &out);
            if (i > 100 && fabsf(s.mo.damp_off) > peak) peak = fabsf(s.mo.damp_off);
        }
        off[pass] = peak;
    }
    printf("      damper deadband: 25 J/s error -> peak damp_off %.3f J at reg233=12, %.3f J at reg233=0\n", off[0], off[1]);
    CHECK(off[0] < 0.25f && off[0] < 0.1f * off[1], "damper deadband reg: 25 J/s error inside the default 60 J/s deadband -> (almost) no damping; only rare staircase spikes");
    CHECK(off[1] > 0.1f, "damper deadband reg: Damp_DB = 0 -> the same 25 J/s error is damped");
}
static float damper_arm_settle(uint8_t damp, bool *ok)
{
    static servo_t s; servo_cfg_t cfg; servo_cfg_default(&cfg);
    servo_init(&s, &cfg, NULL, NULL, NULL); s.dir_known = true;
    uint8_t resp[STS_MAX_PACKET], one = 1, g[2];
    servo_in_t in; servo_out_t out;
    arm_t a = { .th = 3000.0f, .A = 18000.0f, .beta = 3.0f, .snap_j = 0.0f };   /* ~5.9 Hz ring, zeta ~0.04 */
    for (int i = 0; i < 10; i++) { arm_in(&a, &in); servo_tick(&s, &in, &out); arm_apply(&a, &out, cfg.tick_s); }
    host_write(&s, 1, STS_REG_FIELD_DAMP, &damp, 1, resp);
    host_write(&s, 1, STS_REG_TORQUE_ENABLE, &one, 1, resp);
    sts_le_write16(g, sts_sign_mag_encode(3000, 15));
    host_write(&s, 1, STS_REG_GOAL_POSITION, g, 2, resp);
    for (int i = 0; i < 2000; i++) { arm_in(&a, &in); servo_tick(&s, &in, &out); arm_apply(&a, &out, cfg.tick_s); }
    a.w = 300.0f;                                /* tap */
    int last_out = 0;
    for (int i = 0; i < 6000; i++) {
        arm_in(&a, &in); servo_tick(&s, &in, &out); arm_apply(&a, &out, cfg.tick_s);
        if (fabsf(a.th - 3000.0f) > 2.0f) last_out = i;
    }
    *ok = s.fault == 0 && s.mo.slips == 0 && fabsf(a.th - 3000.0f) < 3.0f;
    return (float)last_out * cfg.tick_s;
}
static void test_damper_high_gain_arm(void)
{
    bool ok0, ok70, ok190;
    float t0 = damper_arm_settle(0, &ok0), t70 = damper_arm_settle(70, &ok70), t190 = damper_arm_settle(190, &ok190);
    printf("      damper arm tap: settle to +-2 J: reg74=0 %.3f s, 70 %.3f s, 190 %.3f s\n", t0, t70, t190);
    CHECK(ok190, "damper high gain: reg 74 = 190 on the ringing arm plant: no runaway, no fault, no slip, holds the goal");
    CHECK(ok70 && t190 <= t70 + 0.05f, "damper high gain: reg 74 = 190 settles no slower than reg 74 = 70");
}
static void test_kp_range(void)
{
    uint8_t resp[STS_MAX_PACKET], p = 100, lock0 = 0;
    static servo_t s; servo_cfg_t cfg; servo_cfg_default(&cfg);
    servo_init(&s, &cfg, NULL, NULL, NULL);
    CHECK(s.ct.mem[STS_REG_KP_RANGE] == 0 && s.ct.mem[STS_REG_DAMP_DB] == 12 && s.ct.mem[STS_REG_FIELD_DAMP] == 0
          && s.ct.mem[STS_REG_P_COEF] == 32, "kp range: power-up defaults reg232 = 0, reg233 = 12, reg74 = 0, P = 32");
    servo_in_t in; servo_out_t out;
    arm_t a = { .th = 3000.0f };
    arm_in(&a, &in); servo_tick(&s, &in, &out);
    CHECK(s.mo.kp == 0.0625f * 32.0f, "kp range: default scale gives exactly the old 0.0625 * P");
    host_write(&s, 1, STS_REG_LOCK, &lock0, 1, resp);      /* P_Coef is EEPROM: unlock first */
    host_write(&s, 1, STS_REG_P_COEF, &p, 1, resp);
    float want[4] = { 6.25f, 12.5f, 25.0f, 25.0f };
    bool ok = true;
    for (uint8_t r = 0; r < 4; r++) {
        host_write(&s, 1, STS_REG_KP_RANGE, &r, 1, resp);
        arm_in(&a, &in); servo_tick(&s, &in, &out);
        if (fabsf(s.mo.kp - want[r]) > 1e-4f) { ok = false; printf("      kp range %u: kp %.4f want %.4f\n", r, s.mo.kp, want[r]); }
    }
    CHECK(ok, "kp range: P=100 with reg232 = 0/1/2/3 -> kp 6.25 / 12.5 / 25 / 25 (3 clamps to x4)");
}

/* ------------------------------------------------------------ gear ratio + persisted multi-turn
 * The plant is the MOTOR shaft (encoder on the motor), so shaft_j is motor J and one
 * joint unit at 10:1 is 10 motor J. */
typedef struct { servo_t s; plant_t p; fakeflash_t fl; nv_flash_ops_t ops; } grig_t;
static void g_pump(servo_t *s, const nv_flash_ops_t *ops)   /* what main()'s loop does */
{
    uint8_t rec[SERVO_NV_LEN];
    if (servo_nv_take(s, rec)) { nv_save(ops, rec, SERVO_NV_LEN); servo_nv_done(s); }
}
static void g_run(grig_t *g, int n, bool pump)
{
    for (int i = 0; i < n; i++) {
        servo_in_t in; servo_out_t out;
        plant_in(&g->p, &in);
        servo_tick(&g->s, &in, &out);
        plant_apply(&g->p, &out);
        if (pump) g_pump(&g->s, &g->ops);
    }
}
/* power-up: servo_init, restore whatever the flash holds (the rp2040/main.c sequence) */
static void g_boot(grig_t *g, float shaft_j, uint16_t ratio_x100)
{
    servo_cfg_t cfg;
    servo_cfg_default(&cfg);
    servo_init(&g->s, &cfg, NULL, NULL, NULL);
    g->s.dir_known = true;                           /* direction probe is tested elsewhere */
    memset(&g->p, 0, sizeof g->p);
    g->p.shaft_j = shaft_j;
    g->ops = (nv_flash_ops_t){ ff_ptr, ff_erase, ff_prog, &g->fl };
    uint8_t rec[SERVO_NV_LEN];
    memset(rec, 0, sizeof rec);
    if (nv_load(&g->ops, rec, SERVO_NV_LEN, NULL)) {
        servo_apply_eeprom(&g->s, rec, 40);
        servo_apply_turn(&g->s, rec + 40);
    } else if (ratio_x100) {
        sts_le_write16(&g->s.ct.mem[STS_REG_GEAR_RATIO], ratio_x100);   /* as if stored */
    }
    g->s.ct.mem[STS_REG_LOCK] = 1;
}
static void g_wr(grig_t *g, uint8_t addr, const uint8_t *d, uint8_t n)
{
    uint8_t resp[STS_MAX_PACKET];
    host_write(&g->s, 1, addr, d, n, resp);
}
static void g_wr1(grig_t *g, uint8_t addr, uint8_t v) { g_wr(g, addr, &v, 1); }
static void g_goal(grig_t *g, int v)
{
    uint8_t b[2];
    sts_le_write16(b, sts_sign_mag_encode(v, 15));
    g_wr(g, STS_REG_GOAL_POSITION, b, 2);
}
static void gspd(grig_t *g)
{
    uint8_t sp[2];
    sts_le_write16(sp, 400);
    g_wr(g, STS_REG_GOAL_SPEED, sp, 2);
}
static int g_present(grig_t *g) { return sts_sign_mag_decode(host_read16(&g->s, STS_REG_PRESENT_POSITION), 15); }
static uint8_t g_rec_state(grig_t *g, int32_t *m, uint16_t *ratio)
{
    uint8_t rec[SERVO_NV_LEN];
    memset(rec, 0, sizeof rec);
    if (!nv_load(&g->ops, rec, SERVO_NV_LEN, NULL) || rec[40] != 1) return 0xFF;
    if (m) *m = (int32_t)((uint32_t)rec[44] | (uint32_t)rec[45] << 8 | (uint32_t)rec[46] << 16 | (uint32_t)rec[47] << 24);
    if (ratio) *ratio = (uint16_t)(rec[48] | rec[49] << 8);
    return rec[41];
}
static void test_gear(void)
{
    static grig_t g, h;
    static fakeflash_t saved_clean, saved_armed;
    memset(&g.fl, 0xFF, sizeof g.fl.mem); g.fl.erases = 0; g.fl.cut_after_bytes = -1;
    g_boot(&g, 1234.0f, 1000);
    g_run(&g, 10, true);
    CHECK(g.s.geared && g.s.gear_n == 10.0f && g.s.ct.mem[STS_REG_TURN_STATE] == STS_TURN_UNTRUSTED,
          "gear: ratio 10 latched; no record yet -> Turn_State untrusted (2)");
    CHECK(g_present(&g) == 123, "gear: Present is in JOINT units (motor J 1234 -> 123)");
    g_wr1(&g, STS_REG_LOCK, 0);
    uint8_t off0[2] = { 0, 0 };
    g_wr(&g, STS_REG_POSITION_OFFSET, off0, 2);
    CHECK(g.s.ct.mem[STS_REG_TURN_STATE] == STS_TURN_TRUSTED, "gear: Homing_Offset write re-trusts the turn count (reg 67 = 1 at once)");
    /* Homing_Offset 100: immediate read, no tick in between */
    uint8_t off100[2];
    sts_le_write16(off100, sts_sign_mag_encode(100, 11));
    g_wr(&g, STS_REG_POSITION_OFFSET, off100, 2);
    CHECK(g_present(&g) == 23, "gear: Homing_Offset write then immediate read = joint - offset (123 - 100)");
    g_run(&g, 5, true);
    CHECK(g_present(&g) == 23, "gear: ... and the tick keeps it");
    g_wr(&g, STS_REG_POSITION_OFFSET, off0, 2);
    g_run(&g, 5, true);
    uint8_t maxl[2];
    sts_le_write16(maxl, 2500);
    g_wr(&g, STS_REG_MAX_ANGLE_LIMIT, maxl, 2);
    g_wr1(&g, STS_REG_LOCK, 1);

    /* a move of ~4.9 motor revs, Present tracking the joint across every motor-rev boundary */
    g_wr1(&g, STS_REG_TORQUE_ENABLE, 1);
    g_run(&g, 700, true);
    CHECK(fabsf(g.p.shaft_j - 1234.0f) < 2.0f && g.s.mo.slips == 0,
          "gear: enable holds the exact motor angle (no snap of up to N/2 motor J)");
    g_goal(&g, 2000);
    g_run(&g, 4, true);
    CHECK(fabsf(g.s.mo.vmax - 8000.0f) < 1.0f && fabsf(g.s.mo.amax - 25400.0f) < 1.0f,
          "gear: Goal_Speed 0 / Accel 0 default to 800 joint/s, 2540 joint/s^2 -> 8000 J/s, 25400 J/s^2");
    uint8_t sp[2];
    sts_le_write16(sp, 400);                          /* 4000 J/s: the test plant tops out near 6600 J/s */
    g_wr(&g, STS_REG_GOAL_SPEED, sp, 2);
    bool track = true;
    float vpk = 0.0f;
    for (int i = 0; i < 12000; i += 100) {
        g_run(&g, 100, true);
        if (fabsf((float)g_present(&g) - g.p.shaft_j / 10.0f) > 1.6f) track = false;
        float v = fabsf((float)sts_sign_mag_decode(host_read16(&g.s, STS_REG_PRESENT_SPEED), 15));
        if (v > vpk) vpk = v;
    }
    CHECK(track, "gear: Present tracks shaft/10 within a joint unit all the way, across motor-rev boundaries");
    CHECK(abs(g_present(&g) - 2000) <= 1 && fabsf(g.p.shaft_j - 20000.0f) < 15.0f && g.s.mo.slips == 0 && g.s.fault == 0,
          "gear: Goal 2000 reached (+-1), shaft turned 4.9 motor revs");
    CHECK(vpk > 250.0f && vpk < 450.0f, "gear: Present_Speed is in joint units/s (peak ~400 at Goal_Speed 400 = motor 4000 J/s)");
    sts_le_write16(sp, 500);
    g_wr(&g, STS_REG_GOAL_SPEED, sp, 2);
    g_run(&g, 4, true);
    CHECK(fabsf(g.s.mo.vmax - 5000.0f) < 1.0f, "gear: Goal_Speed 500 joint/s -> 5000 motor J/s");
    sts_le_write16(sp, 400);
    g_wr(&g, STS_REG_GOAL_SPEED, sp, 2);
    g_goal(&g, 3500);                                 /* Max_Angle_Limit 2500 */
    g_run(&g, 6000, true);
    CHECK(abs(g_present(&g) - 2500) <= 1, "gear: angle limit 2500 (joint units) clamps a goal of 3500");

    /* CLEAN record after 1 s still: trusted, M = the real count, ratio stored */
    g_goal(&g, 2000);
    g_run(&g, 6000, true);
    int32_t m = 0; uint16_t rr = 0;
    CHECK(g_rec_state(&g, &m, &rr) == SERVO_REC_CLEAN && rr == 1000 && abs(m - (int32_t)(g.p.shaft_j * 4.0f)) <= 8,
          "gear: CLEAN-trusted record written once still (M within 2 J of the shaft, ratio 1000)");
    memcpy(&saved_clean, &g.fl, sizeof saved_clean);
    int erases0 = g.fl.erases, saves_before = 0;
    (void)saves_before;
    g_run(&g, 4000, true);
    CHECK(g.fl.erases == erases0 && g_rec_state(&g, NULL, NULL) == SERVO_REC_CLEAN, "gear: holding still writes nothing more");
    int present_then = g_present(&g);
    float shaft_then = g.p.shaft_j;

    /* power cycle at rest: same joint angle, trusted; also with the shaft moved by hand a bit */
    for (int k = 0; k < 3; k++) {
        float dj = k == 0 ? 0.0f : (k == 1 ? 400.0f : -400.0f);   /* +-0.1 motor rev */
        memcpy(&h.fl, &saved_clean, sizeof h.fl);
        g_boot(&h, shaft_then + dj, 0);
        g_run(&h, 10, true);
        int want = (int)lroundf((shaft_then + dj) / 10.0f);
        CHECK(abs(g_present(&h) - want) <= 1 && h.s.ct.mem[STS_REG_TURN_STATE] == STS_TURN_TRUSTED,
              k == 0 ? "gear: power cycle at rest restores the joint angle, Turn_State trusted"
                     : (k == 1 ? "gear: power cycle with the shaft turned +0.1 motor rev still restores it"
                                : "gear: ... and -0.1 motor rev"));
    }
    CHECK(abs(g_present(&h) - (present_then - 40)) <= 1, "gear: restored angle is the multi-turn one (not just angle mod one motor rev)");

    /* ARMED before leaving the band: the move is held until the record is acknowledged */
    memcpy(&h.fl, &saved_clean, sizeof h.fl);
    g_boot(&h, shaft_then, 0);
    g_run(&h, 10, true);
    g_wr1(&h, STS_REG_TORQUE_ENABLE, 1);
    g_run(&h, 700, true);
    gspd(&h);
    g_goal(&h, present_then + 500);                   /* +5000 motor J */
    g_run(&h, 6000, false);                           /* the flash service is not running */
    CHECK(h.s.nv_req == 1 && fabsf(h.p.shaft_j - shaft_then) < SERVO_TURN_HOLD + 20.0f,
          "gear: leaving the band requests ARMED and the move is HELD (shaft stays within the hold clamp)");
    uint8_t rec[SERVO_NV_LEN];
    CHECK(servo_nv_take(&h.s, rec) && rec[41] == SERVO_REC_ARMED, "gear: the requested record is ARMED");
    nv_save(&h.ops, rec, SERVO_NV_LEN);
    servo_nv_done(&h.s);
    g_run(&h, 7000, true);
    CHECK(abs(g_present(&h) - (present_then + 500)) <= 1, "gear: after the acknowledge the move completes");
    CHECK(g_rec_state(&h, NULL, NULL) == SERVO_REC_CLEAN, "gear: ... and a CLEAN record follows once still");

    /* torn ARMED write: old CLEAN survives, move had not started -> trusted. torn CLEAN after ARMED -> untrusted */
    memcpy(&h.fl, &saved_clean, sizeof h.fl);
    g_boot(&h, shaft_then, 0);
    g_run(&h, 10, true);
    g_wr1(&h, STS_REG_TORQUE_ENABLE, 1);
    g_run(&h, 700, true);
    gspd(&h);
    g_goal(&h, present_then + 500);
    g_run(&h, 100, false);
    h.fl.cut_after_bytes = 100;                       /* power dies inside the ARMED program */
    CHECK(servo_nv_take(&h.s, rec), "gear: torn: ARMED requested");
    nv_save(&h.ops, rec, SERVO_NV_LEN);
    h.fl.cut_after_bytes = -1;
    float held = h.p.shaft_j;                         /* power is gone here; the move never started */
    memcpy(&g.fl, &h.fl, sizeof g.fl);
    g_boot(&g, held, 0);
    g_run(&g, 10, true);
    CHECK(g.s.ct.mem[STS_REG_TURN_STATE] == STS_TURN_TRUSTED && abs(g_present(&g) - (int)lroundf(held / 10.0f)) <= 1,
          "gear: torn ARMED write -> previous CLEAN record loads: trusted, right angle");
    memcpy(&h.fl, &saved_clean, sizeof h.fl);
    g_boot(&h, shaft_then, 0);
    g_run(&h, 10, true);
    g_wr1(&h, STS_REG_TORQUE_ENABLE, 1);
    g_run(&h, 700, true);
    gspd(&h);
    g_goal(&h, present_then + 500);
    g_run(&h, 3000, true);                            /* ARMED written, move under way */
    CHECK(g_rec_state(&h, NULL, NULL) == SERVO_REC_ARMED, "gear: a move in progress leaves an ARMED record in flash");
    memcpy(&saved_armed, &h.fl, sizeof saved_armed);
    float mid = h.p.shaft_j;                          /* power lost mid-move */
    memcpy(&g.fl, &saved_armed, sizeof g.fl);
    g_boot(&g, mid, 0);
    g_run(&g, 10, true);
    {   /* the joint moved > 1/2 motor rev since the clean record: the estimate may be a whole motor rev (409.6 joint units) off */
        float d = fmodf(mid / 10.0f - (float)g_present(&g), 409.6f);
        if (d < 0.0f) d = -d;
        CHECK(g.s.ct.mem[STS_REG_TURN_STATE] == STS_TURN_UNTRUSTED && (d < 1.6f || d > 408.0f),
              "gear: power lost mid-move -> ARMED record: untrusted, angle right modulo one motor rev");
    }
    g_run(&g, 2500, true);
    CHECK(g_rec_state(&g, NULL, NULL) == SERVO_REC_UNTRUSTED, "gear: untrusted boot still records its current count once still");
    g_wr1(&g, STS_REG_TURN_STATE, 2);
    CHECK(g.s.ct.mem[STS_REG_TURN_STATE] == STS_TURN_UNTRUSTED, "gear: writing 2 to Turn_State does nothing");
    g_wr1(&g, STS_REG_TURN_STATE, 1);
    CHECK(g.s.ct.mem[STS_REG_TURN_STATE] == STS_TURN_TRUSTED, "gear: writing 1 to Turn_State re-trusts");
    g_run(&g, 2500, true);
    CHECK(g_rec_state(&g, NULL, NULL) == SERVO_REC_CLEAN, "gear: re-trust is recorded as a CLEAN-trusted record");

    /* torn CLEAN write after a move: ARMED stays -> untrusted at boot */
    memcpy(&h.fl, &saved_clean, sizeof h.fl);
    g_boot(&h, shaft_then, 0);
    g_run(&h, 10, true);
    g_wr1(&h, STS_REG_TORQUE_ENABLE, 1);
    g_run(&h, 700, true);
    gspd(&h);
    g_goal(&h, present_then + 500);
    g_run(&h, 5, true);                               /* ARMED goes out, the move starts */
    for (int i = 0; i < 20000 && h.s.nv_req != 2; i++) g_run(&h, 1, false);   /* flash service stalls until CLEAN is wanted */
    CHECK(h.s.nv_req == 2, "gear: torn CLEAN: a CLEAN request appears once the move is done and still");
    uint8_t st_before = g_rec_state(&h, NULL, NULL);
    h.fl.cut_after_bytes = 100;                       /* power dies inside the CLEAN program */
    if (servo_nv_take(&h.s, rec)) nv_save(&h.ops, rec, SERVO_NV_LEN);
    h.fl.cut_after_bytes = -1;
    memcpy(&g.fl, &h.fl, sizeof g.fl);
    g_boot(&g, h.p.shaft_j, 0);
    g_run(&g, 10, true);
    CHECK(st_before == SERVO_REC_ARMED && g.s.ct.mem[STS_REG_TURN_STATE] == STS_TURN_UNTRUSTED,
          "gear: torn CLEAN write -> the ARMED record is still the newest valid: untrusted");

    /* no block while geared, and a ratio mismatch, are untrusted */
    memset(&h.fl.mem, 0xFF, sizeof h.fl.mem); h.fl.cut_after_bytes = -1;
    g_boot(&h, 500.0f, 1000);
    g_run(&h, 5, true);
    CHECK(h.s.ct.mem[STS_REG_TURN_STATE] == STS_TURN_UNTRUSTED, "gear: geared with no turn block -> untrusted");
    memcpy(&h.fl, &saved_clean, sizeof h.fl);
    g_boot(&h, shaft_then, 0);
    h.s.ct.mem[STS_REG_GEAR_RATIO] = 0xF4; h.s.ct.mem[STS_REG_GEAR_RATIO + 1] = 0x01;   /* 5.00 stored != 10.00 in the block */
    g_run(&h, 5, true);
    CHECK(h.s.ct.mem[STS_REG_TURN_STATE] == STS_TURN_UNTRUSTED, "gear: ratio differs from the stored block -> untrusted");

    /* ratio change while limp invalidates; Motor_Direction does not */
    memcpy(&h.fl, &saved_clean, sizeof h.fl);
    g_boot(&h, shaft_then, 0);
    g_run(&h, 10, true);
    uint8_t one = 1;
    g_wr1(&h, STS_REG_LOCK, 0);
    g_wr(&h, STS_REG_MOTOR_DIR, &one, 1);
    g_run(&h, 10, true);
    CHECK(h.s.ct.mem[STS_REG_TURN_STATE] == STS_TURN_TRUSTED, "gear: Motor_Direction write does NOT invalidate the turn count");
    uint8_t r5[2];
    sts_le_write16(r5, 500);
    g_wr(&h, STS_REG_GEAR_RATIO, r5, 2);
    g_run(&h, 10, true);
    int32_t ang = (int32_t)(shaft_then * 4.0f) % 16384;
    CHECK(h.s.ct.mem[STS_REG_TURN_STATE] == STS_TURN_UNTRUSTED && abs(g_present(&h) - (int)lroundf((float)ang / 4.0f / 5.0f)) <= 1,
          "gear: ratio change while limp: untrusted, Present re-based on the raw angle at the new ratio");
    g_run(&h, 2500, true);
    uint16_t rr2 = 0;
    CHECK(g_rec_state(&h, NULL, &rr2) == SERVO_REC_UNTRUSTED && rr2 == 500, "gear: ... and a CLEAN-untrusted record at the new ratio is written");
    sts_le_write16(r5, 100);
    g_wr(&h, STS_REG_GEAR_RATIO, r5, 2);
    g_run(&h, 10, true);
    CHECK(!h.s.geared && h.s.ct.mem[STS_REG_TURN_STATE] == STS_TURN_NONE, "gear: ratio back to 1 -> not geared, Turn_State 0");

    /* ratio 1: no turn state, no flash requests, whatever it does */
    memset(&h.fl.mem, 0xFF, sizeof h.fl.mem);
    g_boot(&h, 1234.0f, 0);
    g_run(&h, 10, false);
    g_wr1(&h, STS_REG_TORQUE_ENABLE, 1);
    g_run(&h, 700, false);
    g_goal(&h, 3000);
    bool req = false;
    for (int i = 0; i < 8000; i++) { g_run(&h, 1, false); if (h.s.nv_req || h.s.nv_inflight) req = true; }
    CHECK(!req && !h.s.geared && h.s.ct.mem[STS_REG_TURN_STATE] == 0 && abs(g_present(&h) - 3000) <= 1,
          "gear: ratio 1: no turn state, no record requests, Present is motor J as before");
}
int main(void)
{
    test_mt6701();
    test_tmc();
    test_units();
    test_nvstore();
    test_motion();
    test_servo();
    test_homing();
    test_zero_invariant();
    test_direction();
    test_stored_dir();
    test_arm();
    test_stream();
    test_playout();
    test_playout_drop();
    test_geared();
    test_coupler();
    test_closed_loop();
    test_torque_off_unchanged();
    test_tt_align();
    test_tt_torque_curve();
    test_tt_capture_latency();
    test_tt_damp_spin_vel();
    test_tt_handover_after_turns();
    test_tt_faults_and_handover();
    test_tt_ident_gating();
    test_tt_ident_run();
    test_tt_ident_abort_window();
    test_tt_ident_clamps();
    test_ls_slope_quantized();
    test_damper_delay_match();
    test_damper_deadband_reg();
    test_damper_high_gain_arm();
    test_kp_range();
    test_gear();
    printf("\n%d/%d checks passed\n", checks - failures, checks);
    return failures ? 1 : 0;
}
