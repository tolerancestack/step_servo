/* sim_pty.c — the firmware core as a virtual servo on a pseudo-terminal.
 *
 * Runs servo.c (control table + dispatcher + motion) against an ideal
 * stepper/encoder plant in real time (2 kHz), and serves the STS protocol on a
 * pty, the same way rp2040/usb.c serves it on the USB STS port. Point
 * sts_cli.py / lerobot_smoke.py / the Feetech SDK at the printed /dev/ttysNNN.
 *
 *   make sim && build/sim_pty [ID] [--dyn] [--a-full REV_S2] [--dir +-1] [--msgn +-1] [--blocked] [--tl N] [--flick]
 *
 * --dyn swaps the ideal follower for the dynamic torque-test plant (test/dyn_plant.h:
 * rotor inertia, sin torque-angle, MSCNT, burst reads) so tools/torque_*.py can run
 * end to end. A screen for crashes/logic only, never a verdict.
 *
 * Host-only test harness: no echo, no bus timing, perfect motor.
 */
#define _DARWIN_C_SOURCE
#define _XOPEN_SOURCE 600
#include <fcntl.h>
#include <signal.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#include "../core/servo.h"
#include "dyn_plant.h"

typedef struct { float shaft_j, field0; int32_t steps, step0; bool enabled; } plant_t;

static void plant_apply(plant_t *p, const servo_out_t *o)
{
    if (o->enable && !p->enabled) { p->field0 = p->shaft_j; p->step0 = p->steps; }
    p->enabled = o->enable;
    p->steps += o->steps;
    if (p->enabled) p->shaft_j = p->field0 + (p->steps - p->step0) * (4096.0f / 1600.0f);
}

static void plant_in(const plant_t *p, servo_in_t *in)
{
    int32_t ci = (int32_t)floorf(p->shaft_j * 4.0f + 0.5f) % 16384;
    if (ci < 0) ci += 16384;
    in->enc_ok = true; in->enc_angle = (uint16_t)ci;
    in->vsys_mv = 12000; in->temp_c = 30; in->drv_ready = true; in->drv_status = 0;
}

static volatile sig_atomic_t g_toggle_block;
static void on_usr1(int sig) { (void)sig; g_toggle_block = 1; }
static double now_s(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}

int main(int argc, char **argv)
{
    int fd = posix_openpt(O_RDWR | O_NOCTTY);
    if (fd < 0 || grantpt(fd) || unlockpt(fd)) { perror("pty"); return 1; }
    struct termios tio;
    tcgetattr(fd, &tio);
    cfmakeraw(&tio);
    tcsetattr(fd, TCSANOW, &tio);
    fcntl(fd, F_SETFL, O_NONBLOCK);

    static servo_t s;
    servo_cfg_t cfg;
    servo_cfg_default(&cfg);
    servo_init(&s, &cfg, NULL, NULL, NULL);
    signal(SIGUSR1, on_usr1);            /* kill -USR1 <pid>: toggle "rotor held by a lever" in --dyn mode */
    bool use_dyn = false, auto_flick = false;
    static dyn_t dp;
    dyn_init(&dp, 300.0 / 3.125);
    double a_full = 14000.0;
    int tl = 1000;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--dyn")) use_dyn = true;
        else if (!strcmp(argv[i], "--blocked")) dp.blocked = true;
        else if (!strcmp(argv[i], "--flick")) auto_flick = true;      /* inject a hand flick 1 s into every DAMP run */
        else if (!strcmp(argv[i], "--a-full") && i + 1 < argc) a_full = atof(argv[++i]);
        else if (!strcmp(argv[i], "--dir") && i + 1 < argc) dp.dir_true = atoi(argv[++i]) < 0 ? -1 : 1;
        else if (!strcmp(argv[i], "--msgn") && i + 1 < argc) dp.msgn = atoi(argv[++i]) < 0 ? -1 : 1;
        else if (!strcmp(argv[i], "--tl") && i + 1 < argc) tl = atoi(argv[++i]);
        else if (argv[i][0] != '-') s.ct.mem[STS_REG_ID] = (uint8_t)atoi(argv[i]);
    }
    dp.a_full = a_full; dp.visc = 15.0;
    if (use_dyn) {                       /* stored direction = the plant's, so there is no probe on enable */
        s.ct.mem[STS_REG_MOTOR_DIR] = dp.dir_true > 0 ? STS_MOTOR_DIR_FORWARD : STS_MOTOR_DIR_REVERSE;
        sts_ct_set_u16(&s.ct, STS_REG_TORQUE_LIMIT, (uint16_t)tl);
    }
    uint8_t burst_k = 1;
    plant_t p = { .shaft_j = 2048.0f };

    /* keep the slave side open so the master never sees EOF between clients */
    int keep = open(ptsname(fd), O_RDWR | O_NOCTTY);
    printf("virtual servo ID %u on %s\n", s.ct.mem[STS_REG_ID], ptsname(fd));
    fflush(stdout);

    sts_parser_t parser;
    sts_parser_init(&parser);
    double t_next = now_s();
    unsigned long rx = 0, tx = 0, last_print = 0;
    for (;;) {
        uint8_t buf[256];
        ssize_t n = read(fd, buf, sizeof buf);
        for (ssize_t i = 0; i < n; i++) {
            sts_packet_t pkt;
            if (sts_parser_push(&parser, buf[i], &pkt) != STS_PARSE_OK) continue;
            rx++;
            uint8_t resp[STS_MAX_PACKET], slot;
            size_t len = servo_handle_packet(&s, &pkt, resp, &slot);
            if (len && write(fd, resp, len) == (ssize_t)len) tx++;
        }
        if (g_toggle_block) { g_toggle_block = 0; dp.blocked = !dp.blocked; printf("lever %s\n", dp.blocked ? "ON" : "off"); fflush(stdout); }
        double t = now_s();
        while (t_next <= t) {
            servo_in_t in; servo_out_t out;
            if (use_dyn) {
                memset(&in, 0, sizeof in);
                in.enc_ok = true; in.vsys_mv = 12000; in.temp_c = 30; in.drv_ready = true;
                in.now_us = dp.now_us;
                in.enc_angle = dyn_raw(&dp, 0.0);
                if (burst_k > 1) {
                    in.enc_n = burst_k;
                    for (uint8_t k = 0; k < burst_k; k++) {
                        uint32_t tk = dp.now_us - (uint32_t)(burst_k - 1u - k) * 12u;
                        in.enc_burst[k] = dyn_raw_at(&dp, tk);
                        in.enc_burst_t_us[k] = tk;
                    }
                    in.enc_angle = in.enc_burst[burst_k - 1];
                }
                in.mscnt_ok = dp.ms_ok; in.mscnt = dp.ms_val; in.mscnt_seq = dp.ms_seq; in.mscnt_t_us = dp.ms_t_us;
                servo_tick(&s, &in, &out);
                dyn_mscnt_service(&dp, out.want_mscnt);
                dyn_tick(&dp, out.enable, out.steps, out.bunch, out.irun_cs, cfg.tick_s);
                burst_k = out.burst_k;
                if (auto_flick && s.tt.state == TT_RUN && s.tt.mode == 3 && s.tt.run_ticks == 2000) dp.w += 0.6 * 16384.0;
            } else {
                plant_in(&p, &in);
                servo_tick(&s, &in, &out);
                plant_apply(&p, &out);
            }
            t_next += cfg.tick_s;
        }
        if (s.ticks / 2000 != last_print) {
            last_print = s.ticks / 2000;
            printf("pos=%u goal=%d tq=%u lock=%u st=0x%02X rx=%lu tx=%lu\n",
                   sts_ct_get_u16(&s.ct, STS_REG_PRESENT_POSITION),
                   (int)sts_sign_mag_decode(sts_ct_get_u16(&s.ct, STS_REG_GOAL_POSITION), 15),
                   s.ct.mem[STS_REG_TORQUE_ENABLE], s.ct.mem[STS_REG_LOCK], s.status, rx, tx);
            fflush(stdout);
        }
        usleep(100);
    }
    close(keep);
}
