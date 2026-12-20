/* stream_eval.c — parameter sweeps for STREAM_PLAYOUT.md. `make stream-eval` (not part of make test).
 * usage: stream_eval table | sweep */
#include "stream_sim.h"
#include <stdio.h>
#include <string.h>
static int g_stamps = 0;
static const float AMP = 280.0f, PERIOD = 6.0f;   /* +-140 counts, peak 147 counts/s: the bench elbow circle */
static void row(const char *name, const ss_in_t *in)
{
    ss_out_t r = ss_run(in);
    printf("%-9s dly %3.0f/%3.0f | vrip %5.1f/%5.1f | arip %5.0f/%5.0f | jrip %6.0f | vpk %3.0f/%3.0f | stall+v %3.0f err %4.1f | os %3.1f | sl %lu f%u\n",
           name, r.tgt_delay_ms, r.shaft_delay_ms, r.tgt_vrip, r.shaft_vrip, r.tgt_arip, r.shaft_arip, r.shaft_jrip,
           r.tgt_vpeak, r.shaft_vpeak, r.stall_over, r.stall_err, r.overshoot, (unsigned long)r.slips, r.fault);
}
static ss_in_t mk(int mode, float hz, bool jit, bool tb, int plant, const servo_cfg_t *c)
{
    ss_in_t in = { .mode = (uint8_t)mode, .rate_hz = hz, .jitter = jit, .sd_ms = 6.0f, .stalls = true,
                   .time_based = tb, .amp = AMP, .period_s = PERIOD, .dur_s = 13.5f, .plant = plant, .cfg = c, .stamps = g_stamps != 0 };
    return in;
}
static void table(void)
{
    puts("columns: delay target/shaft ms | speed ripple target/shaft counts/s | accel ripple | shaft jerk ripple | peak speed target/shaft | after-stall excess speed, worst pos error | end overshoot | slips fault");
    for (int plant = 1; plant >= 0; plant--)
    for (int tb = 1; tb >= 0; tb--) {
        const struct { const char *n; float hz; bool jit; } sc[] = {
            { "steady 40 Hz", 40.0f, false }, { "jitter 40 Hz", 40.0f, true }, { "jitter 15 Hz", 15.0f, true } };
        for (int k = 0; k < 3; k++) {
            if (!tb && !sc[k].jit && k == 0) continue;     /* steady timing: both host kinds are identical */
            printf("=== plant %d (%s)  %s host  %s ===\n", plant, plant ? "stiff/geared" : "direct-drive arm", tb ? "time-based" : "index-based", sc[k].n);
            for (int mode = 0; mode <= 3; mode++) {
                ss_in_t in = mk(mode > 2 ? 2 : mode, sc[k].hz, sc[k].jit, tb, plant, NULL);
                in.stamps = mode == 3;
                const char *nm[] = { "off", "linear", "playout", "+stamp" };
                row(nm[mode], &in);
            }
        }
    }
}
/* one line per config: shaft speed ripple / shaft delay / stall excess across the scenarios */
static void sweep_line(const char *name, const servo_cfg_t *c, int plant)
{
    const struct { float hz; bool jit, tb; } sc[] = {
        { 40, false, true }, { 40, true, true }, { 40, true, false }, { 15, true, true }, { 15, true, false } };
    printf("%-30s", name);
    float worst_over = 0.0f;
    for (unsigned k = 0; k < 5; k++) {
        ss_in_t in = mk(2, sc[k].hz, sc[k].jit, sc[k].tb, plant, c);
        ss_out_t r = ss_run(&in);
        printf(" | %5.1f/%5.1f d%3.0f", r.shaft_vrip, r.tgt_vrip, r.shaft_delay_ms);
        if (r.stall_over > worst_over) worst_over = r.stall_over;
    }
    printf(" | stall+v %5.1f\n", worst_over);
}
static void sweep(int plant)
{
    printf("plant %d   cols: steady40(tb) | jit40(tb) | jit40(idx) | jit15(tb) | jit15(idx): shaft vrip / target vrip / shaft delay ms\n", plant);
    for (int m = 0; m <= 1; m++) {
        ss_in_t in = mk(m, 40, true, true, plant, NULL); (void)in;
    }
    const struct { const char *n; float hz; bool jit, tb; } sc[] = { {"", 0,0,0} }; (void)sc;
    for (int mode = 0; mode <= 1; mode++) {
        printf("%-30s", mode ? "mode 1 linear segments" : "mode 0 off");
        const struct { float hz; bool jit, tb; } s5[] = { { 40, false, true }, { 40, true, true }, { 40, true, false }, { 15, true, true }, { 15, true, false } };
        float wo = 0;
        for (unsigned k = 0; k < 5; k++) {
            ss_in_t in = mk(mode, s5[k].hz, s5[k].jit, s5[k].tb, plant, NULL);
            ss_out_t r = ss_run(&in);
            printf(" | %5.1f/%5.1f d%3.0f", r.shaft_vrip, r.tgt_vrip, r.shaft_delay_ms);
            if (r.stall_over > wo) wo = r.stall_over;
        }
        printf(" | stall+v %5.1f\n", wo);
    }
    char nm[64];
    servo_cfg_t c;
    const float wns[] = { 0.0f, 3.0f, 5.0f, 8.0f, 12.0f, 20.0f };
    for (int herm = 0; herm < 2; herm++)
    for (int lead = 1; lead >= 0; lead--)
    for (unsigned w = 0; w < 6; w++) {
        if (wns[w] == 0.0f && lead == 0) continue;
        servo_cfg_default(&c);
        c.pl_hermite = herm; c.pl_lead = lead; c.pl_wn_hz = wns[w];
        snprintf(nm, sizeof nm, "%s lead%d wn%2.0f", herm ? "herm" : "lin ", lead, wns[w]);
        sweep_line(nm, &c, plant);
    }
}
static void setk(servo_cfg_t *c, const char *kv)
{
    char k[32]; float v;
    if (sscanf(kv, "%31[^=]=%f", k, &v) != 2) { fprintf(stderr, "bad %s\n", kv); exit(2); }
    if (!strcmp(k, "delay")) c->pl_delay_T = v; else if (!strcmp(k, "kappa")) c->pl_kappa = v;
    else if (!strcmp(k, "wn")) c->pl_wn_hz = v; else if (!strcmp(k, "coast")) c->pl_coast_ms = v;
    else if (!strcmp(k, "herm")) c->pl_hermite = v != 0; else if (!strcmp(k, "lead")) c->pl_lead = v != 0;
    else if (!strcmp(k, "vcap")) c->pl_vcap_x = v; else if (!strcmp(k, "vfloor")) c->pl_vfloor = v;
    else if (!strcmp(k, "stamp")) g_stamps = (int)v; else if (!strcmp(k, "kstamp")) c->pl_kappa_stamp = v;
    else if (!strcmp(k, "dmin")) c->pl_dmin_T = v; else { fprintf(stderr, "unknown %s\n", k); exit(2); }
}
/* run <plant> <mode> key=val...: one line, five scenarios: shaft vrip/target vrip/shaft delay, then worst stall excess speed / pos err */
static void runcfg(int plant, int mode, int nkv, char **kv)
{
    servo_cfg_t c; servo_cfg_default(&c);
    for (int i = 0; i < nkv; i++) setk(&c, kv[i]);
    const struct { float hz; bool jit, tb; const char *n; } sc[] = {
        { 40, false, true, "st40" }, { 40, true, true, "j40t" }, { 40, true, false, "j40i" }, { 15, true, true, "j15t" }, { 15, true, false, "j15i" } };
    for (unsigned k = 0; k < 5; k++) {
        ss_in_t in = mk(mode, sc[k].hz, sc[k].jit, sc[k].tb, plant, &c);
        ss_out_t r = ss_run(&in);
        printf(" %s %4.1f/%4.1f d%3.0f", sc[k].n, r.shaft_vrip, r.tgt_vrip, r.shaft_delay_ms);
        if (sc[k].jit) printf(" S+%3.0f/%3.1f", r.stall_over, r.stall_err);
        printf(" os%3.1f", r.overshoot);
        printf(" |");
    }
    printf("\n");
}
int main(int argc, char **argv)
{
    if (argc > 3 && !strcmp(argv[1], "run")) { runcfg(atoi(argv[2]), atoi(argv[3]), argc - 4, argv + 4); return 0; }
    if (argc > 1 && !strcmp(argv[1], "one")) {   /* one wn lead hz jit tb plant */
        servo_cfg_t c; servo_cfg_default(&c);
        c.pl_wn_hz = (float)atof(argv[2]); c.pl_lead = atoi(argv[3]);
        ss_in_t in = mk(2, (float)atof(argv[4]), atoi(argv[5]), atoi(argv[6]), atoi(argv[7]), &c);
        row("one", &in); return 0;
    }
    if (argc > 1 && !strcmp(argv[1], "sweep")) { sweep(argc > 2 ? atoi(argv[2]) : 0); return 0; }
    table();
    return 0;
}
