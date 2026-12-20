/* main.c — step_servo RP2040 firmware: an STS3215-compatible closed-loop stepper.
 *
 * core0: Feetech bus (UART0, IRQ RX), EEPROM persistence, LED, USB status line.
 * core1: 2 kHz control loop — MT6701 read, VSYS/temperature ADC, TMC2209
 *        management, servo_tick(), STEP bursts, EN/fan outputs.
 * Shared state is the servo_t; access is guarded by a critical section that is
 * only held for register copies (never across maths or I/O).
 */
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/flash.h"
#include "pico/sync.h"
#include "hardware/adc.h"
#include "hardware/gpio.h"
#include "hardware/watchdog.h"

#include "pins.h"
#include "hw.h"
#include "servo.h"
#include "servo_units.h"
#include "nvstore.h"

#define TICK_US          500u
#define EEPROM_LEN       40u
#define VSYS_DIV_NUM     492u          /* 200k/51k -> /4.92 */
#define VSYS_DIV_DEN     100u
#define NV_SAVE_QUIET_MS 300u

servo_t g_servo;
static critical_section_t g_cs;

static volatile uint32_t g_core1_ticks;
static volatile uint32_t g_tick_overruns;
static volatile uint32_t g_tick_max_us;
static volatile uint16_t g_vsys_mv;
static volatile int16_t  g_temp_c;

static void cs_lock(void *ctx)   { critical_section_enter_blocking((critical_section_t *)ctx); }
static void cs_unlock(void *ctx) { critical_section_exit((critical_section_t *)ctx); }

/* ------------------------------------------------------------ core1: motion */
static uint16_t read_vsys_mv(void)
{
    adc_select_input(2);                                   /* GP28 = ADC2 */
    uint32_t raw = adc_read();
    return (uint16_t)(raw * 3300u / 4095u * VSYS_DIV_NUM / VSYS_DIV_DEN);
}

static int16_t read_temp_c(void)
{
    adc_select_input(4);                                   /* on-die sensor */
    float v = (float)adc_read() * 3.3f / 4095.0f;
    return (int16_t)(27.0f - (v - 0.706f) / 0.001721f);    /* RP2040 datasheet formula */
}

static void core1_main(void)
{
    flash_safe_execute_core_init();                        /* lets core0 pause us for flash writes */

    stepgen_init(TICK_US);
    enc_init();
    drv_init();

    uint32_t next = time_us_32() + TICK_US;
    uint32_t n = 0;
    uint16_t vsys = read_vsys_mv();
    int16_t  temp = read_temp_c();
    bool     en_state = false;
    uint8_t  burst_k = 1;          /* torque-test mode only: encoder reads per tick (1 = normal) */
    bool     bunched = false;

    for (;;) {
        if (burst_k > 1) {                                 /* test mode: oversample while idle */
            while ((int32_t)(time_us_32() - next) < 0) enc_burst_poll(next);
        } else {
            while ((int32_t)(time_us_32() - next) < 0) tight_loop_contents();
        }
        uint32_t t0 = time_us_32();
        next += TICK_US;
        if ((int32_t)(t0 - next) > 0) {                    /* fell behind: resync */
            g_tick_overruns++;
            next = t0 + TICK_US;
        }

        servo_in_t in;
        memset(&in, 0, sizeof in);
        mt6701_frame_t f;
        in.enc_n = 0;
        if (burst_k > 1) in.enc_n = (uint8_t)enc_burst_take(burst_k, in.enc_burst, in.enc_burst_t_us);
        if (in.enc_n > 0) {                                /* test mode: oversampled encoder */
            in.enc_ok = true;
            in.enc_angle = in.enc_burst[in.enc_n - 1];
        } else {
            in.enc_ok = enc_read(&f);
            in.enc_angle = f.angle;
        }
        in.now_us = t0;
        in.mscnt_ok = drv_mscnt(&in.mscnt, &in.mscnt_seq, &in.mscnt_t_us);

        if ((n & 1u) == 0) vsys = read_vsys_mv();          /* 1 kHz */
        if ((n % 200u) == 100u) temp = read_temp_c();      /* 10 Hz */
        in.vsys_mv = vsys;
        in.temp_c = temp;

        bool power_ok = vsys >= g_servo.cfg.min_motor_mv;
        in.drv_ready = drv_state() == DRV_READY;
        in.drv_status = drv_status();

        servo_out_t out;
        servo_tick(&g_servo, &in, &out);

        if (out.want_mscnt) drv_request_mscnt();
        if (out.bunch != bunched) { stepgen_set_bunched(out.bunch); bunched = out.bunch; }
        burst_k = out.burst_k;
        drv_poll(time_us_32(), power_ok, out.irun_cs);

        if (out.enable != en_state) {
            gpio_put(PIN_EN, out.enable ? 0 : 1);          /* EN active low */
            en_state = out.enable;
        }
        if (en_state) stepgen_emit(out.steps);
        gpio_put(PIN_FAN_PWM, out.fan);

        g_vsys_mv = vsys;
        g_temp_c = temp;
        uint32_t dt = time_us_32() - t0;
        if (dt > g_tick_max_us) g_tick_max_us = dt;
        g_core1_ticks = ++n;
    }
}

/* ------------------------------------------------------------ core0: bus + housekeeping */
static uint8_t  saved_ee[EEPROM_LEN];
static uint32_t ee_changed_ms;
static bool     ee_dirty;

static void eeprom_housekeeping(uint32_t now_ms)
{
    uint8_t cur[EEPROM_LEN];
    bool torque;
    cs_lock(&g_cs);
    memcpy(cur, g_servo.ct.mem, EEPROM_LEN);
    torque = g_servo.ct.mem[STS_REG_TORQUE_ENABLE] != 0;
    cs_unlock(&g_cs);

    if (memcmp(cur, saved_ee, EEPROM_LEN) != 0) {
        if (!ee_dirty) ee_dirty = true;
        ee_changed_ms = now_ms;
        memcpy(saved_ee, cur, EEPROM_LEN);   /* track latest; persisted below */
        return;
    }
    /* settled for a while and limp: write it. Sector erase can take up to
     * ~400 ms on a W25Q16 with interrupts off (bus bytes arriving meanwhile are
     * lost; the host retries), so feed the watchdog first and give it slack. */
    if (ee_dirty && !torque && now_ms - ee_changed_ms >= NV_SAVE_QUIET_MS) {
        watchdog_update();
        if (g_servo.geared) {          /* geared: the record also carries the turn block */
            uint8_t rec[SERVO_NV_LEN];
            servo_nv_snapshot(&g_servo, rec);
            nv_save(nv_flash_ops(), rec, SERVO_NV_LEN);
        } else {
            nv_save(nv_flash_ops(), cur, EEPROM_LEN);
        }
        watchdog_update();
        ee_dirty = false;
    }
}

int main(void)
{
    /* outputs safe before anything else */
    gpio_init(PIN_EN);        gpio_set_dir(PIN_EN, GPIO_OUT);        gpio_put(PIN_EN, 1);
    gpio_init(PIN_FAN_PWM);   gpio_set_dir(PIN_FAN_PWM, GPIO_OUT);   gpio_put(PIN_FAN_PWM, 0);
    gpio_init(PIN_STATUS_LED);gpio_set_dir(PIN_STATUS_LED, GPIO_OUT);gpio_put(PIN_STATUS_LED, 1);
    gpio_init(PIN_DRV_DIAG);  gpio_set_dir(PIN_DRV_DIAG, GPIO_IN);
    gpio_init(PIN_DRV_INDEX); gpio_set_dir(PIN_DRV_INDEX, GPIO_IN);

    usb_init();                           /* TinyUSB: CDC0 console + CDC1 STS port */
    stdio_init_all();                     /* printf -> CDC0 (UART0 is the bus) */
    adc_init();
    adc_gpio_init(PIN_VSYS_SENSE);
    adc_set_temp_sensor_enabled(true);

    critical_section_init(&g_cs);
    servo_cfg_t cfg;
    servo_cfg_default(&cfg);
    servo_init(&g_servo, &cfg, cs_lock, cs_unlock, &g_cs);

    uint8_t ee[SERVO_NV_LEN];             /* 40 EEPROM bytes + 12-byte turn block (zeros if absent) */
    memset(ee, 0, sizeof ee);
    uint32_t seq = 0;
    bool loaded = nv_load(nv_flash_ops(), ee, SERVO_NV_LEN, &seq);
    if (loaded) {
        servo_apply_eeprom(&g_servo, ee, EEPROM_LEN);
        servo_apply_turn(&g_servo, ee + EEPROM_LEN);
    }
    memcpy(saved_ee, g_servo.ct.mem, EEPROM_LEN);
    g_servo.ct.mem[STS_REG_LOCK] = 1;     /* RAM register: always boot locked */

    bus_init(sts_baud_from_index(g_servo.ct.mem[STS_REG_BAUD_RATE]));

    multicore_launch_core1(core1_main);
    watchdog_enable(1000, true);          /* > worst-case flash sector erase */

    uint32_t last_core1 = 0, last_wd_ms = 0, last_print_ms = 0, last_led_ms = 0, last_ee_ms = 0;
    uint32_t line_samples = 0, line_hi_samples = 0;
    bool led = false;
    for (;;) {
        bus_poll();
        usb_poll();
        line_samples++;                                      /* DATA duty over the last second */
        if (bus_line_level()) line_hi_samples++;

        uint32_t now_ms = to_ms_since_boot(get_absolute_time());
        if (now_ms - last_wd_ms >= 50) {                     /* feed only while core1 runs */
            last_wd_ms = now_ms;
            uint32_t c1 = g_core1_ticks;
            if (c1 != last_core1) watchdog_update();
            last_core1 = c1;
        }
        {   /* multi-turn records (geared only): serviced every pass, a held move waits on it */
            uint8_t rec[SERVO_NV_LEN];
            if (servo_nv_take(&g_servo, rec)) {
                watchdog_update();
                nv_save(nv_flash_ops(), rec, SERVO_NV_LEN);
                watchdog_update();
                servo_nv_done(&g_servo);
            }
        }
        if (now_ms - last_ee_ms >= 50) {
            last_ee_ms = now_ms;
            eeprom_housekeeping(now_ms);
        }

        uint8_t st = g_servo.status;
        uint32_t blink = (g_servo.fault != 0) ? 100u : (g_servo.torque_on ? 250u : 1000u);
        if (now_ms - last_led_ms >= blink / 2u) {
            last_led_ms = now_ms;
            led = !led;
            gpio_put(PIN_STATUS_LED, led);
        }
        if (now_ms - last_print_ms >= 1000u) {
            last_print_ms = now_ms;
            printf("id=%u pos=%u goal=%d tq=%u st=0x%02X fault=0x%X vsys=%umV T=%dC drv=%d ds=0x%08lX chop=0x%08lX "
                   "dir=%d%s slope=%.2f rx=%lu tx=%lu bus[line=%d hi%%=%lu bytes=%lu fe=%lu brk=%lu] usb=%lu/%lu slips=%lu tick_max=%luus ovr=%lu nv=%s tn=%u M=%ld\n",
                   g_servo.ct.mem[STS_REG_ID],
                   sts_ct_get_u16(&g_servo.ct, STS_REG_PRESENT_POSITION),
                   (int)sts_sign_mag_decode(sts_ct_get_u16(&g_servo.ct, STS_REG_GOAL_POSITION), 15),
                   g_servo.ct.mem[STS_REG_TORQUE_ENABLE], st, g_servo.fault,
                   g_vsys_mv, g_temp_c, (int)drv_state(), (unsigned long)drv_status(), (unsigned long)drv_chopconf(),
                   (int)g_servo.dir, g_servo.dir_stored ? "(stored)" : (g_servo.dir_known ? "" : "?"),
                   (double)g_servo.probe_slope,
                   (unsigned long)bus_rx_packets(), (unsigned long)bus_tx_packets(),
                   (int)bus_line_level(), (unsigned long)(line_hi_samples * 100u / (line_samples ? line_samples : 1u)),
                   (unsigned long)bus_rx_bytes(), (unsigned long)bus_rx_ferr(), (unsigned long)bus_rx_brk(),
                   (unsigned long)usb_rx_packets(), (unsigned long)usb_tx_packets(),
                   (unsigned long)g_servo.mo.slips, (unsigned long)g_tick_max_us,
                   (unsigned long)g_tick_overruns, loaded ? "loaded" : "defaults",
                   (unsigned)g_servo.turn_state, (long)g_servo.enc_accum);
            line_samples = line_hi_samples = 0;
        }
    }
}
