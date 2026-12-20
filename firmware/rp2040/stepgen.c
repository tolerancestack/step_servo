/* stepgen.c — STEP pulse bursts from PIO1 SM0; DIR on a plain GPIO.
 *
 * Each control tick emits |n| steps evenly spaced over ~98% of the tick, so the
 * burst finishes before the next tick's burst is queued. DIR is only changed
 * once the previous burst has finished (tracked by time), so no step is ever
 * issued with the wrong direction.
 */
#include "hw.h"
#include "pins.h"
#include "step_servo.pio.h"
#include "hardware/pio.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "pico/time.h"

#define STEP_PIO      pio1
#define STEP_SM       0u
#define STEP_PIO_HZ   25000000u
#define STEP_OVH      12u

static uint32_t g_tick_cycles;
static uint64_t g_busy_until_us;
static int      g_dir = -1;
static bool     g_bunched;          /* torque-test mode only */
#define STEP_BUNCH_PER 50u          /* 2 us between pulses = 500 kHz (limit is 6 MHz) */

void stepgen_init(uint32_t tick_us)
{
    gpio_init(PIN_DIR);
    gpio_set_dir(PIN_DIR, GPIO_OUT);
    gpio_put(PIN_DIR, 0);
    g_dir = 0;

    uint off = pio_add_program(STEP_PIO, &stepburst_program);
    pio_sm_config c = stepburst_program_get_default_config(off);
    sm_config_set_set_pins(&c, PIN_STEP, 1);
    sm_config_set_out_shift(&c, true, false, 32);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
    sm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / (float)STEP_PIO_HZ);
    pio_gpio_init(STEP_PIO, PIN_STEP);
    pio_sm_set_pins_with_mask(STEP_PIO, STEP_SM, 0, 1u << PIN_STEP);
    pio_sm_set_consecutive_pindirs(STEP_PIO, STEP_SM, PIN_STEP, 1, true);
    pio_sm_init(STEP_PIO, STEP_SM, off, &c);
    pio_sm_set_enabled(STEP_PIO, STEP_SM, true);

    g_tick_cycles = (uint32_t)((uint64_t)tick_us * STEP_PIO_HZ / 1000000u);
    g_busy_until_us = 0;
}

void stepgen_set_bunched(bool on) { g_bunched = on; }

void stepgen_emit(int32_t n)
{
    if (n == 0) return;
    int dir = n < 0 ? 1 : 0;
    uint32_t cnt = (uint32_t)(n < 0 ? -n : n);
    if (cnt > 65536u) cnt = 65536u;

    uint64_t now = time_us_64();
    if (dir != g_dir) {
        while (time_us_64() < g_busy_until_us) tight_loop_contents();
        gpio_put(PIN_DIR, (bool)dir);
        g_dir = dir;
        busy_wait_us_32(1);                     /* DIR setup before the first STEP */
        now = time_us_64();
    }

    uint32_t budget = g_tick_cycles - g_tick_cycles / 50u;   /* 98% of the tick */
    uint32_t per = budget / cnt;
    if (g_bunched && per > STEP_BUNCH_PER) per = STEP_BUNCH_PER;
    uint32_t d = per > STEP_OVH ? per - STEP_OVH : 0u;
    if (d > 0xFFFFu) d = 0xFFFFu;
    pio_sm_put_blocking(STEP_PIO, STEP_SM, ((cnt - 1u) << 16) | d);

    /* Busy only until the LAST step pulse of this burst has been issued: the
     * trailing delay after it is idle time, and DIR may change during it. (A
     * reversal happens near zero speed, so cnt is tiny and the wait is short.) */
    uint64_t start = g_busy_until_us > now ? g_busy_until_us : now;
    uint64_t last_pulse_us = ((uint64_t)(cnt - 1u) * (d + STEP_OVH) + 16u) * 1000000u / STEP_PIO_HZ + 1u;
    g_busy_until_us = start + last_pulse_us;
}
