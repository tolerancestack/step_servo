/* drv.c — TMC2209 management over a PIO UART (PIO0 SM0 TX on GP6 via 1k,
 * PIO0 SM1 RX on GP7). Non-blocking: drv_poll() runs once per control tick and
 * advances one transaction at a time.
 *
 * Init sequence (register values validated on the bench 2026-11-06):
 *   read IOIN (version 0x21) -> clear GSTAT -> GCONF = SpreadCycle |
 *   pdn_disable | multistep_filt (I_scale_analog = 0, VREF is tied to GND) ->
 *   IHOLD_IRUN -> TPOWERDOWN -> read GCONF back -> READY.
 * READY: DRV_STATUS every 20 ms, GSTAT every 500 ms (reset bit = the driver lost
 * power -> re-init), IHOLD_IRUN rewritten whenever the wanted current changes.
 * Microstepping: MS1/MS2 (both GND) still set UART address 0, but resolution
 * now comes from CHOPCONF.MRES (GCONF.mstep_reg_select = 1) = SERVO_USTEPS.
 * Sequence adds CHOPCONF write after TPOWERDOWN and a CHOPCONF.MRES readback.
 */
#include "hw.h"
#include "pins.h"
#include "tmc2209.h"
#include "step_servo.pio.h"
#include "hardware/pio.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"

#define DRV_PIO    pio0
#define SM_TX      0u
#define SM_RX      1u
#define DRV_BAUD   115200u
#define DRV_SLAVE  0u

#define GCONF_RUN  (TMC_GCONF_EN_SPREADCYCLE | TMC_GCONF_PDN_DISABLE | TMC_GCONF_MULTISTEP_FILT | \
                    TMC_GCONF_MSTEP_REG_SEL)

typedef enum { X_IDLE, X_READ, X_WRITE } xact_t;

typedef enum {
    S_OFF, S_PING, S_CLR_GSTAT, S_GCONF, S_IHOLD, S_TPD, S_CHOP, S_VERIFY, S_VERIFY_CHOP,
    S_READY_IDLE, S_READY_DS, S_READY_GSTAT, S_READY_MSCNT, S_READY_IHOLD, S_RETRY_WAIT,
} step_t;

static struct {
    xact_t   x;
    uint8_t  reg;
    uint8_t  buf[16];
    uint8_t  n, want;
    uint32_t deadline;
    bool     done, ok;
    uint32_t val;

    step_t   st;
    uint8_t  cs_set;
    uint32_t t_ds, t_gs, t_retry;
    uint32_t ds;
    uint32_t chop;          /* CHOPCONF as read back at init (MRES check) */
    uint32_t errors;
    uint8_t  fails;
    /* torque-test mode: on-demand MSCNT reads (never issued unless requested) */
    bool     want_mscnt;
    uint16_t mscnt;
    bool     mscnt_ok;
    uint8_t  mscnt_seq;
    uint32_t mscnt_t_us;
} D;

static void uart_pio_init(void)
{
    uint off_tx = pio_add_program(DRV_PIO, &uart_tx_program);
    pio_sm_config c = uart_tx_program_get_default_config(off_tx);
    sm_config_set_out_shift(&c, true, false, 32);
    sm_config_set_out_pins(&c, PIN_DRV_TX, 1);
    sm_config_set_sideset_pins(&c, PIN_DRV_TX);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
    float div = (float)clock_get_hz(clk_sys) / (8.0f * DRV_BAUD);
    sm_config_set_clkdiv(&c, div);
    pio_sm_set_pins_with_mask(DRV_PIO, SM_TX, 1u << PIN_DRV_TX, 1u << PIN_DRV_TX);
    pio_sm_set_pindirs_with_mask(DRV_PIO, SM_TX, 1u << PIN_DRV_TX, 1u << PIN_DRV_TX);
    pio_gpio_init(DRV_PIO, PIN_DRV_TX);
    pio_sm_init(DRV_PIO, SM_TX, off_tx, &c);
    pio_sm_set_enabled(DRV_PIO, SM_TX, true);

    uint off_rx = pio_add_program(DRV_PIO, &uart_rx_program);
    c = uart_rx_program_get_default_config(off_rx);
    sm_config_set_in_pins(&c, PIN_DRV_RX);
    sm_config_set_in_shift(&c, true, true, 8);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    sm_config_set_clkdiv(&c, div);
    pio_sm_set_consecutive_pindirs(DRV_PIO, SM_RX, PIN_DRV_RX, 1, false);
    pio_gpio_init(DRV_PIO, PIN_DRV_RX);
    gpio_pull_up(PIN_DRV_RX);
    pio_sm_init(DRV_PIO, SM_RX, off_rx, &c);
    pio_sm_set_enabled(DRV_PIO, SM_RX, true);
}

static void rx_flush(void)
{
    while (!pio_sm_is_rx_fifo_empty(DRV_PIO, SM_RX)) (void)pio_sm_get(DRV_PIO, SM_RX);
}

static void start_read(uint8_t reg, uint32_t now)
{
    uint8_t q[4];
    tmc_build_read(q, DRV_SLAVE, reg);
    rx_flush();
    for (int i = 0; i < 4; i++) pio_sm_put(DRV_PIO, SM_TX, q[i]);
    D.x = X_READ; D.reg = reg; D.n = 0; D.want = 12;          /* 4 echo + 8 reply */
    D.deadline = now + 4000u; D.done = false; D.ok = false;
}

static void start_write(uint8_t reg, uint32_t val, uint32_t now)
{
    uint8_t q[8];
    tmc_build_write(q, DRV_SLAVE, reg, val);
    rx_flush();
    for (int i = 0; i < 8; i++) pio_sm_put(DRV_PIO, SM_TX, q[i]);  /* TX FIFO joined: 8 deep */
    D.x = X_WRITE; D.reg = reg; D.n = 0; D.want = 8;               /* echo only */
    D.deadline = now + 3000u; D.done = false; D.ok = false;
}

static void xact_poll(uint32_t now)
{
    if (D.x == X_IDLE) return;
    while (!pio_sm_is_rx_fifo_empty(DRV_PIO, SM_RX) && D.n < sizeof D.buf)
        D.buf[D.n++] = (uint8_t)(pio_sm_get(DRV_PIO, SM_RX) >> 24);
    if (D.n >= D.want) {
        if (D.x == X_READ) {
            D.ok = false;
            for (int i = 0; i + 8 <= D.n; i++)
                if (tmc_parse_reply(&D.buf[i], D.reg, &D.val)) { D.ok = true; break; }
        } else {
            D.ok = true;
        }
        D.done = true; D.x = X_IDLE;
    } else if ((int32_t)(now - D.deadline) > 0) {
        D.ok = false; D.done = true; D.x = X_IDLE;
    }
    if (D.done && !D.ok) D.errors++;
}

void drv_init(void)
{
    D.st = S_OFF;
    D.x = X_IDLE;
    D.ds = 0;
    D.errors = 0;
    uart_pio_init();
}

static void fail(uint32_t now)
{
    D.st = S_RETRY_WAIT;
    D.t_retry = now + 100000u;     /* 100 ms */
}

void drv_poll(uint32_t now, bool power_ok, uint8_t want_cs)
{
    xact_poll(now);
    if (D.x != X_IDLE) return;               /* transaction still running */

    if (!power_ok) { D.st = S_OFF; D.ds = 0; return; }

    bool got = D.done; D.done = false;
    bool ok = got && D.ok;

    switch (D.st) {
    case S_OFF:
    case S_RETRY_WAIT:
        if (D.st == S_RETRY_WAIT && (int32_t)(now - D.t_retry) < 0) return;
        D.st = S_PING; start_read(TMC_REG_IOIN, now); return;
    case S_PING:
        if (ok && (D.val >> 24) == TMC_VERSION_2209) {
            D.st = S_CLR_GSTAT; start_write(TMC_REG_GSTAT, 0x7u, now);
        } else fail(now);
        return;
    case S_CLR_GSTAT:
        D.st = S_GCONF; start_write(TMC_REG_GCONF, GCONF_RUN, now); return;
    case S_GCONF:
        D.cs_set = want_cs;
        D.st = S_IHOLD; start_write(TMC_REG_IHOLD_IRUN, tmc_ihold_irun(want_cs, want_cs, 4), now); return;
    case S_IHOLD:
        D.st = S_TPD; start_write(TMC_REG_TPOWERDOWN, 20u, now); return;
    case S_TPD:
        D.st = S_CHOP; start_write(TMC_REG_CHOPCONF, TMC_CHOPCONF_RUN, now); return;
    case S_CHOP:
        D.st = S_VERIFY; start_read(TMC_REG_GCONF, now); return;
    case S_VERIFY:
        if (ok && D.val == GCONF_RUN) {
            D.st = S_VERIFY_CHOP; start_read(TMC_REG_CHOPCONF, now);
        } else fail(now);
        return;
    case S_VERIFY_CHOP:   /* MRES must have landed, or the motion units are 32x wrong */
        if (ok && ((D.val >> 24) & 0xFu) == TMC_MRES_BITS(SERVO_USTEPS)) {
            D.chop = D.val;
            D.st = S_READY_IDLE; D.fails = 0; D.t_ds = now; D.t_gs = now;
        } else fail(now);
        return;

    case S_READY_DS:
        if (ok) { D.ds = D.val; D.fails = 0; }
        else if (++D.fails >= 3) { fail(now); return; }
        D.st = S_READY_IDLE; return;
    case S_READY_GSTAT:
        if (ok) {
            D.fails = 0;
            if (D.val & TMC_GSTAT_RESET) { fail(now); return; }   /* driver re-powered: reconfigure */
        } else if (++D.fails >= 3) { fail(now); return; }
        D.st = S_READY_IDLE; return;
    case S_READY_IHOLD:
        D.st = S_READY_IDLE; return;
    case S_READY_MSCNT:
        D.mscnt_ok = ok;
        if (ok) D.mscnt = (uint16_t)(D.val & 0x3FFu);
        D.mscnt_seq++;
        D.st = S_READY_IDLE; return;

    case S_READY_IDLE:
        if (want_cs != D.cs_set) {
            D.cs_set = want_cs;
            D.st = S_READY_IHOLD; start_write(TMC_REG_IHOLD_IRUN, tmc_ihold_irun(want_cs, want_cs, 4), now);
        } else if (D.want_mscnt) {
            D.want_mscnt = false;
            D.mscnt_t_us = now;
            D.st = S_READY_MSCNT; start_read(TMC_REG_MSCNT, now);
        } else if ((int32_t)(now - D.t_gs) >= 500000) {
            D.t_gs = now; D.st = S_READY_GSTAT; start_read(TMC_REG_GSTAT, now);
        } else if ((int32_t)(now - D.t_ds) >= 20000) {
            D.t_ds = now; D.st = S_READY_DS; start_read(TMC_REG_DRV_STATUS, now);
        }
        return;
    }
}

uint32_t drv_chopconf(void) { return D.chop; }
void drv_request_mscnt(void) { D.want_mscnt = true; }
bool drv_mscnt(uint16_t *val, uint8_t *seq, uint32_t *t_us)
{
    *val = D.mscnt; *seq = D.mscnt_seq; *t_us = D.mscnt_t_us;
    return D.mscnt_ok;
}
drv_state_t drv_state(void)
{
    if (D.st == S_OFF) return DRV_OFF;
    if (D.st >= S_READY_IDLE && D.st <= S_READY_IHOLD) return DRV_READY;
    return DRV_INIT;
}

uint32_t drv_status(void) { return D.ds; }
uint32_t drv_errors(void) { return D.errors; }
