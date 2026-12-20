/* bus.c — Feetech single-wire half-duplex bus on UART0 (core0).
 *
 * Hardware: GP0 = UART0 TX -> SN74LVC1G126 A; GP2 = '126 OE (active HIGH, 10k
 * pull-down = released at boot); GP1 = UART0 RX tied to the DATA line.
 * Half-duplex handling: OE drops as soon as the UART reports not-busy (after the
 * last stop bit); our own echo is then flushed so it is never parsed.
 *
 * SYNC_READ: when we are the k-th ID in the list we wait for k status packets
 * from the IDs ahead of us before answering (timeout per missing slot), so
 * chained nodes don't collide. [INFERRED — not yet checked against a real
 * STS3215 chain; see dispatch.h.]
 */
#include "hw.h"
#include "pins.h"
#include "servo.h"
#include "servo_units.h"
#include "hardware/uart.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "pico/time.h"
#include <string.h>

extern servo_t g_servo;

#define BUS_UART uart0
#define RXBUF    1024u

static volatile uint8_t  rxb[RXBUF];
static volatile uint32_t rx_head, rx_tail;
static volatile uint32_t rx_overrun;
/* bus diagnostics (status line): raw bytes, UART framing/break errors */
static volatile uint32_t rx_bytes, rx_ferr, rx_brk;

static sts_parser_t parser;
static uint32_t     cur_baud;
static uint32_t     n_rx, n_tx;

/* SYNC_READ wait state */
static bool     waiting;
static uint8_t  w_resp[STS_MAX_PACKET];
static size_t   w_len;
static uint8_t  w_ahead[STS_MAX_PARAMS];
static uint8_t  w_nahead, w_seen;
static uint32_t w_deadline, w_slot_us;

static void on_uart_rx(void)
{
    while (uart_is_readable(BUS_UART)) {
        uint32_t dr = uart_get_hw(BUS_UART)->dr;
        uint8_t c = (uint8_t)dr;
        rx_bytes++;
        if (dr & UART_UARTDR_FE_BITS) rx_ferr++;
        if (dr & UART_UARTDR_BE_BITS) rx_brk++;
        uint32_t nh = (rx_head + 1u) % RXBUF;
        if (nh == rx_tail) { rx_overrun++; continue; }
        rxb[rx_head] = c;
        rx_head = nh;
    }
}

static bool rx_pop(uint8_t *c)
{
    if (rx_tail == rx_head) return false;
    *c = rxb[rx_tail];
    rx_tail = (rx_tail + 1u) % RXBUF;
    return true;
}

void bus_init(uint32_t baud)
{
    gpio_init(PIN_BUS_DIR);
    gpio_set_dir(PIN_BUS_DIR, GPIO_OUT);
    gpio_put(PIN_BUS_DIR, 0);                  /* released */

    cur_baud = uart_init(BUS_UART, baud ? baud : 1000000u);
    uart_set_format(BUS_UART, 8, 1, UART_PARITY_NONE);
    uart_set_hw_flow(BUS_UART, false, false);
    uart_set_fifo_enabled(BUS_UART, true);
    gpio_set_function(PIN_BUS_TX, GPIO_FUNC_UART);
    gpio_set_function(PIN_BUS_RX, GPIO_FUNC_UART);
    gpio_pull_up(PIN_BUS_RX);                  /* weak idle-high if no master pull-up */
    gpio_put(PIN_BUS_DIR, 0);

    sts_parser_init(&parser);
    irq_set_exclusive_handler(UART0_IRQ, on_uart_rx);
    irq_set_enabled(UART0_IRQ, true);
    uart_set_irq_enables(BUS_UART, true, false);
}

static uint32_t frame_us(size_t bytes);

static void transmit(const uint8_t *buf, size_t n)
{
    uint8_t rd = sts_ct_get_u8(&g_servo.ct, STS_REG_RETURN_DELAY);
    if (rd) busy_wait_us_32((uint32_t)rd * 2u);         /* Return_Delay: 2 us units [FROM MEMORY] */

    /* RX stays enabled (we hear our own echo on the shared DATA line). After the
     * last stop bit leaves, wait one more character time for the echo to land,
     * then throw away everything received during our transmission. Without this
     * the dispatcher would parse our own status packet as a command addressed
     * to us and answer it with an error, forever. */
    gpio_put(PIN_BUS_DIR, 1);
    uart_write_blocking(BUS_UART, buf, n);
    uart_tx_wait_blocking(BUS_UART);                    /* BUSY clear = stop bit sent */
    gpio_put(PIN_BUS_DIR, 0);
    busy_wait_us_32(frame_us(1) + 2u);

    irq_set_enabled(UART0_IRQ, false);
    while (uart_is_readable(BUS_UART)) (void)uart_get_hw(BUS_UART)->dr;
    rx_tail = rx_head;
    irq_set_enabled(UART0_IRQ, true);
    sts_parser_init(&parser);
    n_tx++;
}

static uint32_t frame_us(size_t bytes)
{
    return (uint32_t)((uint64_t)bytes * 10u * 1000000u / cur_baud) + 1u;
}

static void apply_baud(void)
{
    uint32_t want = sts_baud_from_index(sts_ct_get_u8(&g_servo.ct, STS_REG_BAUD_RATE));
    if (want && want != cur_baud && !waiting) {
        uart_tx_wait_blocking(BUS_UART);
        cur_baud = uart_set_baudrate(BUS_UART, want);
        sts_parser_init(&parser);
    }
}

static void handle(const sts_packet_t *pkt)
{
    if (waiting) {
        /* a status packet from a servo ahead of us in the SYNC_READ list? */
        for (uint8_t i = 0; i < w_nahead; i++) {
            if (w_ahead[i] == pkt->id) {
                w_seen++;
                w_deadline = time_us_32() + w_slot_us * (uint32_t)(w_nahead - w_seen) + 300u;
                if (w_seen >= w_nahead) { waiting = false; transmit(w_resp, w_len); }
                return;
            }
        }
        waiting = false;          /* something else happened on the bus: abandon this reply */
    }

    n_rx++;
    uint8_t resp[STS_MAX_PACKET];
    uint8_t slot = 0;
    size_t n = servo_handle_packet(&g_servo, pkt, resp, &slot);
    if (!n) return;
    if (pkt->id == STS_BROADCAST_ID && pkt->instruction == STS_INST_PING) {
        /* Every node answers a broadcast ping. Stagger by ID so two of ours on
         * one chain don't collide. [INFERRED — real STS3215 timing unknown] */
        uint8_t id = sts_ct_id(&g_servo.ct);
        busy_wait_us_32((uint32_t)id * (frame_us(6) + 20u));
    }
    if (slot == 0) { transmit(resp, n); return; }

    /* queue behind `slot` earlier responders */
    memcpy(w_resp, resp, n);
    w_len = n;
    w_nahead = 0;
    for (uint8_t i = 2; i < pkt->param_count && w_nahead < slot; i++)
        w_ahead[w_nahead++] = pkt->params[i];
    w_seen = 0;
    w_slot_us = frame_us(6u + pkt->params[1]) + 200u;
    w_deadline = time_us_32() + w_slot_us * slot + 300u;
    waiting = true;
}

void bus_poll(void)
{
    uint8_t c;
    sts_packet_t pkt;
    while (rx_pop(&c)) {
        if (sts_parser_push(&parser, c, &pkt) == STS_PARSE_OK)
            handle(&pkt);
    }
    if (waiting && (int32_t)(time_us_32() - w_deadline) > 0) {
        waiting = false;          /* earlier servo(s) silent: answer anyway */
        transmit(w_resp, w_len);
    }
    apply_baud();
}

uint32_t bus_rx_bytes(void)   { return rx_bytes; }
uint32_t bus_rx_ferr(void)    { return rx_ferr; }
uint32_t bus_rx_brk(void)     { return rx_brk; }
bool     bus_line_level(void) { return gpio_get(PIN_BUS_RX); }   /* DATA pad, live */
uint32_t bus_rx_packets(void) { return n_rx; }
uint32_t bus_tx_packets(void) { return n_tx; }
