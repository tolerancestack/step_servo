/* hw.h — RP2040 hardware glue interfaces (Pico SDK). */
#ifndef STEP_SERVO_HW_H
#define STEP_SERVO_HW_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "mt6701.h"
#include "nvstore.h"

/* ---- stepgen.c: STEP pulses from PIO1 SM0, DIR on GPIO ---- */
void stepgen_init(uint32_t tick_us);
/* Emit n signed microsteps spread over one tick. n > 0 -> DIR low (encoder up). */
void stepgen_emit(int32_t n);
/* Torque-test mode: bunch each burst at <= ~2 us pulse spacing (lowest latency) instead
 * of spreading it over the tick. Off by default; the STS path never turns it on. */
void stepgen_set_bunched(bool on);

/* ---- enc.c: MT6701 over hardware SPI1 (Mode 1) ---- */
void enc_init(void);
bool enc_read(mt6701_frame_t *f);    /* returns mt6701_reading_ok() */
/* Torque-test mode: oversampling. While the control loop idles, enc_burst_poll() keeps
 * reading frames (one per call, ~12 us each, only if it fits before deadline_us);
 * enc_burst_take() returns the newest k CRC-good samples, oldest first, with their
 * start-of-frame times, and clears the ring. */
void     enc_burst_poll(uint32_t deadline_us);
uint32_t enc_burst_take(uint32_t k, uint16_t *angles, uint32_t *t_us);

/* ---- drv.c: TMC2209 over PIO UART, non-blocking ---- */
typedef enum {
    DRV_OFF = 0,     /* no motor power */
    DRV_INIT,        /* configuring */
    DRV_READY,
} drv_state_t;

void        drv_init(void);
/* Call every control tick. power_ok = VSYS high enough to run the TMC2209. */
void        drv_poll(uint32_t now_us, bool power_ok, uint8_t want_cs);
drv_state_t drv_state(void);
uint32_t    drv_status(void);        /* last DRV_STATUS (0 if never read) */
uint32_t    drv_chopconf(void);      /* CHOPCONF read back at init (0 if never) */
uint32_t    drv_errors(void);        /* UART timeouts / bad replies */
/* Torque-test mode: ask for a TMC2209 MSCNT (0x6A) read; idempotent while pending.
 * Result: drv_mscnt() = {value, valid, completed-read counter, start time us}. */
void        drv_request_mscnt(void);
bool        drv_mscnt(uint16_t *val, uint8_t *seq, uint32_t *t_us);

/* ---- bus.c: Feetech bus on UART0 + SN74LVC1G126 OE (core0) ---- */
struct servo;
void     bus_init(uint32_t baud);
void     bus_poll(void);              /* call continuously on core0 */
uint32_t bus_rx_packets(void);
uint32_t bus_rx_bytes(void);          /* raw bytes incl. own echo + garbage */
uint32_t bus_rx_ferr(void);           /* UART framing errors */
uint32_t bus_rx_brk(void);            /* UART break conditions (line held low) */
bool     bus_line_level(void);        /* live DATA level: 1 = idle high */
uint32_t bus_tx_packets(void);

/* ---- usb.c: composite USB, CDC0 = console, CDC1 = STS protocol (core0) ---- */
void     usb_init(void);              /* before stdio_init_all() */
void     usb_poll(void);              /* call continuously on core0 */
uint32_t usb_rx_packets(void);
uint32_t usb_tx_packets(void);

/* ---- nv_flash.c: nvstore backend on the last 2 flash sectors ---- */
const nv_flash_ops_t *nv_flash_ops(void);

#endif /* STEP_SERVO_HW_H */
