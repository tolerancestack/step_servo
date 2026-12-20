/* pins.h — RP2040 GPIO map for step_servo.
 *
 * MUST stay in sync with hardware/gpio_allocation.md. If a pin moves, change it
 * in BOTH places. This header is the firmware half of that shared contract.
 */
#ifndef STEP_SERVO_PINS_H
#define STEP_SERVO_PINS_H

/* --- Feetech bus (PIO half-duplex single-wire, 1 Mbps) --- */
#define PIN_BUS_TX    0   /* -> SN74LVC1G126 buffer input */
#define PIN_BUS_RX    1   /* <- DATA net (always listening) */
#define PIN_BUS_DIR   2   /* -> SN74LVC1G126 /OE (PIO-timed turnaround) */

/* --- stepper STEP/DIR/EN (STEP via PIO) --- */
#define PIN_STEP      3
#define PIN_DIR       4
#define PIN_EN        5   /* active-low; 10k pull-up to 3V3 (boot-safe OFF) */

/* --- TMC2209 UART (single-wire PDN_UART, low rate) --- */
#define PIN_DRV_TX    6   /* -> PDN_UART via 1k series */
#define PIN_DRV_RX    7   /* -> PDN_UART direct */

/* --- MT6701 encoder (SSI read over SPI1, Mode 1, read-only) --- */
#define PIN_ENC_SCK   10  /* SPI1 SCK  (HW-SPI1 requires SCK on GP10, not GP8) */
#define PIN_ENC_CS    9   /* SPI1 CSn (active-low) */
#define PIN_ENC_MISO  8   /* SPI1 RX  (encoder DO) */
/* GP11 = SPI1 TX / MOSI — unused (MT6701 SSI is read-only) */

/* --- TMC2209 status --- */
#define PIN_DRV_DIAG  12  /* stall/fault */
#define PIN_DRV_INDEX 13  /* 1 pulse / 4 full-steps */

/* --- misc --- */
#define PIN_FAN_PWM   14  /* SW fan N-FET gate, PWM7A (slice 7 free); gate pull-down = boot-safe off */
#define PIN_STATUS_LED 25
#define PIN_VSYS_SENSE 28 /* ADC2: VSYS (6-12.6V bus) via 200k/51k /4.92 divider -> Present Voltage */

#endif /* STEP_SERVO_PINS_H */
