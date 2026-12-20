# GPIO Allocation — step_servo (RP2040)

**The shared contract.** The schematic wires to this map; the firmware's pin
defines use these exact numbers. Change it here first, then both sides follow.

RP2040 has **30 usable GPIO (GP0–GP29)**; GP26–29 are the ADC-capable pins
(GP26=ADC0 … GP29=ADC3). We use very few, so there's lots of headroom — the
allocation is chosen for clean peripheral mapping, not pin scarcity.

Status: session 1, 2026-10-04. [PROPOSED — confirm against final pinmux before layout]

| GPIO | Function | Peripheral / notes | Dir |
|---|---|---|---|
| **GP0** | BUS_TX | to SN74LVC1G126 buffer input (PIO-driven) | out |
| **GP1** | BUS_RX | tied directly to the DATA net (PIO-driven, always listening) | in |
| **GP2** | BUS_DIR | SN74LVC1G126 OE (**active-HIGH** on the '126; HIGH=drive bus, LOW=Hi-Z. 10k pull-DOWN = boot-safe released. PIO-driven, de-assert LOW N bit-times after stop) | out |
| **GP3** | STEP | to TMC2209 STEP (PIO step state machine) | out |
| **GP4** | DIR | to TMC2209 DIR | out |
| **GP5** | EN | to TMC2209 EN (active-low; 10k pull-up to 3V3 for boot-safe OFF) | out |
| **GP6** | DRV_UART_TX | to TMC2209 PDN_UART via 1k series R (half-duplex UART) | out |
| **GP7** | DRV_UART_RX | to TMC2209 PDN_UART direct (shares the node with GP6 via the 1k) | in |
| **GP8** | ENC_MISO | MT6701 DO (SPI1 **RX**; encoder-driven, read-only) + 10k pull-up to 3V3 | in |
| **GP9** | ENC_CS | MT6701 CSN (SPI1 CSn or plain GPIO; active-low) | out |
| **GP10** | ENC_SCK | MT6701 SSI CLK (**SPI1 SCK** — HW-SPI1 requires SCK here, not GP8) | out |
| **GP11** | — | spare (is SPI1 TX / MOSI — unused, MT6701 SSI is read-only) | — |
| **GP12** | DRV_DIAG | TMC2209 DIAG (stall/fault → Present Load/Status) | in |
| **GP13** | DRV_INDEX | TMC2209 INDEX (1 pulse / 4 full-steps; optional sanity) | in |
| **GP14** | FAN_PWM | SW fan N-FET gate (PWM7A; slice 7 fully free). Gate 100Ω + 10–100k pull-down = boot-safe OFF | out |
| **GP25** | STATUS_LED | on-board status LED (active-high) | out |
| **GP28 (ADC2)** | VSYS_SENSE | VSYS ÷4.92 divider (200k/51k) + 1nF → Present Voltage (reg 62) + min/max alarms | in (ADC) |
| GP11, GP15–24, 26, 27, 29 | — | spare (GP26/27/29 are ADC-capable if more analog needed) | — |

## Peripheral-block rationale
- **Bus (GP0/1/2):** GP0/GP1 are the natural UART0 TX/RX pins, but we run the bus on a
  **PIO** state machine (single-wire half-duplex, 1 Mbps) — PIO can bind any pins, so GP0–2
  are chosen for tidiness. BUS_DIR drives the SN74LVC1G126 **OE (active-HIGH on the '126** —
  HIGH=drive bus, LOW=release to Hi-Z); de-assert OE LOW a deterministic number of bit-times
  after the final stop bit (PIO-timed). **10k pull-DOWN on OE** holds the bus released at boot
  before the PIO takes over (never drive the shared bus during reset). ⚠ '126=active-high→pull-DOWN;
  the '125 would be active-low /OE→pull-UP — part polarity, pull direction, and PIO logic must agree.
  RX (GP1) ties straight to the DATA net and always listens; firmware discards its own TX echo.
- **Step (GP3/4/5):** STEP from a dedicated PIO step-gen state machine; DIR + EN plain GPIO.
  EN is active-low with a **10k pull-up to 3V3** so the driver is DISABLED at power-up until the
  RP2040 enables it (boot-safe).
- **Driver UART (GP6/7):** TMC2209 PDN_UART single-wire. Wiring = TX (GP6) → **1k series R** →
  PDN_UART; RX (GP7) → PDN_UART direct (FYSETC method). Second PIO UART or a bit-banged UART;
  low rate (not timing-critical like the bus).
- **Encoder SPI (GP10/9/8):** MT6701 SSI read over **hardware SPI1** — **SCK=GP10, CSn=GP9, MISO/RX=GP8**;
  no MOSI needed (read-only SSI, GP11/SPI1-TX left spare). ⚠ **These are the RP2040's fixed SPI1 pins** —
  SCK MUST be GP10 (not GP8); GP8 is SPI1 RX, GP11 is SPI1 TX. (Corrected 2026-10-08 — the earlier
  SCK=GP8/RX=GP11 mapping was backwards and not a valid HW-SPI1 config.) SPI Mode 1, MSB-first, 10k pull-up
  on DO. **MT6701 MODE pin must be left UN-grounded** (grounding it selects ABZ and disables SSI).
  24-bit frame: [23:10]=angle, [9:6]=status, [5:0]=CRC.
- **DIAG/INDEX (GP12/13):** TMC2209 push-pull outputs; route to GPIO, no pull needed. DIAG = stall/fault.
- **VSYS sense (GP28/ADC2):** VSYS (the merged 6–12.6 V motor/bus rail — NOT the 5 V USB VBUS) through a
  **200k/51k ÷4.92 divider + 1nF filter** → 2.56 V at 12.6 V (ADC saturates ~16 V, good transient margin).
  Firmware scales by the actual ratio → Present Voltage (reg 62, ×0.1 V). No FET (3V3 is always on when
  VSYS present — the Pico's ADC-ESD-diode leakage guard isn't needed here).
- **Status LED (GP25):** mirrors the Pico's convention.

## Notes
- Nothing competes for pins — ample spares, so any of the above can shift if layout wants it;
  update this table + the firmware `pins.h` together when it does.
- GP23/24/25/29 are special on the *Pico module* (SMPS/USB), but on a **bare RP2040** they're
  general GPIO — we're designing a bare-chip board, so GP25 as the LED is fine. ⚠ confirm none of
  our chosen pins collide with QSPI (those are dedicated pins, not in the GP0–29 count) at layout.
