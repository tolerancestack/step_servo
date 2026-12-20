/* enc.c — MT6701 SSI read over hardware SPI1.
 *
 * SPI Mode 1 (CPOL 0, CPHA 1): the only mode that passed CRC on hardware.
 * 4 MHz clock: datasheet minimum clock period is 64 ns (~15.6 MHz) and CSN-to-
 * first-clock must be >= 100 ns [VERIFIED — MT6701 Rev 1.9 SSI timing table].
 */
#include "hw.h"
#include "pins.h"
#include "hardware/spi.h"
#include "hardware/gpio.h"
#include "pico/time.h"

#define ENC_SPI  spi1
#define ENC_BAUD 4000000u

void enc_init(void)
{
    spi_init(ENC_SPI, ENC_BAUD);
    spi_set_format(ENC_SPI, 8, SPI_CPOL_0, SPI_CPHA_1, SPI_MSB_FIRST);
    gpio_set_function(PIN_ENC_SCK, GPIO_FUNC_SPI);
    gpio_set_function(PIN_ENC_MISO, GPIO_FUNC_SPI);
    gpio_init(PIN_ENC_CS);
    gpio_set_dir(PIN_ENC_CS, GPIO_OUT);
    gpio_put(PIN_ENC_CS, 1);
}

#define BURST_RING 32u
#define BURST_FRAME_US 14u            /* worst-case time one frame read occupies */
static uint16_t g_b_ang[BURST_RING];
static uint32_t g_b_t[BURST_RING];
static uint32_t g_b_head, g_b_count;

void enc_burst_poll(uint32_t deadline_us)
{
    uint32_t t = time_us_32();
    if ((int32_t)(deadline_us - t) <= (int32_t)BURST_FRAME_US) return;
    mt6701_frame_t f;
    if (enc_read(&f)) {
        g_b_ang[g_b_head] = f.angle;
        g_b_t[g_b_head] = t;
        g_b_head = (g_b_head + 1u) % BURST_RING;
        if (g_b_count < BURST_RING) g_b_count++;
    }
}

uint32_t enc_burst_take(uint32_t k, uint16_t *angles, uint32_t *t_us)
{
    uint32_t n = g_b_count < k ? g_b_count : k;
    for (uint32_t i = 0; i < n; i++) {
        uint32_t idx = (g_b_head + BURST_RING - n + i) % BURST_RING;
        angles[i] = g_b_ang[idx];
        t_us[i] = g_b_t[idx];
    }
    g_b_count = 0;
    return n;
}

bool enc_read(mt6701_frame_t *f)
{
    uint8_t b[3];
    gpio_put(PIN_ENC_CS, 0);
    busy_wait_at_least_cycles(40);          /* >= 100 ns CSN -> CLK (TH) */
    spi_read_blocking(ENC_SPI, 0, b, 3);
    busy_wait_at_least_cycles(40);          /* TL >= 0.5 TCLK */
    gpio_put(PIN_ENC_CS, 1);
    mt6701_decode(b, f);
    return mt6701_reading_ok(f);
}
