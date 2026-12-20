/* usb.c — USB composite device: two CDC ports (core0).
 *
 *   CDC 0  "step_servo console"  text status line (stdio_usb / printf).
 *                                Setting this port to 1200 baud reboots into
 *                                BOOTSEL, like the stock Pico SDK.
 *   CDC 1  "step_servo STS"      raw STS3215 protocol. Packets go through the
 *                                same dispatcher as the Feetech bus, so the
 *                                Feetech SDK / LeRobot / sts_cli.py can drive
 *                                this one board over USB with no bus adapter.
 *
 * The STS port is point-to-point: no echo, no direction pin, and SYNC_READ /
 * broadcast-ping replies go out immediately (there is nobody to queue behind).
 * Packets addressed to other IDs are ignored, not forwarded to the bus.
 * Baud rate set on the STS port is ignored (USB full speed either way).
 */
#include <string.h>
#include "tusb.h"
#include "pico/unique_id.h"
#include "pico/bootrom.h"
#include "pico/time.h"
#include "hardware/structs/usb.h"
#include "hw.h"
#include "servo.h"

extern servo_t g_servo;

#define ITF_CON   0
#define ITF_STS   1

/* ------------------------------------------------------------ descriptors */
enum { ITF_NUM_CDC0 = 0, ITF_NUM_CDC0_DATA, ITF_NUM_CDC1, ITF_NUM_CDC1_DATA, ITF_NUM_TOTAL };
enum { STR_LANG = 0, STR_MANUF, STR_PRODUCT, STR_SERIAL, STR_CDC0, STR_CDC1, STR_COUNT };

#define CONFIG_TOTAL_LEN (TUD_CONFIG_DESC_LEN + CFG_TUD_CDC * TUD_CDC_DESC_LEN)

static const tusb_desc_device_t desc_device = {
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = 0x0200,
    .bDeviceClass       = TUSB_CLASS_MISC,         /* IAD composite */
    .bDeviceSubClass    = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol    = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor           = 0x2E8A,                  /* Raspberry Pi */
    .idProduct          = 0x000A,                  /* Pico SDK CDC (RP2040) */
    .bcdDevice          = 0x0101,
    .iManufacturer      = STR_MANUF,
    .iProduct           = STR_PRODUCT,
    .iSerialNumber      = STR_SERIAL,
    .bNumConfigurations = 1,
};

static const uint8_t desc_config[CONFIG_TOTAL_LEN] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0, 250),
    TUD_CDC_DESCRIPTOR(ITF_NUM_CDC0, STR_CDC0, 0x81, 8, 0x02, 0x82, 64),
    TUD_CDC_DESCRIPTOR(ITF_NUM_CDC1, STR_CDC1, 0x84, 8, 0x05, 0x85, 64),
};

static char serial_str[PICO_UNIQUE_BOARD_ID_SIZE_BYTES * 2 + 1];
static const char *const strings[STR_COUNT] = {
    [STR_MANUF]   = "BenchLabs",
    [STR_PRODUCT] = "step_servo",
    [STR_SERIAL]  = serial_str,
    [STR_CDC0]    = "step_servo console",
    [STR_CDC1]    = "step_servo STS",
};

const uint8_t *tud_descriptor_device_cb(void) { return (const uint8_t *)&desc_device; }
const uint8_t *tud_descriptor_configuration_cb(uint8_t index) { (void)index; return desc_config; }

const uint16_t *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    (void)langid;
    static uint16_t buf[32];
    uint8_t len;
    if (index == STR_LANG) {
        buf[1] = 0x0409;
        len = 1;
    } else {
        if (index >= STR_COUNT || !strings[index]) return NULL;
        if (!serial_str[0]) pico_get_unique_board_id_string(serial_str, sizeof serial_str);
        const char *s = strings[index];
        for (len = 0; len < 31 && s[len]; len++) buf[1 + len] = (uint8_t)s[len];
    }
    buf[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2u * len + 2u));
    return buf;
}

/* 1200 baud on the console port -> BOOTSEL (reflash without the button).
 * Deliberately NOT on the STS port: a host tool picking 1200 there must not
 * knock the servo into the bootloader. */
void tud_cdc_line_coding_cb(uint8_t itf, cdc_line_coding_t const *lc)
{
    if (itf == ITF_CON && lc->bit_rate == 1200) reset_usb_boot(0, 0);
}

/* ------------------------------------------------------------ STS port */
static sts_parser_t parser;
static uint32_t n_rx, n_tx;

void usb_init(void)
{
    tusb_init();
    sts_parser_init(&parser);
}

/* Hot-plug when self-powered (bus/VSYS powered, USB plugged in later).
 *
 * Bench 2026-11-07: booting from bus power and then plugging USB in never
 * enumerated. The board has no VBUS-sense GPIO, and TinyUSB on the RP2040
 * forces "VBUS present", so the D+ pull-up (3.3 V via 1.5k) stays on with no
 * cable. That current leaks through the USBLC6's D+ -> VBUS steering diode
 * and lifts the board's VBUS net above 0 V, with only R15 (100k) to drain it.
 * A USB-C host won't switch its 5 V on unless VBUS is near 0 V first (vSafe0V,
 * < 0.8 V), so the Mac never powers the port. [INFERRED — not yet metered]
 *
 * Fix: while no host is seen (no start-of-frame counter movement), keep the
 * pull-up OFF most of the time so VBUS drains, and turn it on in short windows.
 * A host that powers the port during an off-window sees us attach in the next
 * on-window and starts sending SOFs, which ends the cycling. With a host already
 * there, SOFs never stop and none of this runs. Rev B: VBUS divider -> GPIO. */
#define USB_NO_SOF_MS   1000u   /* connected -> no SOF this long = host gone */
#define USB_OFF_MS      1200u   /* pull-up off: VBUS drains through R15 */
#define USB_ON_MS        800u   /* pull-up on: host detect + reset + first SOF */

typedef enum { HP_CONNECTED, HP_OFF, HP_ON } hp_state_t;

static void usb_hotplug(void)
{
    static hp_state_t st = HP_CONNECTED;
    static uint16_t last_sof;
    static uint32_t t_sof, t_state;
    uint32_t now = to_ms_since_boot(get_absolute_time());
    uint16_t sof = (uint16_t)(usb_hw->sof_rd & USB_SOF_RD_BITS);
    bool sof_moved = sof != last_sof;
    if (sof_moved) { last_sof = sof; t_sof = now; }

    switch (st) {
    case HP_CONNECTED:
        if (!sof_moved && now - t_sof >= USB_NO_SOF_MS) {
            tud_disconnect();
            st = HP_OFF; t_state = now;
        }
        break;
    case HP_OFF:
        if (now - t_state >= USB_OFF_MS) {
            tud_connect();
            st = HP_ON; t_state = now;
        }
        break;
    case HP_ON:
        if (sof_moved) {
            st = HP_CONNECTED;               /* a host is talking to us: stay */
        } else if (now - t_state >= USB_ON_MS) {
            tud_disconnect();
            st = HP_OFF; t_state = now;
        }
        break;
    }
}

void usb_poll(void)
{
    tud_task();
    usb_hotplug();
    if (!tud_cdc_n_available(ITF_STS)) return;

    uint8_t buf[64];
    uint32_t n = tud_cdc_n_read(ITF_STS, buf, sizeof buf);
    for (uint32_t i = 0; i < n; i++) {
        sts_packet_t pkt;
        if (sts_parser_push(&parser, buf[i], &pkt) != STS_PARSE_OK) continue;
        n_rx++;
        uint8_t resp[STS_MAX_PACKET];
        uint8_t slot = 0;                          /* ignored: point-to-point */
        size_t len = servo_handle_packet(&g_servo, &pkt, resp, &slot);
        if (!len) continue;
        if (tud_cdc_n_write_available(ITF_STS) < len) continue;   /* host not reading: drop */
        tud_cdc_n_write(ITF_STS, resp, (uint32_t)len);
        tud_cdc_n_write_flush(ITF_STS);
        n_tx++;
    }
}

uint32_t usb_rx_packets(void) { return n_rx; }
uint32_t usb_tx_packets(void) { return n_tx; }
