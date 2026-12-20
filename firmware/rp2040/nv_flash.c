/* nv_flash.c — nvstore backend: the last two 4 KiB sectors of the QSPI flash.
 *
 * Erase/program go through flash_safe_execute(), which pauses core1 (it is a
 * lockout victim) and disables interrupts while XIP is off. main.c only saves
 * while torque is off, so pausing the motion core is harmless.
 */
#include "hw.h"
#include "hardware/flash.h"
#include "pico/flash.h"
#include <string.h>

#define NV_FLASH_OFFSET (PICO_FLASH_SIZE_BYTES - 2u * FLASH_SECTOR_SIZE)

typedef struct {
    uint32_t       off;
    const uint8_t *page;
} op_t;

static void do_erase(void *p)
{
    op_t *o = (op_t *)p;
    flash_range_erase(o->off, FLASH_SECTOR_SIZE);
}

static void do_program(void *p)
{
    op_t *o = (op_t *)p;
    flash_range_program(o->off, o->page, FLASH_PAGE_SIZE);
}

static const uint8_t *ptr(void *ctx, int sector)
{
    (void)ctx;
    return (const uint8_t *)(XIP_BASE + NV_FLASH_OFFSET + (uint32_t)sector * FLASH_SECTOR_SIZE);
}

static void erase(void *ctx, int sector)
{
    (void)ctx;
    op_t o = { NV_FLASH_OFFSET + (uint32_t)sector * FLASH_SECTOR_SIZE, NULL };
    flash_safe_execute(do_erase, &o, 200);
}

static void program(void *ctx, int sector, uint32_t offset, const uint8_t page[NV_PAGE])
{
    (void)ctx;
    static uint8_t buf[FLASH_PAGE_SIZE];       /* must not live in flash */
    memcpy(buf, page, FLASH_PAGE_SIZE);
    op_t o = { NV_FLASH_OFFSET + (uint32_t)sector * FLASH_SECTOR_SIZE + offset, buf };
    flash_safe_execute(do_program, &o, 200);
}

static const nv_flash_ops_t OPS = { ptr, erase, program, NULL };

const nv_flash_ops_t *nv_flash_ops(void) { return &OPS; }
