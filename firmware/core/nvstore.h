/* nvstore.h — brownout-safe persistent record store on NOR flash (portable C).
 *
 * Two 4 KiB sectors, each holding 16 x 256-byte page records. A record is
 * {magic, seq, len, data[], crc32}. Saving appends one page (program only, no
 * erase) after the newest record; when a sector is full the OTHER sector is
 * erased and written. The newest valid record always survives a power cut:
 * an interrupted program leaves a CRC-failing page (ignored), and an
 * interrupted erase only touches the sector that does NOT hold the newest record.
 *
 * Flash access goes through callbacks so the logic is host-testable with a
 * RAM-backed fake flash.
 */
#ifndef NVSTORE_H
#define NVSTORE_H

#include <stdint.h>
#include <stdbool.h>

#define NV_PAGE          256u
#define NV_SECTOR        4096u
#define NV_SLOTS         (NV_SECTOR / NV_PAGE)   /* 16 */
#define NV_DATA_MAX      (NV_PAGE - 16u)         /* 240 */
#define NV_MAGIC         0x31565353u             /* "SSV1" little-endian */

typedef struct {
    const uint8_t *(*sector_ptr)(void *ctx, int sector);   /* read-mapped sector 0/1 */
    void (*erase)(void *ctx, int sector);
    void (*program)(void *ctx, int sector, uint32_t offset, const uint8_t page[NV_PAGE]);
    void *ctx;
} nv_flash_ops_t;

/* Load the newest valid record. Returns false if none (data untouched). */
bool nv_load(const nv_flash_ops_t *ops, uint8_t *data, uint16_t len, uint32_t *seq_out);

/* Append a new record. Returns false on bad length. */
bool nv_save(const nv_flash_ops_t *ops, const uint8_t *data, uint16_t len);

uint32_t nv_crc32(const uint8_t *d, uint32_t n);

#endif /* NVSTORE_H */
