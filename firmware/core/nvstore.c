/* nvstore.c — see nvstore.h
 *
 * Page layout (little-endian):
 *   0..3   magic
 *   4..7   seq
 *   8..9   len
 *   10..11 reserved (0)
 *   12..   data[len]
 *   252..255 crc32 over bytes 0..251
 */
#include "nvstore.h"
#include <string.h>

#define OFF_MAGIC 0u
#define OFF_SEQ   4u
#define OFF_LEN   8u
#define OFF_DATA  12u
#define OFF_CRC   (NV_PAGE - 4u)

uint32_t nv_crc32(const uint8_t *d, uint32_t n)
{
    uint32_t c = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < n; i++) {
        c ^= d[i];
        for (int k = 0; k < 8; k++)
            c = (c & 1u) ? (c >> 1) ^ 0xEDB88320u : (c >> 1);
    }
    return ~c;
}

static uint32_t rd32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void wr32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

static bool page_empty(const uint8_t *pg)
{
    for (uint32_t i = 0; i < NV_PAGE; i++)
        if (pg[i] != 0xFFu) return false;
    return true;
}

static bool page_valid(const uint8_t *pg, uint16_t *len_out, uint32_t *seq_out)
{
    if (rd32(pg + OFF_MAGIC) != NV_MAGIC) return false;
    uint16_t len = (uint16_t)(pg[OFF_LEN] | (pg[OFF_LEN + 1] << 8));
    if (len > NV_DATA_MAX) return false;
    if (nv_crc32(pg, OFF_CRC) != rd32(pg + OFF_CRC)) return false;
    *len_out = len;
    *seq_out = rd32(pg + OFF_SEQ);
    return true;
}

/* Find the newest valid record. Returns false if none. */
static bool find_latest(const nv_flash_ops_t *ops, int *sec_out, int *slot_out, uint32_t *seq_out)
{
    bool found = false;
    uint32_t best = 0;
    for (int s = 0; s < 2; s++) {
        const uint8_t *base = ops->sector_ptr(ops->ctx, s);
        for (int i = 0; i < (int)NV_SLOTS; i++) {
            uint16_t len; uint32_t seq;
            if (!page_valid(base + (uint32_t)i * NV_PAGE, &len, &seq)) continue;
            /* seq wraps after 4e9 saves; treat as monotonic */
            if (!found || seq > best) {
                found = true; best = seq; *sec_out = s; *slot_out = i;
            }
        }
    }
    if (found) *seq_out = best;
    return found;
}

bool nv_load(const nv_flash_ops_t *ops, uint8_t *data, uint16_t len, uint32_t *seq_out)
{
    int s, i; uint32_t seq;
    if (!find_latest(ops, &s, &i, &seq)) return false;
    const uint8_t *pg = ops->sector_ptr(ops->ctx, s) + (uint32_t)i * NV_PAGE;
    uint16_t stored = (uint16_t)(pg[OFF_LEN] | (pg[OFF_LEN + 1] << 8));
    uint16_t n = stored < len ? stored : len;
    memcpy(data, pg + OFF_DATA, n);
    if (seq_out) *seq_out = seq;
    return true;
}

bool nv_save(const nv_flash_ops_t *ops, const uint8_t *data, uint16_t len)
{
    if (len > NV_DATA_MAX) return false;

    int s = 0, i = -1; uint32_t seq = 0;
    bool have = find_latest(ops, &s, &i, &seq);

    /* pick target slot: first empty page after the newest record, same sector */
    int ts = -1, ti = -1;
    if (have) {
        const uint8_t *base = ops->sector_ptr(ops->ctx, s);
        for (int k = i + 1; k < (int)NV_SLOTS; k++) {
            if (page_empty(base + (uint32_t)k * NV_PAGE)) { ts = s; ti = k; break; }
        }
        if (ts < 0) {                     /* sector full: move to the other one */
            ts = 1 - s; ti = 0;
            ops->erase(ops->ctx, ts);
        }
    } else {
        ts = 0; ti = 0;
        if (!page_empty(ops->sector_ptr(ops->ctx, 0))) ops->erase(ops->ctx, 0);
    }

    uint8_t pg[NV_PAGE];
    memset(pg, 0xFF, sizeof pg);
    wr32(pg + OFF_MAGIC, NV_MAGIC);
    wr32(pg + OFF_SEQ, have ? seq + 1u : 1u);
    pg[OFF_LEN] = (uint8_t)len; pg[OFF_LEN + 1] = (uint8_t)(len >> 8);
    pg[OFF_LEN + 2] = 0; pg[OFF_LEN + 3] = 0;
    memcpy(pg + OFF_DATA, data, len);
    wr32(pg + OFF_CRC, nv_crc32(pg, OFF_CRC));
    ops->program(ops->ctx, ts, (uint32_t)ti * NV_PAGE, pg);
    return true;
}
