/* sts_protocol.h — Feetech STS/SCS serial bus protocol (slave side)
 *
 * Portable C, no hardware dependencies. Builds on host (cc) and RP2040 alike.
 *
 * Packet framing (both directions):
 *   0xFF 0xFF | ID | LENGTH | INSTR/STATUS | PARAMS... | CHECKSUM
 *   LENGTH   = (param byte count) + 2
 *   CHECKSUM = ~(ID + LENGTH + INSTR + PARAMS) & 0xFF
 *   broadcast ID = 0xFE
 * Multi-byte register values are little-endian. Some fields use sign-magnitude
 * (NOT two's complement): position/velocity sign bit 15, homing offset bit 11,
 * present load bit 10.
 *
 * All opcodes + framing VERIFIED from Feetech FTServo_Arduino INST.h,
 * SCServo_Linux, and lerobot source (spec task 0.8).
 */
#ifndef STS_PROTOCOL_H
#define STS_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* --- framing constants --- */
#define STS_HEADER_BYTE   0xFF
#define STS_BROADCAST_ID  0xFE  /* 254 */

/* --- instruction opcodes --- */
typedef enum {
    STS_INST_PING       = 0x01,
    STS_INST_READ       = 0x02,
    STS_INST_WRITE      = 0x03,
    STS_INST_REG_WRITE  = 0x04,
    STS_INST_ACTION     = 0x05,
    STS_INST_RECOVERY   = 0x06, /* factory reset  (not used by lerobot) */
    STS_INST_RESET      = 0x0A, /* reset          (not used by lerobot) */
    STS_INST_CAL        = 0x0B, /* midpoint cal   (not used by lerobot) */
    STS_INST_SYNC_READ  = 0x82,
    STS_INST_SYNC_WRITE = 0x83,
} sts_instruction_t;

/* Largest packet we ever handle. SYNC_WRITE to a full SO-101 chain is the
 * worst case, but as a slave we only parse one addressed packet at a time;
 * 256 covers any single instruction comfortably. */
#define STS_MAX_PACKET  256
#define STS_MAX_PARAMS  (STS_MAX_PACKET - 6) /* hdr(2)+id+len+inst+cksum = 6 */

/* --- parse result --- */
typedef enum {
    STS_PARSE_OK = 0,       /* a complete, checksum-valid packet was extracted */
    STS_PARSE_INCOMPLETE,   /* need more bytes */
    STS_PARSE_BAD_CHECKSUM, /* complete frame, checksum mismatch -> caller drops */
    STS_PARSE_BAD_FRAME,    /* malformed length/garbage -> caller resyncs */
} sts_parse_status_t;

typedef struct {
    uint8_t id;
    uint8_t instruction;            /* instr (request) or status/error (response) */
    uint8_t params[STS_MAX_PARAMS];
    uint8_t param_count;
} sts_packet_t;

/* ---------------------------------------------------------------------------
 * checksum: ~(sum of all bytes from ID..last param) & 0xFF
 * `buf` points at the ID byte; `len_without_cksum` = number of bytes from ID
 * through the final param (i.e. ID + LEN + INSTR + params), NOT counting the
 * checksum byte itself.
 * ------------------------------------------------------------------------- */
uint8_t sts_checksum(const uint8_t *buf, size_t len_without_cksum);

/* ---------------------------------------------------------------------------
 * Build an instruction packet (used by the host-side test harness) or a
 * response/status packet (used by the slave). Returns the total byte count
 * written to `out`, or 0 if it wouldn't fit.
 *
 * out must have room for STS_MAX_PACKET bytes.
 * ------------------------------------------------------------------------- */
size_t sts_build(uint8_t *out, uint8_t id, uint8_t instr_or_status,
                 const uint8_t *params, uint8_t param_count);

/* ---------------------------------------------------------------------------
 * Streaming parser. Feed bytes as they arrive on the half-duplex bus; it
 * finds the 0xFF 0xFF header, buffers a full frame, validates the checksum,
 * and emits one sts_packet_t.
 *
 * Usage:
 *   sts_parser_t p; sts_parser_init(&p);
 *   for each received byte b:
 *       sts_parse_status_t s = sts_parser_push(&p, b, &pkt);
 *       if (s == STS_PARSE_OK) { handle(&pkt); }
 * ------------------------------------------------------------------------- */
typedef struct {
    uint8_t  buf[STS_MAX_PACKET];
    uint16_t len;        /* bytes buffered so far */
    uint16_t expected;   /* total frame length once known (0 = not yet) */
    uint8_t  hdr_count;  /* consecutive 0xFF seen while hunting for header */
    bool     in_frame;
} sts_parser_t;

void sts_parser_init(sts_parser_t *p);
sts_parse_status_t sts_parser_push(sts_parser_t *p, uint8_t byte, sts_packet_t *out);

/* ---------------------------------------------------------------------------
 * Little-endian helpers (STS multi-byte registers).
 * ------------------------------------------------------------------------- */
uint16_t sts_le_read16(const uint8_t *p);        /* p[0] | p[1]<<8 */
void     sts_le_write16(uint8_t *p, uint16_t v);

/* ---------------------------------------------------------------------------
 * Sign-magnitude helpers. The sign bit sits at `sign_bit` (e.g. 15 for
 * position/velocity, 11 for homing offset, 10 for present load); the low
 * `sign_bit` bits are the magnitude. NOT two's complement.
 *
 *   encode: value in [-(2^sign_bit - 1) .. +(2^sign_bit - 1)] -> raw u16
 *   decode: raw u16 -> signed int
 * ------------------------------------------------------------------------- */
uint16_t sts_sign_mag_encode(int32_t value, uint8_t sign_bit);
int32_t  sts_sign_mag_decode(uint16_t raw, uint8_t sign_bit);

#endif /* STS_PROTOCOL_H */
