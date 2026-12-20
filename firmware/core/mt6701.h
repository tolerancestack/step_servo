/* mt6701.h — MT6701 magnetic angle encoder, SSI frame decode (portable C).
 *
 * 24-bit SSI frame, MSB first [VERIFIED — MagnTek datasheet Rev 1.9 §7.8.2]:
 *   bits [23:10] angle D[13:0]   (16384 counts / rev)
 *   bits  [9:6]  Mg[3:0] status  (Mg[1:0]: 0 normal, 1 field too strong, 2 too weak;
 *                                 Mg[2]: push-button detected; Mg[3]: loss of track)
 *   bits  [5:0]  CRC-6, poly x^6+x+1, MSB first, over the 18 data bits [23:6]
 * Read as SPI Mode 1 (CPOL 0, CPHA 1) — confirmed on hardware 2026-11-05: Mode 1
 * passes CRC 12/12, modes 0/2/3 fail.
 */
#ifndef MT6701_H
#define MT6701_H

#include <stdint.h>
#include <stdbool.h>

#define MT6701_COUNTS        16384u
#define MT6701_MG_FIELD_MASK 0x3u
#define MT6701_MG_TOO_STRONG 0x1u
#define MT6701_MG_TOO_WEAK   0x2u
#define MT6701_MG_PUSH       0x4u
#define MT6701_MG_LOSS_TRACK 0x8u

typedef struct {
    uint16_t angle;   /* 0..16383 */
    uint8_t  status;  /* Mg[3:0] */
    uint8_t  crc;     /* received CRC */
    bool     crc_ok;
} mt6701_frame_t;

/* CRC-6 over the 18 data bits (angle<<4 | status). */
uint8_t mt6701_crc6(uint32_t data18);

/* Decode 3 SSI bytes (first byte = MSBs). Returns crc_ok. */
bool mt6701_decode(const uint8_t b[3], mt6701_frame_t *f);

/* True when the reading is usable: CRC ok, field normal, not loss-of-track. */
bool mt6701_reading_ok(const mt6701_frame_t *f);

#endif /* MT6701_H */
