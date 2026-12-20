/* mt6701.c — see mt6701.h */
#include "mt6701.h"

uint8_t mt6701_crc6(uint32_t data18)
{
    uint8_t crc = 0;
    for (int i = 17; i >= 0; i--) {
        uint8_t in  = (uint8_t)((data18 >> i) & 1u);
        uint8_t top = (uint8_t)((crc >> 5) & 1u);
        crc = (uint8_t)((crc << 1) & 0x3Fu);
        if (top ^ in)
            crc ^= 0x03u;
    }
    return crc;
}

bool mt6701_decode(const uint8_t b[3], mt6701_frame_t *f)
{
    uint32_t raw = ((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2];
    f->angle  = (uint16_t)((raw >> 10) & 0x3FFFu);
    f->status = (uint8_t)((raw >> 6) & 0xFu);
    f->crc    = (uint8_t)(raw & 0x3Fu);
    f->crc_ok = (mt6701_crc6(raw >> 6) == f->crc);
    return f->crc_ok;
}

bool mt6701_reading_ok(const mt6701_frame_t *f)
{
    return f->crc_ok
        && (f->status & MT6701_MG_FIELD_MASK) == 0
        && (f->status & MT6701_MG_LOSS_TRACK) == 0;
}
