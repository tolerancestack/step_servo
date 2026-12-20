/* tmc2209.c — see tmc2209.h */
#include "tmc2209.h"

uint8_t tmc_crc8(const uint8_t *d, size_t n)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < n; i++) {
        uint8_t b = d[i];
        for (int j = 0; j < 8; j++) {
            if (((crc >> 7) ^ (b & 1u)) != 0)
                crc = (uint8_t)((crc << 1) ^ 0x07u);
            else
                crc = (uint8_t)(crc << 1);
            b >>= 1;
        }
    }
    return crc;
}

size_t tmc_build_write(uint8_t out[8], uint8_t slave, uint8_t reg, uint32_t val)
{
    out[0] = TMC_SYNC;
    out[1] = slave;
    out[2] = (uint8_t)(reg | 0x80u);
    out[3] = (uint8_t)(val >> 24);
    out[4] = (uint8_t)(val >> 16);
    out[5] = (uint8_t)(val >> 8);
    out[6] = (uint8_t)val;
    out[7] = tmc_crc8(out, 7);
    return 8;
}

size_t tmc_build_read(uint8_t out[4], uint8_t slave, uint8_t reg)
{
    out[0] = TMC_SYNC;
    out[1] = slave;
    out[2] = (uint8_t)(reg & 0x7Fu);
    out[3] = tmc_crc8(out, 3);
    return 4;
}

bool tmc_parse_reply(const uint8_t in[8], uint8_t reg, uint32_t *val)
{
    if (in[0] != TMC_SYNC || in[1] != TMC_MASTER_ADDR || in[2] != (reg & 0x7Fu))
        return false;
    if (tmc_crc8(in, 7) != in[7])
        return false;
    *val = ((uint32_t)in[3] << 24) | ((uint32_t)in[4] << 16) | ((uint32_t)in[5] << 8) | in[6];
    return true;
}

uint32_t tmc_ihold_irun(uint8_t ihold, uint8_t irun, uint8_t iholddelay)
{
    return ((uint32_t)(iholddelay & 0xFu) << 16) | ((uint32_t)(irun & 0x1Fu) << 8) | (ihold & 0x1Fu);
}

/* (CS+1) = I_mA * 32 * sqrt(2) * (Rs_mOhm + 20) / (325 * 1000) */
uint8_t tmc_cs_from_ma(uint32_t ma_rms, uint32_t rsense_mohm)
{
    uint64_t num = (uint64_t)ma_rms * 32u * 141421u * (rsense_mohm + 20u);
    uint64_t den = (uint64_t)325u * 1000u * 100000u;
    int32_t cs1 = (int32_t)((num + den / 2) / den);   /* rounded CS+1 */
    int32_t cs = cs1 - 1;
    if (cs < 0) cs = 0;
    if (cs > 31) cs = 31;
    return (uint8_t)cs;
}

uint32_t tmc_ma_from_cs(uint8_t cs, uint32_t rsense_mohm)
{
    uint64_t num = (uint64_t)(cs + 1u) * 325u * 1000u * 100000u;
    uint64_t den = (uint64_t)32u * 141421u * (rsense_mohm + 20u);
    return (uint32_t)((num + den / 2) / den);
}
