/* tmc2209.h — TMC2209 single-wire UART datagrams + current math (portable C).
 *
 * Datagram formats and CRC8 (poly 0x07, LSB-first per byte) match the bench
 * scripts that talked to the real chip on 2026-11-06 (IOIN read back 0x21000041,
 * GCONF write/readback 0x140, IFCNT incremented). Register addresses and bit
 * positions below are the ones exercised on hardware unless marked otherwise.
 */
#ifndef TMC2209_H
#define TMC2209_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define TMC_SYNC        0x05u
#define TMC_MASTER_ADDR 0xFFu

/* registers */
#define TMC_REG_GCONF      0x00u
#define TMC_REG_GSTAT      0x01u
#define TMC_REG_IFCNT      0x02u
#define TMC_REG_IOIN       0x06u
#define TMC_REG_IHOLD_IRUN 0x10u
#define TMC_REG_TPOWERDOWN 0x11u
#define TMC_REG_CHOPCONF   0x6Cu
#define TMC_REG_DRV_STATUS 0x6Fu
#define TMC_REG_MSCNT      0x6Au

/* Microstep resolution of the STEP input. 256 = native (MicroPlyer has nothing to
 * interpolate, so the field goes exactly where the pulses put it). 8 = the old
 * MS1/MS2-pin setting (1/8 + MicroPlyer interpolation, which assumes a jitter-free
 * STEP rate — datasheet §13.3 — and our per-tick bursts are not). Rebuild with
 * -DSERVO_USTEPS=8 to go back. Max STEP input 1/2 fCLK = 6 MHz (datasheet §13). */
#ifndef SERVO_USTEPS
#define SERVO_USTEPS 256
#endif
/* CHOPCONF as read back on the bench 2026-11-06 (0x15010053: TOFF=3, HSTRT=5,
 * TBL=%10, vsense=0, intpol=1) with MRES[27:24] = 8 - log2(usteps). */
#define TMC_CHOPCONF_BASE  0x10010053u
#define TMC_MRES_BITS(us)  ((us) == 256 ? 0u : (us) == 128 ? 1u : (us) == 64 ? 2u : \
                            (us) == 32 ? 3u : (us) == 16 ? 4u : (us) == 8 ? 5u : \
                            (us) == 4 ? 6u : (us) == 2 ? 7u : 8u)
#define TMC_CHOPCONF_RUN   (TMC_CHOPCONF_BASE | (TMC_MRES_BITS(SERVO_USTEPS) << 24))

/* GCONF bits */
#define TMC_GCONF_I_SCALE_ANALOG (1u << 0)
#define TMC_GCONF_EN_SPREADCYCLE (1u << 2)
#define TMC_GCONF_SHAFT          (1u << 3)
#define TMC_GCONF_PDN_DISABLE    (1u << 6)
#define TMC_GCONF_MSTEP_REG_SEL  (1u << 7)
#define TMC_GCONF_MULTISTEP_FILT (1u << 8)

/* GSTAT bits */
#define TMC_GSTAT_RESET   (1u << 0)
#define TMC_GSTAT_DRV_ERR (1u << 1)
#define TMC_GSTAT_UV_CP   (1u << 2)

/* DRV_STATUS bits */
#define TMC_DS_OTPW  (1u << 0)
#define TMC_DS_OT    (1u << 1)
#define TMC_DS_S2GA  (1u << 2)
#define TMC_DS_S2GB  (1u << 3)
#define TMC_DS_S2VSA (1u << 4)
#define TMC_DS_S2VSB (1u << 5)
#define TMC_DS_OLA   (1u << 6)
#define TMC_DS_OLB   (1u << 7)
#define TMC_DS_T120  (1u << 8)
#define TMC_DS_T143  (1u << 9)
#define TMC_DS_T150  (1u << 10)
#define TMC_DS_T157  (1u << 11)
#define TMC_DS_SHORT_MASK (TMC_DS_S2GA | TMC_DS_S2GB | TMC_DS_S2VSA | TMC_DS_S2VSB)

#define TMC_VERSION_2209 0x21u

uint8_t tmc_crc8(const uint8_t *d, size_t n);

/* 8-byte write datagram. Returns 8. */
size_t tmc_build_write(uint8_t out[8], uint8_t slave, uint8_t reg, uint32_t val);

/* 4-byte read request. Returns 4. */
size_t tmc_build_read(uint8_t out[4], uint8_t slave, uint8_t reg);

/* Validate an 8-byte reply for `reg`; on success store the value. */
bool tmc_parse_reply(const uint8_t in[8], uint8_t reg, uint32_t *val);

/* IHOLD_IRUN register value. */
uint32_t tmc_ihold_irun(uint8_t ihold, uint8_t irun, uint8_t iholddelay);

/* Current scale CS (0..31) for an RMS coil current, vsense=0 (0.325 V full
 * scale), sense resistor in milliohms (+20 mOhm internal). Rounds to nearest.
 *   I_rms = (CS+1)/32 * 0.325 / (Rs + 0.02) / sqrt(2)
 * On this board Rs = 110 mOhm: CS 8 = 0.50 A, 17 = 0.99 A, 29 = 1.66 A. */
uint8_t  tmc_cs_from_ma(uint32_t ma_rms, uint32_t rsense_mohm);
uint32_t tmc_ma_from_cs(uint8_t cs, uint32_t rsense_mohm);

#endif /* TMC2209_H */
