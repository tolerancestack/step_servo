/* control_table.c — see control_table.h */
#include "control_table.h"
#include "sts_protocol.h"  /* little-endian helpers */
#include <string.h>

typedef enum { REG_RAM, REG_EEPROM } reg_region_t;

typedef struct {
    uint8_t      addr;
    uint8_t      size;      /* 1 or 2 */
    bool         writable;  /* host may WRITE */
    reg_region_t region;    /* EEPROM writes gated on Lock */
    bool         hook;      /* fire side-effect hook when written */
    uint16_t     def;       /* power-on default */
} reg_def_t;

/* STS3215 register table. Defaults per the commanderfun REGISTER_REFERENCE +
 * lerobot (Model_Number=777). Unlisted addresses are reserved flat RAM. */
static const reg_def_t REGS[] = {
    /* addr                      size  wr      region       hook   default */
    { STS_REG_MODEL_NUMBER,       2, false, REG_EEPROM, false, STS_MODEL_NUMBER_VALUE },
    { STS_REG_ID,                 1, true,  REG_EEPROM, true,  1    },
    { STS_REG_BAUD_RATE,          1, true,  REG_EEPROM, true,  0    }, /* 0 = 1 Mbps */
    { STS_REG_RETURN_DELAY,       1, true,  REG_EEPROM, false, 0    },
    { STS_REG_RESPONSE_LEVEL,     1, true,  REG_EEPROM, false, 1    },
    { STS_REG_MIN_ANGLE_LIMIT,    2, true,  REG_EEPROM, false, 0    },
    { STS_REG_MAX_ANGLE_LIMIT,    2, true,  REG_EEPROM, false, 4095 },
    { STS_REG_MAX_TEMP_LIMIT,     1, true,  REG_EEPROM, false, 70   },
    { STS_REG_MAX_VOLT_LIMIT,     1, true,  REG_EEPROM, false, 140  },
    { STS_REG_MIN_VOLT_LIMIT,     1, true,  REG_EEPROM, false, 50   },
    { STS_REG_MAX_TORQUE_LIMIT,   2, true,  REG_EEPROM, false, 1000 },
    { STS_REG_PHASE,              1, true,  REG_EEPROM, false, 0    },
    { STS_REG_UNLOAD_COND,        1, true,  REG_EEPROM, false, 0    },
    { STS_REG_LED_ALARM,          1, true,  REG_EEPROM, false, 0    },
    { STS_REG_P_COEF,             1, true,  REG_EEPROM, false, 32   },
    { STS_REG_D_COEF,             1, true,  REG_EEPROM, false, 32   },
    { STS_REG_I_COEF,             1, true,  REG_EEPROM, false, 0    },
    { STS_REG_MIN_STARTUP,        2, true,  REG_EEPROM, false, 0    },
    { STS_REG_CW_DEAD_ZONE,       1, true,  REG_EEPROM, false, 1    },
    { STS_REG_CCW_DEAD_ZONE,      1, true,  REG_EEPROM, false, 1    },
    { STS_REG_PROTECT_CURRENT,    2, true,  REG_EEPROM, false, 0    },
    { STS_REG_ANGULAR_RES,        1, true,  REG_EEPROM, false, 1    },
    { STS_REG_POSITION_OFFSET,    2, true,  REG_EEPROM, true,  0    },
    { STS_REG_MODE,               1, true,  REG_EEPROM, true,  0    },
    { STS_REG_PROTECT_TORQUE,     1, true,  REG_EEPROM, false, 20   },
    { STS_REG_PROTECT_TIME,       1, true,  REG_EEPROM, false, 200  },
    { STS_REG_OVERLOAD_TORQUE,    1, true,  REG_EEPROM, false, 80   },
    { STS_REG_GEAR_RATIO,         2, true,  REG_EEPROM, false, 100  }, /* vendor; x100, 1000 = 10:1 */
    { STS_REG_MOTOR_DIR,          1, true,  REG_EEPROM, false, STS_MOTOR_DIR_UNKNOWN }, /* vendor */

    { STS_REG_TORQUE_ENABLE,      1, true,  REG_RAM,    true,  0    },
    { STS_REG_ACCELERATION,       1, true,  REG_RAM,    false, 0    },
    { STS_REG_GOAL_POSITION,      2, true,  REG_RAM,    true,  0    },
    { STS_REG_GOAL_TIME,          2, true,  REG_RAM,    false, 0    },
    { STS_REG_GOAL_SPEED,         2, true,  REG_RAM,    false, 0    },
    { STS_REG_TORQUE_LIMIT,       2, true,  REG_RAM,    false, 1000 },
    { STS_REG_LOCK,               1, true,  REG_RAM,    true,  1    }, /* ships locked */
    { STS_REG_PRESENT_POSITION,   2, false, REG_RAM,    false, 0    },
    { STS_REG_PRESENT_SPEED,      2, false, REG_RAM,    false, 0    },
    { STS_REG_PRESENT_LOAD,       2, false, REG_RAM,    false, 0    },
    { STS_REG_PRESENT_VOLTAGE,    1, false, REG_RAM,    false, 0    },
    { STS_REG_PRESENT_TEMP,       1, false, REG_RAM,    false, 0    },
    { STS_REG_ASYNC_WRITE,        1, false, REG_RAM,    false, 0    },
    { STS_REG_SERVO_STATUS,       1, false, REG_RAM,    false, 0    },
    { STS_REG_MOVING,             1, false, REG_RAM,    false, 0    },
    { STS_REG_PRESENT_CURRENT,    2, false, REG_RAM,    false, 0    },
    { STS_REG_PROBE_RESULT,       1, false, REG_RAM,    false, 0    }, /* vendor */
    { STS_REG_TURN_STATE,         1, true,  REG_RAM,    true,  0    }, /* vendor; 0 none / 1 trusted / 2 untrusted */
    { STS_REG_FIELD_LEAD_MS,      1, true,  REG_RAM,    false, 0    }, /* vendor; servo_init sets */
    { STS_REG_STREAM_INTERP,      1, true,  REG_RAM,    false, 0    }, /* vendor; servo_init sets */
    { STS_REG_FIELD_DAMP,         1, true,  REG_RAM,    false, 0    }, /* vendor; 0 = damping off */
    { STS_REG_RAW_ANGLE,          2, false, REG_RAM,    false, 0    }, /* vendor; raw MT6701 0..16383 */
    /* torque-feasibility test mode (vendor RAM; Test_Mode 0 = off = STS path untouched) */
    { STS_REG_TEST_MODE,          1, true,  REG_RAM,    false, 0    },
    { STS_REG_TEST_DELTA,         2, true,  REG_RAM,    false, 0    },
    { STS_REG_TEST_B,             2, true,  REG_RAM,    false, 0    },
    { STS_REG_TEST_DMAX,          2, true,  REG_RAM,    false, 96   },
    { STS_REG_TEST_SPIN,          2, true,  REG_RAM,    false, 0    },
    { STS_REG_TEST_VELMODE,       1, true,  REG_RAM,    false, 0    },
    { STS_REG_TEST_WIN,           1, true,  REG_RAM,    false, 4    },
    { STS_REG_TEST_BURST,         1, true,  REG_RAM,    false, 1    },
    { STS_REG_TEST_FAST,          1, true,  REG_RAM,    false, 1    },
    { STS_REG_ALIGN_STATUS,       1, true,  REG_RAM,    false, 0    },
    { STS_REG_ALIGN_SIGN,         1, true,  REG_RAM,    false, 0    },
    { STS_REG_ALIGN_OFF,          2, true,  REG_RAM,    false, 0    },
    { STS_REG_TEST_FAULT,         1, false, REG_RAM,    false, 0    },
    { STS_REG_TEST_STATE,         1, false, REG_RAM,    false, 0    },
    { STS_REG_TEST_MSCNT,         2, false, REG_RAM,    false, 0xFFFF },
    { STS_REG_TEST_MSERR,         2, false, REG_RAM,    false, 0    },
    { STS_REG_OBS_G,              2, true,  REG_RAM,    false, 0    },
    { STS_REG_OBS_L1,             1, true,  REG_RAM,    false, 64   },
    { STS_REG_OBS_L2,             1, true,  REG_RAM,    false, 20   },
    { STS_REG_TEST_LP,            1, true,  REG_RAM,    false, 0    },
    { STS_REG_TEST_VABORT,        1, true,  REG_RAM,    false, 10   },
    { STS_REG_TEST_TRAVEL,        2, true,  REG_RAM,    false, 300  },
    { STS_REG_TEST_DUR,           2, true,  REG_RAM,    false, 300  },
    { STS_REG_CAP_THR,            2, true,  REG_RAM,    false, 50   },
    { STS_REG_CASC_KP,            2, true,  REG_RAM,    false, 300  },
    { STS_REG_CASC_VMAX,          2, true,  REG_RAM,    false, 8000 },
    { STS_REG_CASC_TARGET,        2, true,  REG_RAM,    false, 0    },
    { STS_REG_CAP_CTL,            1, true,  REG_RAM,    false, 0    },
    { STS_REG_CAP_STATE,          1, false, REG_RAM,    false, 0    },
    { STS_REG_CAP_COUNT,          2, false, REG_RAM,    false, 0    },
    { STS_REG_CAP_TRIG,           2, false, REG_RAM,    false, 0    },
    { STS_REG_CAP_IDX,            2, true,  REG_RAM,    true,  0    },
    { STS_REG_TEST_KS,            2, true,  REG_RAM,    false, 0    },
    { STS_REG_TEST_STEP_MS,       2, true,  REG_RAM,    false, 0    },
    { STS_REG_CAP_DECIM,          1, true,  REG_RAM,    false, 0    },
    /* Test_Mode 6 IDENT (vendor RAM) */
    { STS_REG_ID_AMP,             1, true,  REG_RAM,    false, 10   },
    { STS_REG_ID_F0,              1, true,  REG_RAM,    false, 10   },
    { STS_REG_ID_F1,              1, true,  REG_RAM,    false, 30   },
    { STS_REG_ID_DECIM,           1, true,  REG_RAM,    false, 4    },
    { STS_REG_ID_WIN,             1, true,  REG_RAM,    false, 90   },
    { STS_REG_KP_RANGE,           1, true,  REG_RAM,    false, 0    },
    { STS_REG_DAMP_DB,            1, true,  REG_RAM,    false, 12   },
    { STS_REG_STREAM_STAMP,       2, true,  REG_RAM,    true,  0    },
};
#define NREGS (sizeof(REGS) / sizeof(REGS[0]))

/* Find the register def that owns `addr` (addr may be the 2nd byte of a 2B reg). */
static const reg_def_t *reg_owning(uint8_t addr)
{
    for (size_t i = 0; i < NREGS; i++) {
        if (addr >= REGS[i].addr && addr < REGS[i].addr + REGS[i].size)
            return &REGS[i];
    }
    return NULL; /* reserved flat memory */
}

void sts_ct_init(sts_ctrl_table_t *ct, sts_ct_hook_fn hook, void *hook_ctx)
{
    memset(ct->mem, 0, sizeof ct->mem);
    ct->hook = hook;
    ct->hook_ctx = hook_ctx;
    for (size_t i = 0; i < NREGS; i++) {
        const reg_def_t *r = &REGS[i];
        if (r->size == 2) sts_le_write16(&ct->mem[r->addr], r->def);
        else              ct->mem[r->addr] = (uint8_t)r->def;
    }
}

uint8_t sts_ct_read(const sts_ctrl_table_t *ct, uint8_t addr, uint8_t len, uint8_t *out)
{
    if ((int)addr + (int)len > STS_CT_SIZE) return 0;
    memcpy(out, &ct->mem[addr], len);
    return len;
}

sts_ct_status_t sts_ct_write(sts_ctrl_table_t *ct, uint8_t addr,
                             const uint8_t *data, uint8_t len)
{
    if (len == 0) return STS_CT_OK;
    if ((int)addr + (int)len > STS_CT_SIZE) return STS_CT_ERR_RANGE;

    bool locked = ct->mem[STS_REG_LOCK] != 0;

    /* validate the whole range first — commit nothing on error */
    for (uint8_t i = 0; i < len; i++) {
        uint8_t a = (uint8_t)(addr + i);
        if (a >= STS_REG_CAP_WIN && a < STS_REG_CAP_WIN + STS_CAP_WIN_BYTES)
            return STS_CT_ERR_READONLY;   /* capture read-out window (firmware fills it) */
        const reg_def_t *r = reg_owning(a);
        if (!r) continue; /* reserved flat byte: allowed */
        if (!r->writable) return STS_CT_ERR_READONLY;
        if (r->region == REG_EEPROM && locked) {
            /* allow writing the Lock register itself even while locked
             * (that's how the host unlocks) */
            if (!(r->addr == STS_REG_LOCK)) return STS_CT_ERR_LOCKED;
        }
    }

    /* commit */
    memcpy(&ct->mem[addr], data, len);

    /* fire hooks once per hooked register touched */
    if (ct->hook) {
        for (size_t i = 0; i < NREGS; i++) {
            const reg_def_t *r = &REGS[i];
            if (!r->hook) continue;
            bool touched = (addr < r->addr + r->size) && (addr + len > r->addr);
            if (touched) ct->hook(ct->hook_ctx, r->addr);
        }
    }
    return STS_CT_OK;
}

void sts_ct_set_u16(sts_ctrl_table_t *ct, uint8_t addr, uint16_t v)
{
    if ((int)addr + 2 <= STS_CT_SIZE) sts_le_write16(&ct->mem[addr], v);
}
uint16_t sts_ct_get_u16(const sts_ctrl_table_t *ct, uint8_t addr)
{
    return sts_le_read16(&ct->mem[addr]);
}
void sts_ct_set_u8(sts_ctrl_table_t *ct, uint8_t addr, uint8_t v)
{
    ct->mem[addr] = v;
}
uint8_t sts_ct_get_u8(const sts_ctrl_table_t *ct, uint8_t addr)
{
    return ct->mem[addr];
}
uint8_t sts_ct_id(const sts_ctrl_table_t *ct)             { return ct->mem[STS_REG_ID]; }
uint8_t sts_ct_response_level(const sts_ctrl_table_t *ct) { return ct->mem[STS_REG_RESPONSE_LEVEL]; }
