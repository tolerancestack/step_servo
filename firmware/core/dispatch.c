/* dispatch.c — see dispatch.h */
#include "dispatch.h"
#include <string.h>

/* STS status/error bits returned in the response "instruction" (status) byte.
 * We keep it simple: 0 = OK; instruction errors set bit 6 (0x40). */
#define STS_STATUS_OK            0x00
#define STS_STATUS_INSTR_ERROR   0x40

void sts_dispatch_init(sts_dispatcher_t *d, sts_ctrl_table_t *ct)
{
    d->ct = ct;
    d->staged.pending = false;
    d->staged.len = 0;
    d->sync_slot = 0;
}

/* Build a status response packet (id, status byte, optional params). */
static size_t make_status(uint8_t *resp, uint8_t id, uint8_t status,
                          const uint8_t *params, uint8_t nparams)
{
    return sts_build(resp, id, status, params, nparams);
}

size_t sts_dispatch(sts_dispatcher_t *d, const sts_packet_t *pkt, uint8_t *resp)
{
    const uint8_t my_id = sts_ct_id(d->ct);
    const bool    is_broadcast = (pkt->id == STS_BROADCAST_ID);
    const bool    for_me = (pkt->id == my_id);
    const uint8_t resp_level = sts_ct_response_level(d->ct);

    d->sync_slot = 0;

    /* Ignore packets that are neither for us nor broadcast. */
    if (!for_me && !is_broadcast)
        return 0;

    switch (pkt->instruction) {

    case STS_INST_PING:
        /* PING responds even to broadcast — but only *we* answer as ourselves.
         * On broadcast ping we still answer with our own ID. */
        if (for_me || is_broadcast)
            return make_status(resp, my_id, STS_STATUS_OK, NULL, 0);
        return 0;

    case STS_INST_READ: {
        /* params = [addr, len]; reads only answered when addressed (not broadcast). */
        if (!for_me) return 0;
        if (pkt->param_count != 2)
            return make_status(resp, my_id, STS_STATUS_INSTR_ERROR, NULL, 0);
        uint8_t addr = pkt->params[0];
        uint8_t len  = pkt->params[1];
        if (len > STS_MAX_PARAMS)
            return make_status(resp, my_id, STS_STATUS_INSTR_ERROR, NULL, 0);
        uint8_t buf[STS_MAX_PARAMS];
        uint8_t n = sts_ct_read(d->ct, addr, len, buf);
        if (n != len)
            return make_status(resp, my_id, STS_STATUS_INSTR_ERROR, NULL, 0);
        /* READ always answers regardless of response level (resp level 0 only
         * suppresses write ACKs; reads inherently need the data back). */
        return make_status(resp, my_id, STS_STATUS_OK, buf, n);
    }

    case STS_INST_WRITE: {
        /* params = [addr, data...] */
        if (pkt->param_count < 1)
            return (for_me) ? make_status(resp, my_id, STS_STATUS_INSTR_ERROR, NULL, 0) : 0;
        uint8_t addr = pkt->params[0];
        const uint8_t *data = &pkt->params[1];
        uint8_t len = (uint8_t)(pkt->param_count - 1);
        sts_ct_status_t st = sts_ct_write(d->ct, addr, data, len);
        if (is_broadcast) return 0;              /* broadcast writes: act, no reply */
        if (resp_level == STS_RESP_NONE) return 0;
        uint8_t status = (st == STS_CT_OK) ? STS_STATUS_OK : STS_STATUS_INSTR_ERROR;
        return make_status(resp, my_id, status, NULL, 0);
    }

    case STS_INST_REG_WRITE: {
        /* params = [addr, data...] — buffer until ACTION */
        if (pkt->param_count < 1)
            return (for_me) ? make_status(resp, my_id, STS_STATUS_INSTR_ERROR, NULL, 0) : 0;
        d->staged.addr = pkt->params[0];
        d->staged.len  = (uint8_t)(pkt->param_count - 1);
        memcpy(d->staged.data, &pkt->params[1], d->staged.len);
        d->staged.pending = true;
        if (is_broadcast) return 0;
        if (resp_level == STS_RESP_NONE) return 0;
        return make_status(resp, my_id, STS_STATUS_OK, NULL, 0);
    }

    case STS_INST_ACTION:
        /* apply any staged reg-write; usually broadcast → no reply */
        if (d->staged.pending) {
            sts_ct_write(d->ct, d->staged.addr, d->staged.data, d->staged.len);
            d->staged.pending = false;
        }
        if (is_broadcast || resp_level == STS_RESP_NONE) return 0;
        return make_status(resp, my_id, STS_STATUS_OK, NULL, 0);

    case STS_INST_SYNC_WRITE: {
        /* params = [addr, len, id0, d0.., id1, d1.., ...]
         * Find our slice and apply it. Never respond to SYNC_WRITE. */
        if (pkt->param_count < 2) return 0;
        uint8_t addr = pkt->params[0];
        uint8_t len  = pkt->params[1];
        if (len == 0) return 0;
        uint8_t i = 2;
        while (i + 1 + len <= pkt->param_count) {
            uint8_t sid = pkt->params[i];
            const uint8_t *slice = &pkt->params[i + 1];
            if (sid == my_id) {
                sts_ct_write(d->ct, addr, slice, len);
                break;
            }
            i += (uint8_t)(1 + len);
        }
        return 0;
    }

    case STS_INST_SYNC_READ: {
        /* params = [addr, len, id0, id1, ...]
         * If our id is in the list, respond with our data. (On a real bus each
         * slave answers in ID order after its return delay; for emulation we
         * answer when our id appears.) */
        if (pkt->param_count < 3) return 0;
        uint8_t addr = pkt->params[0];
        uint8_t len  = pkt->params[1];
        bool mine = false;
        uint8_t slot = 0;
        for (uint8_t i = 2; i < pkt->param_count; i++) {
            if (pkt->params[i] == my_id) { mine = true; break; }
            slot++;
        }
        if (!mine) return 0;
        d->sync_slot = slot;
        if (len > STS_MAX_PARAMS) return 0;
        uint8_t buf[STS_MAX_PARAMS];
        uint8_t n = sts_ct_read(d->ct, addr, len, buf);
        return make_status(resp, my_id, STS_STATUS_OK, buf, n);
    }

    default:
        /* RECOVERY/RESET/CAL and anything else: not needed for lerobot drop-in.
         * Acknowledge if addressed + response enabled, else ignore. */
        if (for_me && resp_level != STS_RESP_NONE)
            return make_status(resp, my_id, STS_STATUS_INSTR_ERROR, NULL, 0);
        return 0;
    }
}
