/* dispatch.h — STS3215 instruction dispatch (slave side).
 *
 * Takes a parsed instruction packet + the control table and produces an optional
 * response packet. Handles PING / READ / WRITE / REG_WRITE / ACTION / SYNC_READ /
 * SYNC_WRITE, broadcast rules, and Response-Level suppression.
 *
 * Pure logic, host-testable. The bus layer feeds it parsed packets and sends any
 * response bytes it returns.
 */
#ifndef STS_DISPATCH_H
#define STS_DISPATCH_H

#include "sts_protocol.h"
#include "control_table.h"

/* Reg-write staging buffer (for REG_WRITE → ACTION). */
typedef struct {
    bool    pending;
    uint8_t addr;
    uint8_t data[STS_MAX_PARAMS];
    uint8_t len;
} sts_regwrite_t;

typedef struct {
    sts_ctrl_table_t *ct;
    sts_regwrite_t    staged;
    /* Set by sts_dispatch for SYNC_READ: our 0-based position in the ID list.
     * The bus layer waits for this many status packets from the servos listed
     * ahead of us before answering, so chained nodes don't talk over each other.
     * 0 for every other response. [INFERRED — modelled on Dynamixel-style
     * sequential sync-read replies; not yet checked against a real STS3215 chain.] */
    uint8_t           sync_slot;
} sts_dispatcher_t;

void sts_dispatch_init(sts_dispatcher_t *d, sts_ctrl_table_t *ct);

/* Process one parsed packet. Writes any response into `resp` (room for
 * STS_MAX_PACKET) and returns its length; returns 0 when no response is due
 * (broadcast non-ping, packet for another ID, response-level suppression).
 *
 * Side effects (control-table writes, torque/goal hooks, staged reg-writes,
 * ACTION commits) happen as part of processing. */
size_t sts_dispatch(sts_dispatcher_t *d, const sts_packet_t *pkt, uint8_t *resp);

#endif /* STS_DISPATCH_H */
