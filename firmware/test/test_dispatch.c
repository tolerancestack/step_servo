/* test_dispatch.c — host-side tests for control_table + dispatch + hooks.
 * Builds instruction packets with sts_build, feeds them to the dispatcher, and
 * checks responses + control-table side effects. */
#include "../core/sts_protocol.h"
#include "../core/control_table.h"
#include "../core/dispatch.h"
#include <stdio.h>
#include <string.h>

static int failures = 0, checks = 0;
#define CHECK(cond, msg) do {                               \
    checks++;                                               \
    if (!(cond)) { failures++; printf("FAIL: %s\n", msg); } \
    else         { printf("ok  : %s\n", msg); }             \
} while (0)

/* --- hook capture: record which register addresses fired --- */
static uint8_t  hook_log[32];
static int      hook_n;
static void hook_reset(void) { hook_n = 0; }
static void test_hook(void *ctx, uint8_t addr) {
    (void)ctx;
    if (hook_n < (int)sizeof hook_log) hook_log[hook_n++] = addr;
}
static bool hook_fired(uint8_t addr) {
    for (int i = 0; i < hook_n; i++) if (hook_log[i] == addr) return true;
    return false;
}

/* helper: build a packet struct directly (skip the wire round-trip) */
static void mkpkt(sts_packet_t *p, uint8_t id, uint8_t instr,
                  const uint8_t *params, uint8_t n) {
    p->id = id; p->instruction = instr; p->param_count = n;
    if (n) memcpy(p->params, params, n);
}

/* parse a response buffer back into a packet for checking */
static bool parse_resp(const uint8_t *buf, size_t n, sts_packet_t *out) {
    sts_parser_t p; sts_parser_init(&p);
    sts_parse_status_t s = STS_PARSE_INCOMPLETE;
    for (size_t i = 0; i < n; i++) s = sts_parser_push(&p, buf[i], out);
    return s == STS_PARSE_OK;
}

int main(void)
{
    sts_ctrl_table_t ct;
    sts_dispatcher_t d;
    uint8_t resp[STS_MAX_PACKET];
    size_t  n;
    sts_packet_t pkt, rp;

    /* ---- defaults ---- */
    sts_ct_init(&ct, test_hook, NULL);
    CHECK(sts_ct_get_u16(&ct, STS_REG_MODEL_NUMBER) == 777, "Model_Number default = 777");
    CHECK(sts_ct_id(&ct) == 1, "default ID = 1");
    CHECK(sts_ct_get_u8(&ct, STS_REG_BAUD_RATE) == 0, "default baud index = 0 (1 Mbps)");
    CHECK(sts_ct_get_u16(&ct, STS_REG_MAX_ANGLE_LIMIT) == 4095, "default max angle = 4095");
    CHECK(sts_ct_get_u8(&ct, STS_REG_LOCK) == 1, "ships EEPROM-locked (Lock=1)");

    sts_dispatch_init(&d, &ct);

    /* ---- PING (id 1) → status response with our id ---- */
    mkpkt(&pkt, 1, STS_INST_PING, NULL, 0);
    n = sts_dispatch(&d, &pkt, resp);
    CHECK(n > 0, "PING produces a response");
    CHECK(parse_resp(resp, n, &rp) && rp.id == 1, "PING response id = 1");

    /* ---- PING to another ID → no response ---- */
    mkpkt(&pkt, 5, STS_INST_PING, NULL, 0);
    n = sts_dispatch(&d, &pkt, resp);
    CHECK(n == 0, "PING to other id → no response");

    /* ---- broadcast PING → we still answer ---- */
    mkpkt(&pkt, STS_BROADCAST_ID, STS_INST_PING, NULL, 0);
    n = sts_dispatch(&d, &pkt, resp);
    CHECK(n > 0 && parse_resp(resp, n, &rp) && rp.id == 1, "broadcast PING → we answer as id 1");

    /* ---- READ Model_Number (addr 3, len 2) → 777 LE ---- */
    { uint8_t pr[2] = { STS_REG_MODEL_NUMBER, 2 };
      mkpkt(&pkt, 1, STS_INST_READ, pr, 2);
      n = sts_dispatch(&d, &pkt, resp);
      CHECK(parse_resp(resp, n, &rp) && rp.param_count == 2, "READ model# returns 2 bytes");
      CHECK(sts_le_read16(rp.params) == 777, "READ model# = 777");
    }

    /* ---- READ Present_Position after firmware publishes it ---- */
    sts_ct_set_u16(&ct, STS_REG_PRESENT_POSITION, 2048);
    { uint8_t pr[2] = { STS_REG_PRESENT_POSITION, 2 };
      mkpkt(&pkt, 1, STS_INST_READ, pr, 2);
      n = sts_dispatch(&d, &pkt, resp);
      CHECK(parse_resp(resp, n, &rp) && sts_le_read16(rp.params) == 2048,
            "READ Present_Position = 2048");
    }

    /* ---- WRITE Goal_Position (RAM, writable) → commits + fires hook ---- */
    hook_reset();
    { uint8_t pr[3]; pr[0] = STS_REG_GOAL_POSITION; sts_le_write16(&pr[1], 1500);
      mkpkt(&pkt, 1, STS_INST_WRITE, pr, 3);
      n = sts_dispatch(&d, &pkt, resp);
      CHECK(sts_ct_get_u16(&ct, STS_REG_GOAL_POSITION) == 1500, "WRITE Goal_Position commits 1500");
      CHECK(hook_fired(STS_REG_GOAL_POSITION), "WRITE Goal_Position fires hook");
      CHECK(n > 0, "WRITE (addressed) ACKs by default");
    }

    /* ---- WRITE to read-only Present_Position → rejected ---- */
    { uint8_t pr[3]; pr[0] = STS_REG_PRESENT_POSITION; sts_le_write16(&pr[1], 999);
      mkpkt(&pkt, 1, STS_INST_WRITE, pr, 3);
      n = sts_dispatch(&d, &pkt, resp);
      CHECK(parse_resp(resp, n, &rp) && (rp.instruction & 0x40),
            "WRITE to R/O Present_Position → error status");
      CHECK(sts_ct_get_u16(&ct, STS_REG_PRESENT_POSITION) == 2048,
            "R/O register unchanged after rejected write");
    }

    /* ---- EEPROM lock gating: ID write rejected while locked ---- */
    CHECK(sts_ct_get_u8(&ct, STS_REG_LOCK) == 1, "still locked");
    { uint8_t pr[2] = { STS_REG_ID, 7 };
      mkpkt(&pkt, 1, STS_INST_WRITE, pr, 2);
      n = sts_dispatch(&d, &pkt, resp);
      CHECK(sts_ct_id(&ct) == 1, "ID write rejected while EEPROM locked");
      CHECK(parse_resp(resp, n, &rp) && (rp.instruction & 0x40), "locked ID write → error status");
    }

    /* ---- unlock (write Lock=0), then ID write succeeds + hook fires ---- */
    { uint8_t pr[2] = { STS_REG_LOCK, 0 };
      mkpkt(&pkt, 1, STS_INST_WRITE, pr, 2);
      sts_dispatch(&d, &pkt, resp);
      CHECK(sts_ct_get_u8(&ct, STS_REG_LOCK) == 0, "Lock cleared to 0");
    }
    hook_reset();
    { uint8_t pr[2] = { STS_REG_ID, 7 };
      mkpkt(&pkt, 1, STS_INST_WRITE, pr, 2);
      sts_dispatch(&d, &pkt, resp);
      CHECK(sts_ct_id(&ct) == 7, "ID write succeeds after unlock → ID = 7");
      CHECK(hook_fired(STS_REG_ID), "ID write fires hook");
    }

    /* ---- now our ID is 7: a WRITE to id 1 should be ignored ---- */
    { uint8_t pr[3]; pr[0] = STS_REG_GOAL_POSITION; sts_le_write16(&pr[1], 10);
      mkpkt(&pkt, 1, STS_INST_WRITE, pr, 3);
      n = sts_dispatch(&d, &pkt, resp);
      CHECK(n == 0 && sts_ct_get_u16(&ct, STS_REG_GOAL_POSITION) == 1500,
            "write to old id 1 ignored now that we are id 7");
    }

    /* ---- REG_WRITE + ACTION ---- */
    hook_reset();
    { uint8_t pr[3]; pr[0] = STS_REG_GOAL_POSITION; sts_le_write16(&pr[1], 3000);
      mkpkt(&pkt, 7, STS_INST_REG_WRITE, pr, 3);
      sts_dispatch(&d, &pkt, resp);
      CHECK(sts_ct_get_u16(&ct, STS_REG_GOAL_POSITION) == 1500,
            "REG_WRITE does NOT apply before ACTION");
      /* ACTION (broadcast) */
      mkpkt(&pkt, STS_BROADCAST_ID, STS_INST_ACTION, NULL, 0);
      n = sts_dispatch(&d, &pkt, resp);
      CHECK(sts_ct_get_u16(&ct, STS_REG_GOAL_POSITION) == 3000, "ACTION applies staged REG_WRITE");
      CHECK(hook_fired(STS_REG_GOAL_POSITION), "ACTION fires Goal_Position hook");
      CHECK(n == 0, "broadcast ACTION → no response");
    }

    /* ---- SYNC_WRITE with our id (7) among several ---- */
    hook_reset();
    { /* addr=Goal_Position, len=2, [id3:d][id7:d][id9:d] */
      uint8_t pr[32]; uint8_t k = 0;
      pr[k++] = STS_REG_GOAL_POSITION; pr[k++] = 2;
      pr[k++] = 3;  sts_le_write16(&pr[k], 100);  k += 2;
      pr[k++] = 7;  sts_le_write16(&pr[k], 777);  k += 2;   /* ours */
      pr[k++] = 9;  sts_le_write16(&pr[k], 200);  k += 2;
      mkpkt(&pkt, STS_BROADCAST_ID, STS_INST_SYNC_WRITE, pr, k);
      n = sts_dispatch(&d, &pkt, resp);
      CHECK(sts_ct_get_u16(&ct, STS_REG_GOAL_POSITION) == 777, "SYNC_WRITE applies OUR slice (777)");
      CHECK(n == 0, "SYNC_WRITE → never responds");
    }

    /* ---- SYNC_READ with our id present → respond with our data ---- */
    { uint8_t pr[8]; uint8_t k = 0;
      pr[k++] = STS_REG_PRESENT_POSITION; pr[k++] = 2;
      pr[k++] = 3; pr[k++] = 7; pr[k++] = 9;
      mkpkt(&pkt, STS_BROADCAST_ID, STS_INST_SYNC_READ, pr, k);
      n = sts_dispatch(&d, &pkt, resp);
      CHECK(n > 0 && parse_resp(resp, n, &rp) && rp.id == 7,
            "SYNC_READ (our id listed) → we respond as id 7");
      CHECK(sts_le_read16(rp.params) == 2048, "SYNC_READ returns our Present_Position");
    }

    /* ---- SYNC_READ without our id → silent ---- */
    { uint8_t pr[5] = { STS_REG_PRESENT_POSITION, 2, 3, 9, 11 };
      mkpkt(&pkt, STS_BROADCAST_ID, STS_INST_SYNC_READ, pr, 5);
      n = sts_dispatch(&d, &pkt, resp);
      CHECK(n == 0, "SYNC_READ (our id absent) → silent");
    }

    /* ---- Response Level 0 suppresses write ACK ---- */
    sts_ct_set_u8(&ct, STS_REG_RESPONSE_LEVEL, STS_RESP_NONE);
    { uint8_t pr[3]; pr[0] = STS_REG_GOAL_POSITION; sts_le_write16(&pr[1], 50);
      mkpkt(&pkt, 7, STS_INST_WRITE, pr, 3);
      n = sts_dispatch(&d, &pkt, resp);
      CHECK(n == 0, "response level 0 → WRITE not ACKed");
      CHECK(sts_ct_get_u16(&ct, STS_REG_GOAL_POSITION) == 50, "...but WRITE still applied");
    }

    printf("\n%d/%d checks passed\n", checks - failures, checks);
    return failures ? 1 : 0;
}
