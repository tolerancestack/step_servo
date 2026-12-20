/* test_protocol.c — host-side unit tests for sts_protocol.
 * Known-good byte vectors from the Feetech protocol reference (spec project-context):
 *   PING id1          = FF FF 01 02 01 FB
 *   READ id1 addr56 2 = FF FF 01 04 02 38 02 BE
 *   WRITE id1 addr42  = FF FF 01 05 03 2A 00 08 C4   (goal pos 2048 = 0x0800 LE)
 */
#include "../core/sts_protocol.h"
#include <stdio.h>
#include <string.h>

static int failures = 0;
static int checks = 0;

#define CHECK(cond, msg) do {                                   \
    checks++;                                                   \
    if (!(cond)) { failures++; printf("FAIL: %s\n", msg); }     \
    else         { printf("ok  : %s\n", msg); }                 \
} while (0)

static int bytes_eq(const uint8_t *a, const uint8_t *b, size_t n)
{
    return memcmp(a, b, n) == 0;
}

static void dump(const char *tag, const uint8_t *b, size_t n)
{
    printf("     %s:", tag);
    for (size_t i = 0; i < n; i++) printf(" %02X", b[i]);
    printf("\n");
}

/* feed a full byte buffer through the streaming parser; expect one OK packet */
static sts_parse_status_t parse_all(const uint8_t *buf, size_t n, sts_packet_t *out)
{
    sts_parser_t p;
    sts_parser_init(&p);
    sts_parse_status_t last = STS_PARSE_INCOMPLETE;
    for (size_t i = 0; i < n; i++)
        last = sts_parser_push(&p, buf[i], out);
    return last;
}

int main(void)
{
    uint8_t out[STS_MAX_PACKET];
    size_t  n;

    /* ---- checksum against the canonical PING ---- */
    /* ID=01 LEN=02 INST=01 -> cksum = ~(01+02+01) = ~04 = 0xFB */
    {
        uint8_t span[] = { 0x01, 0x02, 0x01 };
        uint8_t c = sts_checksum(span, sizeof span);
        CHECK(c == 0xFB, "checksum PING = 0xFB");
    }

    /* ---- build PING id1 ---- */
    {
        const uint8_t expect[] = { 0xFF,0xFF,0x01,0x02,0x01,0xFB };
        n = sts_build(out, 0x01, STS_INST_PING, NULL, 0);
        CHECK(n == sizeof expect, "build PING length = 6");
        if (!bytes_eq(out, expect, n)) dump("got", out, n);
        CHECK(bytes_eq(out, expect, sizeof expect), "build PING bytes = FF FF 01 02 01 FB");
    }

    /* ---- build READ id1 addr56 len2 ---- */
    {
        const uint8_t expect[] = { 0xFF,0xFF,0x01,0x04,0x02,0x38,0x02,0xBE };
        uint8_t params[] = { 56, 2 }; /* addr=0x38, len=0x02 */
        n = sts_build(out, 0x01, STS_INST_READ, params, 2);
        CHECK(n == sizeof expect, "build READ length = 8");
        if (!bytes_eq(out, expect, n)) dump("got", out, n);
        CHECK(bytes_eq(out, expect, sizeof expect), "build READ bytes = FF FF 01 04 02 38 02 BE");
    }

    /* ---- build WRITE id1 addr42 goalpos=2048 ---- */
    {
        const uint8_t expect[] = { 0xFF,0xFF,0x01,0x05,0x03,0x2A,0x00,0x08,0xC4 };
        uint8_t params[3];
        params[0] = 42;                 /* addr 0x2A */
        sts_le_write16(&params[1], 2048); /* 0x0800 LE -> 00 08 */
        n = sts_build(out, 0x01, STS_INST_WRITE, params, 3);
        CHECK(n == sizeof expect, "build WRITE length = 9");
        if (!bytes_eq(out, expect, n)) dump("got", out, n);
        CHECK(bytes_eq(out, expect, sizeof expect), "build WRITE bytes = FF FF 01 05 03 2A 00 08 C4");
    }

    /* ---- parse the canonical PING back ---- */
    {
        const uint8_t ping[] = { 0xFF,0xFF,0x01,0x02,0x01,0xFB };
        sts_packet_t pkt;
        sts_parse_status_t s = parse_all(ping, sizeof ping, &pkt);
        CHECK(s == STS_PARSE_OK, "parse PING = OK");
        CHECK(pkt.id == 0x01, "parse PING id = 1");
        CHECK(pkt.instruction == STS_INST_PING, "parse PING instr = 0x01");
        CHECK(pkt.param_count == 0, "parse PING param_count = 0");
    }

    /* ---- parse READ, check params ---- */
    {
        const uint8_t rd[] = { 0xFF,0xFF,0x01,0x04,0x02,0x38,0x02,0xBE };
        sts_packet_t pkt;
        sts_parse_status_t s = parse_all(rd, sizeof rd, &pkt);
        CHECK(s == STS_PARSE_OK, "parse READ = OK");
        CHECK(pkt.instruction == STS_INST_READ, "parse READ instr = 0x02");
        CHECK(pkt.param_count == 2 && pkt.params[0] == 56 && pkt.params[1] == 2,
              "parse READ params = {56, 2}");
    }

    /* ---- bad checksum is rejected ---- */
    {
        const uint8_t bad[] = { 0xFF,0xFF,0x01,0x02,0x01,0x00 }; /* wrong cksum */
        sts_packet_t pkt;
        sts_parse_status_t s = parse_all(bad, sizeof bad, &pkt);
        CHECK(s == STS_PARSE_BAD_CHECKSUM, "bad checksum -> BAD_CHECKSUM");
    }

    /* ---- leading garbage then a valid packet still parses ---- */
    {
        const uint8_t stream[] = { 0x00,0x12,0xAB,  0xFF,0xFF,0x01,0x02,0x01,0xFB };
        sts_packet_t pkt;
        sts_parse_status_t s = parse_all(stream, sizeof stream, &pkt);
        CHECK(s == STS_PARSE_OK, "garbage-then-PING parses OK");
        CHECK(pkt.id == 0x01, "resync id = 1");
    }

    /* ---- little-endian round trip ---- */
    {
        uint8_t b[2];
        sts_le_write16(b, 2048);
        CHECK(b[0] == 0x00 && b[1] == 0x08, "LE write 2048 = 00 08");
        CHECK(sts_le_read16(b) == 2048, "LE read back = 2048");
    }

    /* ---- sign-magnitude: position (bit 15) ---- */
    {
        /* +1000 = 0x03E8 ; -1000 = magnitude 0x03E8 | 0x8000 = 0x83E8 */
        CHECK(sts_sign_mag_encode(1000, 15) == 0x03E8, "signmag enc +1000 (bit15)");
        CHECK(sts_sign_mag_encode(-1000, 15) == 0x83E8, "signmag enc -1000 (bit15)");
        CHECK(sts_sign_mag_decode(0x83E8, 15) == -1000, "signmag dec 0x83E8 = -1000");
        CHECK(sts_sign_mag_decode(0x03E8, 15) == 1000, "signmag dec 0x03E8 = +1000");
    }

    /* ---- sign-magnitude: homing offset (bit 11) ---- */
    {
        /* -1000 at bit 11: magnitude 0x3E8 | 0x800 = 0xBE8  (matches the Feetech
         * docs example encode_sign_magnitude(-1000, 11) = 0x0BE8) */
        CHECK(sts_sign_mag_encode(-1000, 11) == 0x0BE8, "signmag enc -1000 (bit11) = 0x0BE8");
        CHECK(sts_sign_mag_decode(0x0BE8, 11) == -1000, "signmag dec 0x0BE8 (bit11) = -1000");
        CHECK(sts_sign_mag_encode(1000, 11) == 0x03E8, "signmag enc +1000 (bit11) = 0x03E8");
    }

    printf("\n%d/%d checks passed\n", checks - failures, checks);
    return failures ? 1 : 0;
}
