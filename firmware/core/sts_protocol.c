/* sts_protocol.c — see sts_protocol.h */
#include "sts_protocol.h"

uint8_t sts_checksum(const uint8_t *buf, size_t len_without_cksum)
{
    uint32_t sum = 0;
    for (size_t i = 0; i < len_without_cksum; i++)
        sum += buf[i];
    return (uint8_t)(~sum & 0xFF);
}

size_t sts_build(uint8_t *out, uint8_t id, uint8_t instr_or_status,
                 const uint8_t *params, uint8_t param_count)
{
    /* total = hdr(2) + id + len + instr + params + cksum */
    size_t total = 2 + 1 + 1 + 1 + param_count + 1;
    if (total > STS_MAX_PACKET)
        return 0;

    out[0] = STS_HEADER_BYTE;
    out[1] = STS_HEADER_BYTE;
    out[2] = id;
    out[3] = (uint8_t)(param_count + 2); /* LENGTH = params + instr + cksum */
    out[4] = instr_or_status;
    for (uint8_t i = 0; i < param_count; i++)
        out[5 + i] = params[i];

    /* checksum covers ID..last param: that's &out[2] for (2 + param_count) bytes
     * (id, len, instr) = 3 bytes + params ... wait: id+len+instr = 3, + params */
    size_t cksum_span = 3 + param_count; /* id, len, instr, params */
    out[5 + param_count] = sts_checksum(&out[2], cksum_span);
    return total;
}

void sts_parser_init(sts_parser_t *p)
{
    p->len = 0;
    p->expected = 0;
    p->hdr_count = 0;
    p->in_frame = false;
}

sts_parse_status_t sts_parser_push(sts_parser_t *p, uint8_t byte, sts_packet_t *out)
{
    if (!p->in_frame) {
        /* hunting for the 0xFF 0xFF header */
        if (byte == STS_HEADER_BYTE) {
            p->hdr_count++;
            if (p->hdr_count >= 2) {
                /* start a frame; buf[0..1] = header */
                p->buf[0] = STS_HEADER_BYTE;
                p->buf[1] = STS_HEADER_BYTE;
                p->len = 2;
                p->expected = 0;
                p->in_frame = true;
                p->hdr_count = 0;
            }
        } else {
            p->hdr_count = 0;
        }
        return STS_PARSE_INCOMPLETE;
    }

    /* in a frame: accumulate */
    if (p->len < STS_MAX_PACKET)
        p->buf[p->len++] = byte;
    else {
        /* overflow -> resync */
        sts_parser_init(p);
        return STS_PARSE_BAD_FRAME;
    }

    /* once we have the LENGTH byte (index 3), compute total expected size */
    if (p->expected == 0 && p->len >= 4) {
        uint8_t length = p->buf[3];
        /* LENGTH counts instr + params + cksum; total = hdr(2)+id+len byte(2)+LENGTH */
        p->expected = 2 /*hdr*/ + 1 /*id*/ + 1 /*len*/ + length;
        if (p->expected > STS_MAX_PACKET || length < 2) {
            sts_parser_init(p);
            return STS_PARSE_BAD_FRAME;
        }
    }

    if (p->expected != 0 && p->len == p->expected) {
        /* full frame buffered — validate checksum */
        uint8_t length = p->buf[3];
        size_t cksum_span = 1 /*id*/ + 1 /*len*/ + 1 /*instr*/ + (length - 2); /*params*/
        uint8_t calc = sts_checksum(&p->buf[2], cksum_span);
        uint8_t recv = p->buf[p->expected - 1];

        sts_parse_status_t status;
        if (calc == recv) {
            out->id = p->buf[2];
            out->instruction = p->buf[4];
            out->param_count = (uint8_t)(length - 2);
            for (uint8_t i = 0; i < out->param_count; i++)
                out->params[i] = p->buf[5 + i];
            status = STS_PARSE_OK;
        } else {
            status = STS_PARSE_BAD_CHECKSUM;
        }
        sts_parser_init(p);
        return status;
    }

    return STS_PARSE_INCOMPLETE;
}

uint16_t sts_le_read16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

void sts_le_write16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
}

uint16_t sts_sign_mag_encode(int32_t value, uint8_t sign_bit)
{
    uint16_t mag_mask = (uint16_t)((1u << sign_bit) - 1u);
    uint16_t raw;
    if (value < 0) {
        uint32_t mag = (uint32_t)(-value) & mag_mask;
        raw = (uint16_t)(mag | (1u << sign_bit));
    } else {
        raw = (uint16_t)((uint32_t)value & mag_mask);
    }
    return raw;
}

int32_t sts_sign_mag_decode(uint16_t raw, uint8_t sign_bit)
{
    uint16_t mag_mask = (uint16_t)((1u << sign_bit) - 1u);
    int32_t mag = (int32_t)(raw & mag_mask);
    if (raw & (1u << sign_bit))
        return -mag;
    return mag;
}
