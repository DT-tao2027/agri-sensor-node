#include "protocol.h"

#include <string.h>

enum {
    ST_SOF0 = 0,
    ST_SOF1,
    ST_LEN,
    ST_CMD,
    ST_PAYLOAD,
    ST_CRC_LO,
    ST_CRC_HI
};

static uint16_t crc16_update(uint16_t crc, uint8_t byte)
{
    int b;

    crc ^= (uint16_t)byte;
    for (b = 0; b < 8; b++) {
        if ((crc & 0x0001u) != 0u) {
            crc = (uint16_t)((crc >> 1) ^ 0xA001u);
        } else {
            crc = (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

uint16_t proto_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    size_t   i;

    for (i = 0u; i < len; i++) {
        crc = crc16_update(crc, data[i]);
    }
    return crc;
}

size_t proto_encode(uint8_t cmd, const uint8_t *payload, uint8_t len,
                    uint8_t *out, size_t out_cap)
{
    size_t   total;
    uint16_t crc;

    if (out == NULL || len > PROTO_MAX_PAYLOAD) {
        return 0u;
    }
    if (len > 0u && payload == NULL) {
        return 0u;
    }
    total = 2u + 1u + 1u + (size_t)len + 2u;
    if (out_cap < total) {
        return 0u;
    }

    out[0] = PROTO_SOF0;
    out[1] = PROTO_SOF1;
    out[2] = (uint8_t)(len + 1u); /* LEN = CMD + DATA */
    out[3] = cmd;
    if (len > 0u) {
        memcpy(&out[4], payload, len);
    }
    crc = proto_crc16(&out[2], (size_t)len + 2u);
    out[4u + len] = (uint8_t)(crc & 0xFFu);
    out[5u + len] = (uint8_t)(crc >> 8);
    return total;
}

void proto_parser_init(proto_parser_t *p)
{
    memset(p, 0, sizeof(*p));
    p->state = (uint8_t)ST_SOF0;
}

bool proto_parser_feed(proto_parser_t *p, uint8_t byte, proto_frame_t *out)
{
    switch (p->state) {
    case ST_SOF0:
        if (byte == PROTO_SOF0) {
            p->state = (uint8_t)ST_SOF1;
        }
        break;

    case ST_SOF1:
        if (byte == PROTO_SOF1) {
            p->state = (uint8_t)ST_LEN;
        } else if (byte != PROTO_SOF0) {
            p->state = (uint8_t)ST_SOF0;
        } /* byte == 0xAA：仍然是帧头 1，留在本状态 */
        break;

    case ST_LEN:
        if (byte == 0u || byte > (uint8_t)(PROTO_MAX_PAYLOAD + 1u)) {
            /* 非法长度：丢弃，若当前字节是 0xAA 则当作新的帧头 1 */
            p->state = (byte == PROTO_SOF0) ? (uint8_t)ST_SOF1 : (uint8_t)ST_SOF0;
        } else {
            p->payload_len = (uint8_t)(byte - 1u);
            p->crc_calc    = crc16_update(0xFFFFu, byte);
            p->state       = (uint8_t)ST_CMD;
        }
        break;

    case ST_CMD:
        p->cmd       = byte;
        p->crc_calc  = crc16_update(p->crc_calc, byte);
        p->idx       = 0u;
        p->state     = (p->payload_len == 0u) ? (uint8_t)ST_CRC_LO : (uint8_t)ST_PAYLOAD;
        break;

    case ST_PAYLOAD:
        p->buf[p->idx] = byte;
        p->idx++;
        p->crc_calc = crc16_update(p->crc_calc, byte);
        if (p->idx >= p->payload_len) {
            p->state = (uint8_t)ST_CRC_LO;
        }
        break;

    case ST_CRC_LO:
        p->crc_recv = (uint16_t)byte;
        p->state    = (uint8_t)ST_CRC_HI;
        break;

    case ST_CRC_HI:
        p->crc_recv |= (uint16_t)((uint16_t)byte << 8);
        p->state = (uint8_t)ST_SOF0;
        if (p->crc_recv == p->crc_calc && out != NULL) {
            out->cmd = p->cmd;
            out->len = p->payload_len;
            if (p->payload_len > 0u) {
                memcpy(out->payload, p->buf, p->payload_len);
            }
            return true;
        }
        break;

    default:
        p->state = (uint8_t)ST_SOF0;
        break;
    }
    return false;
}
