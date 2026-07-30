/**
 * @file gbp_frame.c
 */

#include "service/gbp/gbp_frame.h"

#include <string.h>

uint16_t gbp_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            if (crc & 1u) {
                crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            } else {
                crc = (uint16_t)(crc >> 1);
            }
        }
    }
    return crc;
}

size_t gbp_frame_encode(uint8_t seq, uint8_t cmd,
                        const uint8_t *payload, uint8_t payload_len,
                        uint8_t *out, size_t out_cap)
{
    if (!out || payload_len > GBP_MAX_PAYLOAD || (payload_len > 0 && !payload)) {
        return 0;
    }
    uint8_t body_len = (uint8_t)(2u + payload_len);
    size_t total = 3u + body_len + 2u;
    if (out_cap < total) {
        return 0;
    }

    out[0] = GBP_SOF0;
    out[1] = GBP_SOF1;
    out[2] = body_len;
    out[3] = seq;
    out[4] = cmd;
    if (payload_len && payload) {
        memcpy(&out[5], payload, payload_len);
    }

    uint16_t crc = gbp_crc16(&out[2], (size_t)body_len + 1u);
    out[3 + body_len] = (uint8_t)(crc & 0xFF);
    out[3 + body_len + 1] = (uint8_t)((crc >> 8) & 0xFF);
    return total;
}

void gbp_parser_init(gbp_parser_t *p)
{
    if (!p) {
        return;
    }
    memset(p, 0, sizeof(*p));
}

int gbp_parser_feed(gbp_parser_t *p, uint8_t byte, gbp_msg_t *msg, uint8_t *nack_reason)
{
    if (!p || !msg) {
        return -1;
    }

    switch (p->state) {
    case 0:
        if (byte == GBP_SOF0) {
            p->buf[0] = byte;
            p->len = 1;
            p->state = 1;
        }
        return 0;
    case 1:
        if (byte == GBP_SOF1) {
            p->buf[1] = byte;
            p->len = 2;
            p->state = 2;
        } else if (byte == GBP_SOF0) {
            p->buf[0] = byte;
            p->len = 1;
            p->state = 1;
        } else {
            p->state = 0;
            p->len = 0;
        }
        return 0;
    case 2:
        if (byte < 2 || byte > GBP_MAX_LEN) {
            p->state = 0;
            p->len = 0;
            if (nack_reason) {
                *nack_reason = GBP_NACK_LEN;
            }
            return -1;
        }
        p->buf[2] = byte;
        p->expect_len = byte;
        p->len = 3;
        p->state = 3;
        return 0;
    case 3: {
        if (p->len >= sizeof(p->buf)) {
            p->state = 0;
            p->len = 0;
            if (nack_reason) {
                *nack_reason = GBP_NACK_OVERFLOW;
            }
            return -1;
        }
        p->buf[p->len++] = byte;
        size_t need = 3u + (size_t)p->expect_len + 2u;
        if (p->len < need) {
            return 0;
        }

        uint16_t rx_crc = (uint16_t)p->buf[need - 2] | ((uint16_t)p->buf[need - 1] << 8);
        uint16_t calc = gbp_crc16(&p->buf[2], (size_t)p->expect_len + 1u);
        p->state = 0;
        p->len = 0;
        if (rx_crc != calc) {
            if (nack_reason) {
                *nack_reason = GBP_NACK_CRC;
            }
            return -1;
        }

        msg->seq = p->buf[3];
        msg->cmd = p->buf[4];
        msg->payload_len = (uint8_t)(p->expect_len - 2u);
        if (msg->payload_len > 0) {
            memcpy(msg->payload, &p->buf[5], msg->payload_len);
        }
        return 1;
    }
    default:
        p->state = 0;
        p->len = 0;
        return 0;
    }
}
