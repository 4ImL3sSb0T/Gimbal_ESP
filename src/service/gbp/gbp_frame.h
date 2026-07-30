/**
 * @file gbp_frame.h
 * @brief 二进制帧编解码（与 StepMotor GBP 同布局：AA 55 + len + seq + cmd + payload + CRC16）。
 */
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GBP_SOF0            0xAAu
#define GBP_SOF1            0x55u
#define GBP_MAX_LEN         64u
#define GBP_MAX_PAYLOAD     (GBP_MAX_LEN - 2u)
#define GBP_MAX_FRAME       (3u + GBP_MAX_LEN + 2u)

#define GBP_VER_MAJOR       1u
#define GBP_VER_MINOR       1u  /* Gimbal: + magnet/servo cmds */

/* Host → device (common) */
#define GBP_CMD_PING            0x01u
#define GBP_CMD_GET_VER         0x02u

/* Host → device (electromagnet) */
#define GBP_CMD_MAGNET_GRAB     0x40u
#define GBP_CMD_MAGNET_RELEASE  0x41u
#define GBP_CMD_MAGNET_GET      0x42u
#define GBP_CMD_MAGNET_SET_HOLD 0x43u  /* u8 duty 0–100 */
#define GBP_CMD_MAGNET_SET_DEMAG 0x44u /* u32 ms + u8 duty */

/* Host → device (servo) */
#define GBP_CMD_SERVO_SET_ANGLE 0x50u  /* f32 deg */
#define GBP_CMD_SERVO_GET       0x51u
#define GBP_CMD_SERVO_SET_MAX   0x52u  /* f32 180|270 */
#define GBP_CMD_SERVO_SET_PULSE 0x53u  /* u32 us */

/* Device → host */
#define GBP_CMD_ACK             0x80u
#define GBP_CMD_MAGNET_STATUS   0x85u
#define GBP_CMD_SERVO_STATUS    0x86u
#define GBP_CMD_NACK_FRAME      0x8Fu

#define GBP_NACK_CRC            0u
#define GBP_NACK_LEN            1u
#define GBP_NACK_OVERFLOW       2u

typedef struct {
    uint8_t seq;
    uint8_t cmd;
    uint8_t payload[GBP_MAX_PAYLOAD];
    uint8_t payload_len;
} gbp_msg_t;

uint16_t gbp_crc16(const uint8_t *data, size_t len);

size_t gbp_frame_encode(uint8_t seq, uint8_t cmd,
                        const uint8_t *payload, uint8_t payload_len,
                        uint8_t *out, size_t out_cap);

typedef struct {
    uint8_t buf[GBP_MAX_FRAME];
    size_t len;
    int state;
    uint8_t expect_len;
} gbp_parser_t;

void gbp_parser_init(gbp_parser_t *p);

/** @return 1 frame OK, 0 need more, -1 bad frame */
int gbp_parser_feed(gbp_parser_t *p, uint8_t byte, gbp_msg_t *msg, uint8_t *nack_reason);

static inline void gbp_put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
}
static inline void gbp_put_i16(uint8_t *p, int16_t v)
{
    gbp_put_u16(p, (uint16_t)v);
}
static inline void gbp_put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
    p[3] = (uint8_t)((v >> 24) & 0xFF);
}
static inline void gbp_put_i32(uint8_t *p, int32_t v)
{
    gbp_put_u32(p, (uint32_t)v);
}
static inline void gbp_put_f32(uint8_t *p, float f)
{
    union {
        float f;
        uint32_t u;
    } x;
    x.f = f;
    gbp_put_u32(p, x.u);
}
static inline uint16_t gbp_get_u16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}
static inline int16_t gbp_get_i16(const uint8_t *p)
{
    return (int16_t)gbp_get_u16(p);
}
static inline uint32_t gbp_get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline int32_t gbp_get_i32(const uint8_t *p)
{
    return (int32_t)gbp_get_u32(p);
}
static inline float gbp_get_f32(const uint8_t *p)
{
    union {
        uint32_t u;
        float f;
    } x;
    x.u = gbp_get_u32(p);
    return x.f;
}

#ifdef __cplusplus
}
#endif
