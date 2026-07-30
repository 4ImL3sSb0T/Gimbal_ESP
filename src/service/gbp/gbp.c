/**
 * @file gbp.c
 * @brief GBP over TCP：PING/VER + 电磁铁 + 舵机。
 */

#include "service/gbp/gbp.h"
#include "service/gbp/gbp_frame.h"

#include "service/electromagnet/electromagnet_service.h"
#include "service/servo/servo_service.h"
#include "service/tcp/tcp_server.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <string.h>

#define TAG "GBP"

#define GBP_MAX_CLIENTS TCP_SERVER_MAX_CLIENTS

typedef struct {
    int sock;
    gbp_parser_t parser;
} gbp_client_t;

static bool s_inited;
static SemaphoreHandle_t s_tx_lock;
static gbp_client_t s_clients[GBP_MAX_CLIENTS];

static void clients_reset(void)
{
    for (int i = 0; i < GBP_MAX_CLIENTS; i++) {
        s_clients[i].sock = -1;
        gbp_parser_init(&s_clients[i].parser);
    }
}

static gbp_client_t *client_get(int sock)
{
    if (sock < 0) {
        return NULL;
    }
    for (int i = 0; i < GBP_MAX_CLIENTS; i++) {
        if (s_clients[i].sock == sock) {
            return &s_clients[i];
        }
    }
    for (int i = 0; i < GBP_MAX_CLIENTS; i++) {
        if (s_clients[i].sock < 0) {
            s_clients[i].sock = sock;
            gbp_parser_init(&s_clients[i].parser);
            return &s_clients[i];
        }
    }
    return NULL;
}

static void gbp_send_raw(int sock, const uint8_t *frame, size_t len)
{
    if (sock < 0 || !frame || len == 0) {
        return;
    }
    if (s_tx_lock) {
        xSemaphoreTake(s_tx_lock, portMAX_DELAY);
    }
    (void)tcp_server_send(sock, frame, (int)len);
    if (s_tx_lock) {
        xSemaphoreGive(s_tx_lock);
    }
}

static void gbp_send_msg(int sock, uint8_t seq, uint8_t cmd,
                         const uint8_t *payload, uint8_t plen)
{
    uint8_t frame[GBP_MAX_FRAME];
    size_t n = gbp_frame_encode(seq, cmd, payload, plen, frame, sizeof(frame));
    if (n > 0) {
        gbp_send_raw(sock, frame, n);
    }
}

static void send_ack(int sock, uint8_t seq, uint8_t req_cmd, int16_t err,
                     const uint8_t *extra, uint8_t extra_len)
{
    uint8_t pl[GBP_MAX_PAYLOAD];
    uint8_t n = 0;
    pl[n++] = req_cmd;
    gbp_put_i16(&pl[n], err);
    n += 2;
    if (extra && extra_len && (n + extra_len) <= GBP_MAX_PAYLOAD) {
        memcpy(&pl[n], extra, extra_len);
        n = (uint8_t)(n + extra_len);
    }
    gbp_send_msg(sock, seq, GBP_CMD_ACK, pl, n);
}

static void send_nack_frame(int sock, uint8_t reason)
{
    uint8_t pl[1] = { reason };
    gbp_send_msg(sock, 0, GBP_CMD_NACK_FRAME, pl, 1);
}

static void send_magnet_status(int sock, uint8_t seq)
{
    if (!electromagnet_service_is_ready()) {
        send_ack(sock, seq, GBP_CMD_MAGNET_GET, (int16_t)EXIT_NOT_INITIALIZED, NULL, 0);
        return;
    }
    uint32_t demag_ms = 0;
    uint8_t demag_duty = 0;
    electromagnet_service_get_demag_params(&demag_ms, &demag_duty);

    uint8_t pl[7];
    pl[0] = (uint8_t)electromagnet_service_get_state();
    pl[1] = electromagnet_service_get_hold_duty();
    gbp_put_u32(&pl[2], demag_ms);
    pl[6] = demag_duty;
    gbp_send_msg(sock, seq, GBP_CMD_MAGNET_STATUS, pl, 7);
}

static void send_servo_status(int sock, uint8_t seq)
{
    if (!servo_service_is_ready()) {
        send_ack(sock, seq, GBP_CMD_SERVO_GET, (int16_t)EXIT_NOT_INITIALIZED, NULL, 0);
        return;
    }
    uint8_t pl[12];
    gbp_put_f32(&pl[0], servo_service_get_angle());
    gbp_put_f32(&pl[4], servo_service_get_max_angle());
    gbp_put_u32(&pl[8], servo_service_get_pulse_us());
    gbp_send_msg(sock, seq, GBP_CMD_SERVO_STATUS, pl, 12);
}

static void handle_msg(int sock, const gbp_msg_t *m)
{
    switch (m->cmd) {
    case GBP_CMD_PING:
    case GBP_CMD_GET_VER: {
        if (m->payload_len != 0) {
            send_ack(sock, m->seq, m->cmd, (int16_t)EXIT_INVALID_PARAM, NULL, 0);
            break;
        }
        uint8_t ver[2] = { GBP_VER_MAJOR, GBP_VER_MINOR };
        send_ack(sock, m->seq, m->cmd, 0, ver, 2);
        break;
    }

    case GBP_CMD_MAGNET_GRAB: {
        if (m->payload_len != 0) {
            send_ack(sock, m->seq, m->cmd, (int16_t)EXIT_INVALID_PARAM, NULL, 0);
            break;
        }
        if (!electromagnet_service_is_ready()) {
            send_ack(sock, m->seq, m->cmd, (int16_t)EXIT_NOT_INITIALIZED, NULL, 0);
            break;
        }
        exit_code_t r = electromagnet_service_grab();
        send_ack(sock, m->seq, m->cmd, (int16_t)r, NULL, 0);
        break;
    }

    case GBP_CMD_MAGNET_RELEASE: {
        if (m->payload_len != 0) {
            send_ack(sock, m->seq, m->cmd, (int16_t)EXIT_INVALID_PARAM, NULL, 0);
            break;
        }
        if (!electromagnet_service_is_ready()) {
            send_ack(sock, m->seq, m->cmd, (int16_t)EXIT_NOT_INITIALIZED, NULL, 0);
            break;
        }
        exit_code_t r = electromagnet_service_release();
        send_ack(sock, m->seq, m->cmd, (int16_t)r, NULL, 0);
        break;
    }

    case GBP_CMD_MAGNET_GET:
        if (m->payload_len != 0) {
            send_ack(sock, m->seq, m->cmd, (int16_t)EXIT_INVALID_PARAM, NULL, 0);
            break;
        }
        send_magnet_status(sock, m->seq);
        break;

    case GBP_CMD_MAGNET_SET_HOLD: {
        if (m->payload_len != 1) {
            send_ack(sock, m->seq, m->cmd, (int16_t)EXIT_INVALID_PARAM, NULL, 0);
            break;
        }
        if (!electromagnet_service_is_ready()) {
            send_ack(sock, m->seq, m->cmd, (int16_t)EXIT_NOT_INITIALIZED, NULL, 0);
            break;
        }
        exit_code_t r = electromagnet_service_set_hold_duty(m->payload[0]);
        send_ack(sock, m->seq, m->cmd, (int16_t)r, NULL, 0);
        break;
    }

    case GBP_CMD_MAGNET_SET_DEMAG: {
        if (m->payload_len != 5) {
            send_ack(sock, m->seq, m->cmd, (int16_t)EXIT_INVALID_PARAM, NULL, 0);
            break;
        }
        if (!electromagnet_service_is_ready()) {
            send_ack(sock, m->seq, m->cmd, (int16_t)EXIT_NOT_INITIALIZED, NULL, 0);
            break;
        }
        uint32_t ms = gbp_get_u32(&m->payload[0]);
        uint8_t duty = m->payload[4];
        exit_code_t r = electromagnet_service_set_demag_params(ms, duty);
        send_ack(sock, m->seq, m->cmd, (int16_t)r, NULL, 0);
        break;
    }

    case GBP_CMD_SERVO_SET_ANGLE: {
        if (m->payload_len != 4) {
            send_ack(sock, m->seq, m->cmd, (int16_t)EXIT_INVALID_PARAM, NULL, 0);
            break;
        }
        if (!servo_service_is_ready()) {
            send_ack(sock, m->seq, m->cmd, (int16_t)EXIT_NOT_INITIALIZED, NULL, 0);
            break;
        }
        float deg = gbp_get_f32(&m->payload[0]);
        exit_code_t r = servo_service_set_angle(deg);
        send_ack(sock, m->seq, m->cmd, (int16_t)r, NULL, 0);
        break;
    }

    case GBP_CMD_SERVO_GET:
        if (m->payload_len != 0) {
            send_ack(sock, m->seq, m->cmd, (int16_t)EXIT_INVALID_PARAM, NULL, 0);
            break;
        }
        send_servo_status(sock, m->seq);
        break;

    case GBP_CMD_SERVO_SET_MAX: {
        if (m->payload_len != 4) {
            send_ack(sock, m->seq, m->cmd, (int16_t)EXIT_INVALID_PARAM, NULL, 0);
            break;
        }
        if (!servo_service_is_ready()) {
            send_ack(sock, m->seq, m->cmd, (int16_t)EXIT_NOT_INITIALIZED, NULL, 0);
            break;
        }
        float max_deg = gbp_get_f32(&m->payload[0]);
        exit_code_t r = servo_service_set_max_angle(max_deg);
        send_ack(sock, m->seq, m->cmd, (int16_t)r, NULL, 0);
        break;
    }

    case GBP_CMD_SERVO_SET_PULSE: {
        if (m->payload_len != 4) {
            send_ack(sock, m->seq, m->cmd, (int16_t)EXIT_INVALID_PARAM, NULL, 0);
            break;
        }
        if (!servo_service_is_ready()) {
            send_ack(sock, m->seq, m->cmd, (int16_t)EXIT_NOT_INITIALIZED, NULL, 0);
            break;
        }
        uint32_t us = gbp_get_u32(&m->payload[0]);
        exit_code_t r = servo_service_set_pulse_us(us);
        send_ack(sock, m->seq, m->cmd, (int16_t)r, NULL, 0);
        break;
    }

    default:
        send_ack(sock, m->seq, m->cmd, (int16_t)EXIT_NOT_SUPPORTED, NULL, 0);
        break;
    }
}

exit_code_t gbp_init(void)
{
    if (s_inited) {
        return EXIT_ALREADY_INITIALIZED;
    }
    if (!s_tx_lock) {
        s_tx_lock = xSemaphoreCreateMutex();
        if (!s_tx_lock) {
            return EXIT_NO_MEMORY;
        }
    }
    clients_reset();
    s_inited = true;
    ESP_LOGI(TAG, "GBP ready (TCP binary, v%d.%d magnet/servo)",
             GBP_VER_MAJOR, GBP_VER_MINOR);
    return EXIT_OK;
}

exit_code_t gbp_deinit(void)
{
    if (!s_inited) {
        return EXIT_OK;
    }
    s_inited = false;
    clients_reset();
    return EXIT_OK;
}

void gbp_feed(int client_sock, const uint8_t *data, size_t len)
{
    if (!s_inited || !data || len == 0 || client_sock < 0) {
        return;
    }
    gbp_client_t *c = client_get(client_sock);
    if (!c) {
        ESP_LOGW(TAG, "no client slot for sock=%d", client_sock);
        return;
    }
    for (size_t i = 0; i < len; i++) {
        gbp_msg_t msg;
        uint8_t nack = 0;
        int r = gbp_parser_feed(&c->parser, data[i], &msg, &nack);
        if (r == 1) {
            handle_msg(client_sock, &msg);
        } else if (r < 0) {
            send_nack_frame(client_sock, nack);
        }
    }
}

void gbp_on_client_closed(int client_sock)
{
    if (client_sock < 0) {
        return;
    }
    for (int i = 0; i < GBP_MAX_CLIENTS; i++) {
        if (s_clients[i].sock == client_sock) {
            s_clients[i].sock = -1;
            gbp_parser_init(&s_clients[i].parser);
            break;
        }
    }
}
