/**
 * @file gbp.h
 * @brief Gimbal 二进制协议（GBP 帧格式）：TCP 字节流 → 电磁铁 / 舵机。
 */
#pragma once

#include "service/tools/common_def.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

exit_code_t gbp_init(void);
exit_code_t gbp_deinit(void);

/**
 * 向协议喂入某 TCP 客户端收到的字节（流式组帧）。
 * 应答经 tcp_server_send 回同一 sock。
 */
void gbp_feed(int client_sock, const uint8_t *data, size_t len);

/** 客户端断开时清理对应解析器状态 */
void gbp_on_client_closed(int client_sock);

#ifdef __cplusplus
}
#endif
