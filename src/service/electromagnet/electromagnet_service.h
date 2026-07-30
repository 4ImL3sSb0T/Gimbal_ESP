/**
 * @file electromagnet_service.h
 * @brief 电磁铁服务：吸起 / 松开（反向退磁后关断）。
 */
#pragma once

#include "service/tools/common_def.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MAGNET_STATE_IDLE = 0,   /**< 关断 */
    MAGNET_STATE_HOLDING,    /**< 吸合中 */
    MAGNET_STATE_DEMAG,      /**< 松开退磁中 */
} magnet_state_t;

exit_code_t electromagnet_service_init(void);
exit_code_t electromagnet_service_deinit(void);
bool electromagnet_service_is_ready(void);

/** 正向吸合，保持 hold_duty */
exit_code_t electromagnet_service_grab(void);

/**
 * 松开：反向通电 demag_ms 后退磁关断（非阻塞）。
 * 退磁中再次 grab 会取消定时器并立即吸合。
 */
exit_code_t electromagnet_service_release(void);

magnet_state_t electromagnet_service_get_state(void);

/** 吸合占空比 0–100 */
exit_code_t electromagnet_service_set_hold_duty(uint8_t duty_pct);
uint8_t electromagnet_service_get_hold_duty(void);

/** 退磁参数：时长 ms + 占空比 0–100 */
exit_code_t electromagnet_service_set_demag_params(uint32_t demag_ms, uint8_t duty_pct);
void electromagnet_service_get_demag_params(uint32_t *demag_ms, uint8_t *duty_pct);

#ifdef __cplusplus
}
#endif
