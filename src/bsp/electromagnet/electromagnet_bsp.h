/**
 * @file electromagnet_bsp.h
 * @brief 电磁铁底层：LEDC PWM + GPIO 方向（DRV PH/EN 模式）。
 */
#pragma once

#include "service/tools/common_def.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * 初始化 DIR GPIO 与 LEDC PWM（输出默认关断 duty=0）。
 */
exit_code_t electromagnet_bsp_init(void);

exit_code_t electromagnet_bsp_deinit(void);

bool electromagnet_bsp_is_ready(void);

/**
 * 设置方向：attract=true 使用 pins 中的吸合极性，false 为反向（退磁）。
 */
exit_code_t electromagnet_bsp_set_dir(bool attract);

/**
 * 设置 PWM 占空比 0–100（0=关断）。
 */
exit_code_t electromagnet_bsp_set_duty_percent(uint8_t duty_pct);

/**
 * 同时设置方向与占空比。
 */
exit_code_t electromagnet_bsp_set_output(bool attract, uint8_t duty_pct);

/** 关断输出（duty=0，方向保持）。 */
exit_code_t electromagnet_bsp_off(void);

#ifdef __cplusplus
}
#endif
