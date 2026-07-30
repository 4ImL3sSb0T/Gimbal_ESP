/**
 * @file servo_service.h
 * @brief 舵机服务：50 Hz，角度 0–max（180/270 可配）。
 */
#pragma once

#include "service/tools/common_def.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

exit_code_t servo_service_init(void);
exit_code_t servo_service_deinit(void);
bool servo_service_is_ready(void);

/** 设角度 [0, max_angle]，越界钳位 */
exit_code_t servo_service_set_angle(float angle_deg);
float servo_service_get_angle(void);

/**
 * 设置行程上限。仅允许 180 或 270（容差内）。
 * 会按当前角度比例重新映射脉宽。
 */
exit_code_t servo_service_set_max_angle(float max_angle_deg);
float servo_service_get_max_angle(void);

exit_code_t servo_service_set_pulse_us(uint32_t pulse_us);
uint32_t servo_service_get_pulse_us(void);

#ifdef __cplusplus
}
#endif
