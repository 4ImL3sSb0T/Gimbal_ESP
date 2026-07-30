/**
 * @file servo_bsp.h
 * @brief 标准舵机底层：LEDC 50 Hz 脉宽控制。
 */
#pragma once

#include "service/tools/common_def.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

exit_code_t servo_bsp_init(void);
exit_code_t servo_bsp_deinit(void);
bool servo_bsp_is_ready(void);

/** 直接设脉宽 µs（钳位到 pins 中的 min/max）。 */
exit_code_t servo_bsp_set_pulse_us(uint32_t pulse_us);

/** 当前脉宽 µs。 */
uint32_t servo_bsp_get_pulse_us(void);

/**
 * 按角度设舵机。max_angle_deg 一般为 180 或 270；angle 钳位到 [0, max]。
 */
exit_code_t servo_bsp_set_angle(float angle_deg, float max_angle_deg);

/** 由当前脉宽反推角度（使用给定 max_angle）。 */
float servo_bsp_get_angle(float max_angle_deg);

#ifdef __cplusplus
}
#endif
