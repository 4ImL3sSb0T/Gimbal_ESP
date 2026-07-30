/**
 * @file servo_config.h
 * @brief 舵机产品/行为配置（非引脚）。
 *
 * 引脚与 LEDC 硬件见 bsp/servo/servo_pins.h。
 * 行程可运行时 `servo max 180|270` 或 GBP 0x52 修改；本文件为上电默认。
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/**
 * 角度行程上限 [deg]：仅允许 180 或 270（与 service 校验一致）。
 */
#ifndef SERVO_MAX_ANGLE_DEG
#define SERVO_MAX_ANGLE_DEG           180.0f
#endif

/**
 * 上电默认角度 [deg]，钳位到 [0, SERVO_MAX_ANGLE_DEG]。
 * 建议取中间角，避免上电猛甩。
 */
#ifndef SERVO_BOOT_ANGLE_DEG
#define SERVO_BOOT_ANGLE_DEG          90.0f
#endif

/**
 * 脉宽映射 [µs] ↔ 0..max_angle（按舵机手册改）。
 * 常见 SG90：500–2500；部分 270° 舵机可能是 500–2500 或 500–3000。
 */
#ifndef SERVO_PULSE_MIN_US
#define SERVO_PULSE_MIN_US            500u
#endif

#ifndef SERVO_PULSE_MAX_US
#define SERVO_PULSE_MAX_US            2500u
#endif

#ifdef __cplusplus
}
#endif
