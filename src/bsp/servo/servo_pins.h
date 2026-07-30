/**
 * @file servo_pins.h
 * @brief 标准舵机板级引脚与 LEDC 默认参数（可改）。
 *
 * 50 Hz，脉宽 500–2500 µs 映射 0–max_angle（180 或 270）。
 */
#pragma once

#include "driver/gpio.h"
#include "driver/ledc.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef SERVO_SIG_GPIO
#define SERVO_SIG_GPIO              GPIO_NUM_48
#endif

#define SERVO_LEDC_MODE             LEDC_LOW_SPEED_MODE
#define SERVO_LEDC_TIMER            LEDC_TIMER_1
#define SERVO_LEDC_CHANNEL          LEDC_CHANNEL_1
/** 50 Hz 下 14-bit 约 0.8 µs/LSB，足够舵机控制 */
#define SERVO_LEDC_DUTY_RES         LEDC_TIMER_14_BIT
#define SERVO_PWM_FREQ_HZ           50

/** 脉宽范围 µs（常见 SG90/标准舵机） */
#define SERVO_PULSE_MIN_US          500
#define SERVO_PULSE_MAX_US          2500

/** 行程：180 或 270 */
#define SERVO_DEFAULT_MAX_ANGLE_DEG 180.0f
/** 上电默认角度（避免猛甩；中间角） */
#define SERVO_DEFAULT_ANGLE_DEG     90.0f

#ifdef __cplusplus
}
#endif
