/**
 * @file servo_pins.h
 * @brief 标准舵机板级信号脚与 LEDC 通道（硬件层）。
 *
 * 行程/脉宽/上电角见 service/servo/servo_config.h。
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
/** 50 Hz 下 14-bit 约 0.8 µs/LSB */
#define SERVO_LEDC_DUTY_RES         LEDC_TIMER_14_BIT
#define SERVO_PWM_FREQ_HZ           50

#ifdef __cplusplus
}
#endif
