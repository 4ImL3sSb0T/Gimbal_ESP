/**
 * @file electromagnet_pins.h
 * @brief DRV PH/EN 电磁铁板级引脚与 LEDC 通道（硬件层）。
 *
 * 行为默认值见 service/electromagnet/electromagnet_config.h。
 *
 * 已占用勿复用：UART 4/5；IMU 10–14；电机 16–18/21、38–41；编码器 1/2/8/9。
 */
#pragma once

#include "driver/gpio.h"
#include "driver/ledc.h"

#ifdef __cplusplus
extern "C" {
#endif

/** PWM → DRV EN / PWM */
#ifndef ELECTROMAGNET_PWM_GPIO
#define ELECTROMAGNET_PWM_GPIO          GPIO_NUM_42
#endif

/** 方向脚（PH / DIR） */
#ifndef ELECTROMAGNET_DIR_GPIO
#define ELECTROMAGNET_DIR_GPIO          GPIO_NUM_47
#endif

/**
 * 吸合时 DIR 电平：1=高为正向吸合，0=低为正向。
 * 接线反了只改这一项。
 */
#ifndef ELECTROMAGNET_DIR_ATTRACT_LEVEL
#define ELECTROMAGNET_DIR_ATTRACT_LEVEL 1
#endif

#define ELECTROMAGNET_LEDC_MODE         LEDC_LOW_SPEED_MODE
#define ELECTROMAGNET_LEDC_TIMER        LEDC_TIMER_0
#define ELECTROMAGNET_LEDC_CHANNEL      LEDC_CHANNEL_0
#define ELECTROMAGNET_LEDC_DUTY_RES     LEDC_TIMER_10_BIT

/** 线圈 PWM 频率 [Hz]（高频减啸叫） */
#ifndef ELECTROMAGNET_PWM_FREQ_HZ
#define ELECTROMAGNET_PWM_FREQ_HZ       20000
#endif

#ifdef __cplusplus
}
#endif
