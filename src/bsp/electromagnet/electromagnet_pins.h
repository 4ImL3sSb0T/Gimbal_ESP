/**
 * @file electromagnet_pins.h
 * @brief DRV PH/EN 电磁铁板级引脚与 LEDC 默认参数（可改）。
 *
 * 已占用勿复用：UART 4/5；IMU 10–14；电机 16–18/21、38–41；编码器 1/2/8/9。
 */
#pragma once

#include "driver/gpio.h"
#include "driver/ledc.h"

#ifdef __cplusplus
extern "C" {
#endif

/** PWM 到 DRV EN / PWM 脚 */
#ifndef ELECTROMAGNET_PWM_GPIO
#define ELECTROMAGNET_PWM_GPIO          GPIO_NUM_42
#endif

/** 方向脚（PH / DIR） */
#ifndef ELECTROMAGNET_DIR_GPIO
#define ELECTROMAGNET_DIR_GPIO          GPIO_NUM_47
#endif

/**
 * 吸合时 DIR 电平：1=高电平为正向吸合，0=低电平为正向。
 * 若吸合方向反了，改此宏即可。
 */
#ifndef ELECTROMAGNET_DIR_ATTRACT_LEVEL
#define ELECTROMAGNET_DIR_ATTRACT_LEVEL 1
#endif

#define ELECTROMAGNET_LEDC_MODE         LEDC_LOW_SPEED_MODE
#define ELECTROMAGNET_LEDC_TIMER        LEDC_TIMER_0
#define ELECTROMAGNET_LEDC_CHANNEL      LEDC_CHANNEL_0
#define ELECTROMAGNET_LEDC_DUTY_RES     LEDC_TIMER_10_BIT
/** 静音/线圈常用高频 PWM */
#define ELECTROMAGNET_PWM_FREQ_HZ       20000

/** 吸合默认占空比 0–100 */
#define ELECTROMAGNET_DEFAULT_HOLD_DUTY_PCT   100
/** 退磁默认占空比 0–100（评审：40%） */
#define ELECTROMAGNET_DEFAULT_DEMAG_DUTY_PCT  40
/** 退磁持续时间 ms */
#define ELECTROMAGNET_DEFAULT_DEMAG_MS        80

#ifdef __cplusplus
}
#endif
