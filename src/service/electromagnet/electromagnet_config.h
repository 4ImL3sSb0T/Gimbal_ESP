/**
 * @file electromagnet_config.h
 * @brief 电磁铁产品/行为配置（非引脚）。
 *
 * 引脚与 LEDC 硬件见 bsp/electromagnet/electromagnet_pins.h。
 * 运行时仍可用 shell / GBP 改 hold / demag；本文件为上电默认值。
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/** 吸合占空比 0–100（驱动 DRV PWM） */
#ifndef ELECTROMAGNET_HOLD_DUTY_PCT
#define ELECTROMAGNET_HOLD_DUTY_PCT       100
#endif

/** 松开退磁：反向 PWM 占空比 0–100 */
#ifndef ELECTROMAGNET_DEMAG_DUTY_PCT
#define ELECTROMAGNET_DEMAG_DUTY_PCT      40
#endif

/** 松开退磁持续时间 [ms]；0 则直接关断、不反向 */
#ifndef ELECTROMAGNET_DEMAG_MS
#define ELECTROMAGNET_DEMAG_MS            80
#endif

#ifdef __cplusplus
}
#endif
