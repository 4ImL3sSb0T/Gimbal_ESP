/**
 * @file imu_service.h
 * @brief IMU 姿态服务：轮询 IMU963RA + Madgwick AHRS。
 *
 * 依赖 bsp/imu963ra；不依赖 lsm6dsr 直驱。
 */
#pragma once

#include "service/tools/common_def.h"
#include "service/tools/vec_math.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float roll_rad;   /**< 绕 X */
    float pitch_rad;  /**< 绕 Y */
    float yaw_rad;    /**< 绕 Z */
    float gyro_x;     /**< rad/s */
    float gyro_y;
    float gyro_z;
    uint32_t timestamp_ms;
    bool valid;
} imu_attitude_t;

/**
 * 初始化：调用 imu963ra_init()，配置 Madgwick 采样频率。
 * 若硬件未接返回失败码，不崩溃。
 */
exit_code_t imu_service_init(void);

/** 启动姿态任务（默认 200 Hz，core 1） */
exit_code_t imu_service_start(void);

exit_code_t imu_service_deinit(void);

bool imu_service_is_ok(void);

/** 线程安全拷贝最新姿态 */
exit_code_t imu_service_get_attitude(imu_attitude_t *out);

/** 原始加速度 (g) / 角速度 (rad/s)，可选 */
exit_code_t imu_service_get_raw(vec3f *acc, vec3f *gyro);

#ifdef __cplusplus
}
#endif
