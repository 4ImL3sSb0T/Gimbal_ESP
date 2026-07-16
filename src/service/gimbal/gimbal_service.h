/**
 * @file gimbal_service.h
 * @brief 双轴云台稳定控制（依赖 imu_service + motor_service）。
 */
#pragma once

#include "service/tools/common_def.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    GIMBAL_MODE_OFF = 0,   /**< 电机关闭 / 不控 */
    GIMBAL_MODE_MANUAL,    /**< 关节角直接跟用户指令（不做姿态稳定） */
    GIMBAL_MODE_LOCK,      /**< 锁定 setpoint，抵抗扰动 */
    GIMBAL_MODE_FOLLOW,    /**< 慢跟底座姿态，同时抑制高频晃动 */
} gimbal_mode_t;

typedef struct {
    float pitch_rad;  /**< 俯仰指令或姿态设定 [rad] */
    float axis1_rad;  /**< roll 或 yaw，取决于 gimbal_config */
} gimbal_setpoint_t;

typedef struct {
    gimbal_mode_t mode;
    bool running;
    bool motors_armed;
    bool imu_ok;
    float att_pitch_rad;
    float att_axis1_rad;
    float joint_pitch_rad;
    float joint_axis1_rad;
    float sp_pitch_rad;
    float sp_axis1_rad;
} gimbal_status_t;

/**
 * 初始化（不启动任务）。需 motor 已 ready；IMU 可选（无 IMU 仅 MANUAL）。
 */
exit_code_t gimbal_service_init(void);

/** 启动 100 Hz 控制任务 */
exit_code_t gimbal_service_start(void);

exit_code_t gimbal_service_deinit(void);

bool gimbal_service_is_ready(void);

exit_code_t gimbal_service_set_mode(gimbal_mode_t mode);

/** 设置姿态/关节目标（单位 rad，含义随 mode） */
exit_code_t gimbal_service_set_setpoint(const gimbal_setpoint_t *sp);

/** 相对微调 setpoint */
exit_code_t gimbal_service_nudge(float d_pitch_rad, float d_axis1_rad);

/** 以当前姿态为 LOCK/FOLLOW 的零点 setpoint */
exit_code_t gimbal_service_level_here(void);

/** 关节回中（相对使能时记录的 home） */
exit_code_t gimbal_service_center(void);

exit_code_t gimbal_service_get_status(gimbal_status_t *out);

#ifdef __cplusplus
}
#endif
