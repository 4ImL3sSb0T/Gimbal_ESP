/**
 * @file gimbal_config.h
 * @brief 双轴云台产品配置：轴映射、行程、增益。
 *
 * 约定（可按机械改符号）：
 *   - 轴 0 = Pitch（俯仰）
 *   - 轴 1 = Roll（横滚）；若你的第二轴是偏航，把 GIMBAL_AXIS1_USE_YAW 设为 1
 *   - IMU 装在相机板：LOCK 时把相机姿态稳住到 setpoint
 */
#pragma once

#include "service/motor/motor_service.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 控制周期 */
#define GIMBAL_LOOP_HZ            100
#define GIMBAL_LOOP_PERIOD_MS     (1000 / GIMBAL_LOOP_HZ)
#define GIMBAL_TASK_STACK         6144
#define GIMBAL_TASK_PRIO          4
#define GIMBAL_TASK_CORE          1

/** 电机轴映射 */
#define GIMBAL_AXIS_PITCH         MOTOR_AXIS_0
#define GIMBAL_AXIS_ROLL          MOTOR_AXIS_1

/**
 * 1: 第二轴用 yaw 做稳定（云台 pan）；0: 用 roll
 * 多数二轴跟拍云台为 pitch+yaw，默认 1。
 */
#define GIMBAL_AXIS1_USE_YAW      1

/**
 * IMU 轴 → 电机方向。+1 / -1，装反时改符号。
 * motor_joint += dir * attitude_correction
 */
#define GIMBAL_DIR_PITCH          (-1.0f)
#define GIMBAL_DIR_AXIS1          (-1.0f)

/** 关节行程限位 [rad]（相对使能时的机械零点） */
#define GIMBAL_PITCH_MIN_RAD      (-1.2f)   /* ~±70° */
#define GIMBAL_PITCH_MAX_RAD      ( 1.2f)
#define GIMBAL_AXIS1_MIN_RAD      (-2.5f)   /* yaw 可更大 */
#define GIMBAL_AXIS1_MAX_RAD      ( 2.5f)

/**
 * 姿态环 PD（输出为关节角速度 rad/s，再积分成角度目标）
 * 先偏软，装机后再调大。
 */
#define GIMBAL_KP_PITCH           6.0f
#define GIMBAL_KD_PITCH           0.15f
#define GIMBAL_KP_AXIS1           5.0f
#define GIMBAL_KD_AXIS1           0.12f

/** FOLLOW：setpoint 跟踪当前姿态的一阶系数 (0..1)，越大跟得越快 */
#define GIMBAL_FOLLOW_ALPHA       0.02f

/** 关节角速度限幅 [rad/s] */
#define GIMBAL_JOINT_RATE_MAX     8.0f

#ifdef __cplusplus
}
#endif
