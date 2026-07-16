/**
 * @file gimbal_service.c
 * @brief 双轴云台：姿态 PD → 关节角目标 → motor angle 模式。
 */

#include "service/gimbal/gimbal_service.h"
#include "service/gimbal/gimbal_config.h"
#include "service/imu/imu_service.h"
#include "service/motor/motor_service.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <math.h>
#include <string.h>

#define TAG "GIMBAL"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

typedef struct {
    gimbal_mode_t mode;
    float sp_pitch;
    float sp_axis1;
    float joint_pitch;   /* 相对 home 的关节角指令 */
    float joint_axis1;
    float home_pitch;    /* 使能时电机 shaft 角 */
    float home_axis1;
    bool armed;
    bool ready;
} gimbal_state_t;

static gimbal_state_t s;
static SemaphoreHandle_t s_lock;
static TaskHandle_t s_task;
static volatile bool s_run;

static float clampf(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static float wrap_pi(float a)
{
    while (a > M_PI) {
        a -= 2.0f * M_PI;
    }
    while (a < -M_PI) {
        a += 2.0f * M_PI;
    }
    return a;
}

static float att_axis1(const imu_attitude_t *att)
{
#if GIMBAL_AXIS1_USE_YAW
    return att->yaw_rad;
#else
    return att->roll_rad;
#endif
}

static float gyro_axis1(const imu_attitude_t *att)
{
#if GIMBAL_AXIS1_USE_YAW
    return att->gyro_z;
#else
    return att->gyro_x;
#endif
}

static void motors_apply_angle(float joint_pitch, float joint_axis1)
{
    const float t0 = s.home_pitch + joint_pitch;
    const float t1 = s.home_axis1 + joint_axis1;
    motor_service_set_target(GIMBAL_AXIS_PITCH, t0);
    motor_service_set_target(GIMBAL_AXIS_ROLL, t1);
}

static exit_code_t motors_arm(void)
{
    if (!motor_service_is_ready()) {
        return EXIT_NOT_INITIALIZED;
    }

    motor_axis_status_t st0 = {0}, st1 = {0};
    motor_service_get_status(GIMBAL_AXIS_PITCH, &st0);
    motor_service_get_status(GIMBAL_AXIS_ROLL, &st1);

    s.home_pitch = st0.angle_rad;
    s.home_axis1 = st1.angle_rad;
    s.joint_pitch = 0.0f;
    s.joint_axis1 = 0.0f;

    motor_service_set_mode(GIMBAL_AXIS_PITCH, MOTOR_MODE_ANGLE);
    motor_service_set_mode(GIMBAL_AXIS_ROLL, MOTOR_MODE_ANGLE);
    motor_service_enable(GIMBAL_AXIS_PITCH, true);
    motor_service_enable(GIMBAL_AXIS_ROLL, true);
    motors_apply_angle(0.0f, 0.0f);

    s.armed = true;
    ESP_LOGI(TAG, "motors armed home=(%.3f, %.3f)", s.home_pitch, s.home_axis1);
    return EXIT_OK;
}

static void motors_disarm(void)
{
    if (motor_service_is_ready()) {
        motor_service_enable(GIMBAL_AXIS_PITCH, false);
        motor_service_enable(GIMBAL_AXIS_ROLL, false);
        motor_service_set_mode(GIMBAL_AXIS_PITCH, MOTOR_MODE_DISABLED);
        motor_service_set_mode(GIMBAL_AXIS_ROLL, MOTOR_MODE_DISABLED);
    }
    s.armed = false;
}

static void control_step(float dt)
{
    imu_attitude_t att = {0};
    const bool imu_ok = (imu_service_get_attitude(&att) == EXIT_OK) && att.valid;

    if (s.mode == GIMBAL_MODE_OFF) {
        if (s.armed) {
            motors_disarm();
        }
        return;
    }

    if (!s.armed) {
        if (motors_arm() != EXIT_OK) {
            return;
        }
        if (imu_ok && (s.mode == GIMBAL_MODE_LOCK || s.mode == GIMBAL_MODE_FOLLOW)) {
            s.sp_pitch = att.pitch_rad;
            s.sp_axis1 = att_axis1(&att);
        }
    }

    if (s.mode == GIMBAL_MODE_MANUAL) {
        s.joint_pitch = clampf(s.sp_pitch, GIMBAL_PITCH_MIN_RAD, GIMBAL_PITCH_MAX_RAD);
        s.joint_axis1 = clampf(s.sp_axis1, GIMBAL_AXIS1_MIN_RAD, GIMBAL_AXIS1_MAX_RAD);
        motors_apply_angle(s.joint_pitch, s.joint_axis1);
        return;
    }

    /* LOCK / FOLLOW need IMU */
    if (!imu_ok) {
        return;
    }

    if (s.mode == GIMBAL_MODE_FOLLOW) {
        const float a = GIMBAL_FOLLOW_ALPHA;
        s.sp_pitch = s.sp_pitch + a * (att.pitch_rad - s.sp_pitch);
        s.sp_axis1 = s.sp_axis1 + a * (att_axis1(&att) - s.sp_axis1);
    }

    const float err_p = wrap_pi(s.sp_pitch - att.pitch_rad);
    const float err_1 = wrap_pi(s.sp_axis1 - att_axis1(&att));

    /* PD → 关节角速度；相机板 IMU：姿态误差由关节反向补偿 */
    float rate_p = GIMBAL_KP_PITCH * err_p - GIMBAL_KD_PITCH * att.gyro_y;
    float rate_1 = GIMBAL_KP_AXIS1 * err_1 - GIMBAL_KD_AXIS1 * gyro_axis1(&att);

    rate_p = clampf(rate_p, -GIMBAL_JOINT_RATE_MAX, GIMBAL_JOINT_RATE_MAX);
    rate_1 = clampf(rate_1, -GIMBAL_JOINT_RATE_MAX, GIMBAL_JOINT_RATE_MAX);

    s.joint_pitch += GIMBAL_DIR_PITCH * rate_p * dt;
    s.joint_axis1 += GIMBAL_DIR_AXIS1 * rate_1 * dt;

    s.joint_pitch = clampf(s.joint_pitch, GIMBAL_PITCH_MIN_RAD, GIMBAL_PITCH_MAX_RAD);
    s.joint_axis1 = clampf(s.joint_axis1, GIMBAL_AXIS1_MIN_RAD, GIMBAL_AXIS1_MAX_RAD);

    motors_apply_angle(s.joint_pitch, s.joint_axis1);
}

static void gimbal_task(void *arg)
{
    (void)arg;
    const float dt = 1.0f / (float)GIMBAL_LOOP_HZ;
    ESP_LOGI(TAG, "control task %d Hz", GIMBAL_LOOP_HZ);

    TickType_t last = xTaskGetTickCount();
    while (s_run) {
        if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(5)) == pdTRUE) {
            control_step(dt);
            xSemaphoreGive(s_lock);
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(GIMBAL_LOOP_PERIOD_MS));
    }

    s_task = NULL;
    vTaskDelete(NULL);
}

exit_code_t gimbal_service_init(void)
{
    if (s.ready) {
        return EXIT_ALREADY_INITIALIZED;
    }
    if (!motor_service_is_ready()) {
        ESP_LOGW(TAG, "motor service not ready");
        return EXIT_NOT_INITIALIZED;
    }

    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
        if (!s_lock) {
            return EXIT_NO_MEMORY;
        }
    }

    memset(&s, 0, sizeof(s));
    s.mode = GIMBAL_MODE_OFF;
    s.ready = true;

    ESP_LOGI(TAG, "init OK (axis1=%s)", GIMBAL_AXIS1_USE_YAW ? "yaw" : "roll");
    return EXIT_OK;
}

exit_code_t gimbal_service_start(void)
{
    if (!s.ready) {
        return EXIT_NOT_INITIALIZED;
    }
    if (s_task) {
        return EXIT_ALREADY_INITIALIZED;
    }

    s_run = true;
    BaseType_t r = xTaskCreatePinnedToCore(
        gimbal_task, "gimbal", GIMBAL_TASK_STACK, NULL,
        GIMBAL_TASK_PRIO, &s_task, GIMBAL_TASK_CORE);
    if (r != pdPASS) {
        s_run = false;
        s_task = NULL;
        return EXIT_FAIL;
    }
    return EXIT_OK;
}

exit_code_t gimbal_service_deinit(void)
{
    s_run = false;
    for (int i = 0; i < 50 && s_task; ++i) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (s_lock && xSemaphoreTake(s_lock, pdMS_TO_TICKS(100)) == pdTRUE) {
        motors_disarm();
        s.ready = false;
        xSemaphoreGive(s_lock);
    }
    return EXIT_OK;
}

bool gimbal_service_is_ready(void)
{
    return s.ready;
}

exit_code_t gimbal_service_set_mode(gimbal_mode_t mode)
{
    if (!s.ready) {
        return EXIT_NOT_INITIALIZED;
    }

    float sp_p = 0.0f, sp_1 = 0.0f;
    bool have_sp = false;
    if (mode == GIMBAL_MODE_LOCK || mode == GIMBAL_MODE_FOLLOW) {
        if (!imu_service_is_ok()) {
            ESP_LOGW(TAG, "LOCK/FOLLOW need IMU");
            return EXIT_NOT_INITIALIZED;
        }
        /* 先读姿态再拿 s_lock，避免与 get_status 锁序死锁 */
        imu_attitude_t att = {0};
        if (imu_service_get_attitude(&att) == EXIT_OK && att.valid) {
            sp_p = att.pitch_rad;
            sp_1 = att_axis1(&att);
            have_sp = true;
        }
    }

    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) != pdTRUE) {
        return EXIT_TIMEOUT;
    }

    if (mode == GIMBAL_MODE_OFF) {
        motors_disarm();
    } else if (have_sp) {
        s.sp_pitch = sp_p;
        s.sp_axis1 = sp_1;
    }

    s.mode = mode;
    ESP_LOGI(TAG, "mode -> %d", (int)mode);
    xSemaphoreGive(s_lock);
    return EXIT_OK;
}

exit_code_t gimbal_service_set_setpoint(const gimbal_setpoint_t *sp)
{
    if (!s.ready || !sp) {
        return EXIT_INVALID_PARAM;
    }
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) != pdTRUE) {
        return EXIT_TIMEOUT;
    }
    s.sp_pitch = sp->pitch_rad;
    s.sp_axis1 = sp->axis1_rad;
    xSemaphoreGive(s_lock);
    return EXIT_OK;
}

exit_code_t gimbal_service_nudge(float d_pitch_rad, float d_axis1_rad)
{
    if (!s.ready) {
        return EXIT_NOT_INITIALIZED;
    }
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) != pdTRUE) {
        return EXIT_TIMEOUT;
    }
    s.sp_pitch += d_pitch_rad;
    s.sp_axis1 += d_axis1_rad;
    xSemaphoreGive(s_lock);
    return EXIT_OK;
}

exit_code_t gimbal_service_level_here(void)
{
    if (!s.ready) {
        return EXIT_NOT_INITIALIZED;
    }
    imu_attitude_t att = {0};
    if (imu_service_get_attitude(&att) != EXIT_OK || !att.valid) {
        return EXIT_FAIL;
    }
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) != pdTRUE) {
        return EXIT_TIMEOUT;
    }
    s.sp_pitch = att.pitch_rad;
    s.sp_axis1 = att_axis1(&att);
    xSemaphoreGive(s_lock);
    return EXIT_OK;
}

exit_code_t gimbal_service_center(void)
{
    if (!s.ready) {
        return EXIT_NOT_INITIALIZED;
    }
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) != pdTRUE) {
        return EXIT_TIMEOUT;
    }
    s.joint_pitch = 0.0f;
    s.joint_axis1 = 0.0f;
    s.sp_pitch = 0.0f;
    s.sp_axis1 = 0.0f;
    if (s.armed) {
        motors_apply_angle(0.0f, 0.0f);
    }
    xSemaphoreGive(s_lock);
    return EXIT_OK;
}

exit_code_t gimbal_service_get_status(gimbal_status_t *out)
{
    if (!s.ready || !out) {
        return EXIT_INVALID_PARAM;
    }

    imu_attitude_t att = {0};
    const bool imu_ok = (imu_service_get_attitude(&att) == EXIT_OK) && att.valid;

    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) != pdTRUE) {
        return EXIT_TIMEOUT;
    }
    out->mode = s.mode;
    out->running = (s_task != NULL);
    out->motors_armed = s.armed;
    out->imu_ok = imu_ok;
    out->att_pitch_rad = imu_ok ? att.pitch_rad : 0.0f;
    out->att_axis1_rad = imu_ok ? att_axis1(&att) : 0.0f;
    out->joint_pitch_rad = s.joint_pitch;
    out->joint_axis1_rad = s.joint_axis1;
    out->sp_pitch_rad = s.sp_pitch;
    out->sp_axis1_rad = s.sp_axis1;
    xSemaphoreGive(s_lock);
    return EXIT_OK;
}
