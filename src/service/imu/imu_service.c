/**
 * @file imu_service.c
 * @brief 轮询 IMU963RA + Madgwick，输出欧拉角与角速度。
 */

#include "service/imu/imu_service.h"
#include "service/imu/MadgwickAHRS/MadgwickAHRS.h"
#include "bsp/imu963ra/imu963ra.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <math.h>
#include <string.h>

#define TAG "IMU_SVC"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define IMU_TASK_HZ           200
#define IMU_TASK_PERIOD_MS    (1000 / IMU_TASK_HZ)
#define IMU_TASK_STACK        4096
#define IMU_TASK_PRIO         5
#define IMU_TASK_CORE         1

static bool s_ok = false;
static bool s_task_run = false;
static TaskHandle_t s_task = NULL;
static SemaphoreHandle_t s_lock = NULL;

static imu_attitude_t s_att;
static vec3f s_acc;
static vec3f s_gyro;

static float deg2rad(float d)
{
    return d * (M_PI / 180.0f);
}

static void attitude_task(void *arg)
{
    (void)arg;
    MadgwickAHRS_setSampleFreq((float)IMU_TASK_HZ);
    ESP_LOGI(TAG, "attitude task %d Hz", IMU_TASK_HZ);

    TickType_t last = xTaskGetTickCount();
    while (s_task_run) {
        vec3f acc = {0}, gyro = {0};
        if (imu963ra_read_acc(&acc) == EXIT_OK && imu963ra_read_gyro(&gyro) == EXIT_OK) {
            /* Madgwick: gyro rad/s, acc 任意单位（内部归一化） */
            MadgwickAHRSupdateIMU(gyro.x, gyro.y, gyro.z, acc.x, acc.y, acc.z);

            float roll_d = 0, pitch_d = 0, yaw_d = 0;
            MadgwickAHRS_getEuler(&roll_d, &pitch_d, &yaw_d);

            if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(2)) == pdTRUE) {
                s_acc = acc;
                s_gyro = gyro;
                s_att.roll_rad = deg2rad(roll_d);
                s_att.pitch_rad = deg2rad(pitch_d);
                s_att.yaw_rad = deg2rad(yaw_d);
                s_att.gyro_x = gyro.x;
                s_att.gyro_y = gyro.y;
                s_att.gyro_z = gyro.z;
                s_att.timestamp_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
                s_att.valid = true;
                xSemaphoreGive(s_lock);
            }
        }

        vTaskDelayUntil(&last, pdMS_TO_TICKS(IMU_TASK_PERIOD_MS));
    }

    s_task = NULL;
    vTaskDelete(NULL);
}

exit_code_t imu_service_init(void)
{
    if (s_ok) {
        return EXIT_ALREADY_INITIALIZED;
    }

    exit_code_t ret = imu963ra_init();
    if (ret != EXIT_OK) {
        ESP_LOGW(TAG, "imu963ra_init: %s", error_code_name(ret));
        return ret;
    }

    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
        if (!s_lock) {
            return EXIT_NO_MEMORY;
        }
    }

    memset(&s_att, 0, sizeof(s_att));
    memset(&s_acc, 0, sizeof(s_acc));
    memset(&s_gyro, 0, sizeof(s_gyro));
    MadgwickAHRS_setSampleFreq((float)IMU_TASK_HZ);

    s_ok = true;
    ESP_LOGI(TAG, "init OK (poll + Madgwick @ %d Hz)", IMU_TASK_HZ);
    return EXIT_OK;
}

exit_code_t imu_service_start(void)
{
    if (!s_ok) {
        return EXIT_NOT_INITIALIZED;
    }
    if (s_task) {
        return EXIT_ALREADY_INITIALIZED;
    }

    s_task_run = true;
    BaseType_t r = xTaskCreatePinnedToCore(
        attitude_task, "imu_att", IMU_TASK_STACK, NULL,
        IMU_TASK_PRIO, &s_task, IMU_TASK_CORE);
    if (r != pdPASS) {
        s_task_run = false;
        s_task = NULL;
        return EXIT_FAIL;
    }
    return EXIT_OK;
}

exit_code_t imu_service_deinit(void)
{
    s_task_run = false;
    for (int i = 0; i < 50 && s_task; ++i) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    imu963ra_deinit();
    s_ok = false;
    return EXIT_OK;
}

bool imu_service_is_ok(void)
{
    return s_ok;
}

exit_code_t imu_service_get_attitude(imu_attitude_t *out)
{
    if (!out || !s_ok) {
        return EXIT_INVALID_PARAM;
    }
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(20)) != pdTRUE) {
        return EXIT_TIMEOUT;
    }
    *out = s_att;
    xSemaphoreGive(s_lock);
    return EXIT_OK;
}

exit_code_t imu_service_get_raw(vec3f *acc, vec3f *gyro)
{
    if (!s_ok) {
        return EXIT_NOT_INITIALIZED;
    }
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(20)) != pdTRUE) {
        return EXIT_TIMEOUT;
    }
    if (acc) {
        *acc = s_acc;
    }
    if (gyro) {
        *gyro = s_gyro;
    }
    xSemaphoreGive(s_lock);
    return EXIT_OK;
}
