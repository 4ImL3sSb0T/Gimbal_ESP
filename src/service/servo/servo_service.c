/**
 * @file servo_service.c
 * @brief 舵机业务封装（角度 / 脉宽 / 行程）。
 */

#include "service/servo/servo_service.h"
#include "service/servo/servo_config.h"
#include "bsp/servo/servo_bsp.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <math.h>

#define TAG "SERVO_SVC"

static bool s_ready = false;
static float s_max_angle = SERVO_MAX_ANGLE_DEG;
static float s_angle = SERVO_BOOT_ANGLE_DEG;
static SemaphoreHandle_t s_lock = NULL;

static void lock(void)
{
    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
    }
}

static void unlock(void)
{
    if (s_lock) {
        xSemaphoreGive(s_lock);
    }
}

static bool is_allowed_max(float max_deg)
{
    return (fabsf(max_deg - 180.0f) < 0.5f) || (fabsf(max_deg - 270.0f) < 0.5f);
}

exit_code_t servo_service_init(void)
{
    if (s_ready) {
        return EXIT_ALREADY_INITIALIZED;
    }

    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
        if (!s_lock) {
            return EXIT_NO_MEMORY;
        }
    }

    exit_code_t ret = servo_bsp_init();
    if (ret != EXIT_OK && ret != EXIT_ALREADY_INITIALIZED) {
        ESP_LOGW(TAG, "bsp_init: %s", error_code_name(ret));
        return ret;
    }

    s_max_angle = SERVO_MAX_ANGLE_DEG;
    if (!(s_max_angle > 0.0f)) {
        s_max_angle = 180.0f;
    }
    s_angle = SERVO_BOOT_ANGLE_DEG;
    if (s_angle < 0.0f) {
        s_angle = 0.0f;
    }
    if (s_angle > s_max_angle) {
        s_angle = s_max_angle;
    }
    /* Align hardware to configured boot angle */
    (void)servo_bsp_set_angle(s_angle, s_max_angle);
    s_ready = true;
    ESP_LOGI(TAG, "init OK max=%.0f deg angle=%.1f", (double)s_max_angle, (double)s_angle);
    return EXIT_OK;
}

exit_code_t servo_service_deinit(void)
{
    if (!s_ready) {
        return EXIT_OK;
    }
    lock();
    s_ready = false;
    unlock();
    servo_bsp_deinit();
    return EXIT_OK;
}

bool servo_service_is_ready(void)
{
    return s_ready;
}

exit_code_t servo_service_set_angle(float angle_deg)
{
    if (!s_ready) {
        return EXIT_NOT_INITIALIZED;
    }
    if (!isfinite(angle_deg)) {
        return EXIT_INVALID_PARAM;
    }
    lock();
    exit_code_t r = servo_bsp_set_angle(angle_deg, s_max_angle);
    if (r == EXIT_OK) {
        s_angle = servo_bsp_get_angle(s_max_angle);
    }
    unlock();
    return r;
}

float servo_service_get_angle(void)
{
    float a = 0.0f;
    if (!s_ready) {
        return a;
    }
    lock();
    a = s_angle;
    unlock();
    return a;
}

exit_code_t servo_service_set_max_angle(float max_angle_deg)
{
    if (!s_ready) {
        return EXIT_NOT_INITIALIZED;
    }
    if (!is_allowed_max(max_angle_deg)) {
        return EXIT_INVALID_PARAM;
    }
    lock();
    /* 保持相对位置：旧角度 / 旧 max → 新 max */
    const float ratio = (s_max_angle > 0.0f) ? (s_angle / s_max_angle) : 0.0f;
    s_max_angle = (fabsf(max_angle_deg - 270.0f) < 0.5f) ? 270.0f : 180.0f;
    const float new_angle = ratio * s_max_angle;
    exit_code_t r = servo_bsp_set_angle(new_angle, s_max_angle);
    if (r == EXIT_OK) {
        s_angle = servo_bsp_get_angle(s_max_angle);
    }
    unlock();
    return r;
}

float servo_service_get_max_angle(void)
{
    return s_max_angle;
}

exit_code_t servo_service_set_pulse_us(uint32_t pulse_us)
{
    if (!s_ready) {
        return EXIT_NOT_INITIALIZED;
    }
    lock();
    exit_code_t r = servo_bsp_set_pulse_us(pulse_us);
    if (r == EXIT_OK) {
        s_angle = servo_bsp_get_angle(s_max_angle);
    }
    unlock();
    return r;
}

uint32_t servo_service_get_pulse_us(void)
{
    return servo_bsp_get_pulse_us();
}
