/**
 * @file electromagnet_service.c
 * @brief 电磁铁业务：grab / release + esp_timer 退磁。
 */

#include "service/electromagnet/electromagnet_service.h"
#include "bsp/electromagnet/electromagnet_bsp.h"
#include "bsp/electromagnet/electromagnet_pins.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <string.h>

#define TAG "MAGNET_SVC"

static bool s_ready = false;
static magnet_state_t s_state = MAGNET_STATE_IDLE;
static uint8_t s_hold_duty = ELECTROMAGNET_DEFAULT_HOLD_DUTY_PCT;
static uint8_t s_demag_duty = ELECTROMAGNET_DEFAULT_DEMAG_DUTY_PCT;
static uint32_t s_demag_ms = ELECTROMAGNET_DEFAULT_DEMAG_MS;
static esp_timer_handle_t s_demag_timer = NULL;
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

static void cancel_demag_timer_unlocked(void)
{
    if (s_demag_timer) {
        esp_timer_stop(s_demag_timer);
    }
}

static void demag_timer_cb(void *arg)
{
    (void)arg;
    lock();
    if (s_state == MAGNET_STATE_DEMAG) {
        (void)electromagnet_bsp_off();
        s_state = MAGNET_STATE_IDLE;
        ESP_LOGI(TAG, "demag done -> IDLE");
    }
    unlock();
}

exit_code_t electromagnet_service_init(void)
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

    exit_code_t ret = electromagnet_bsp_init();
    if (ret != EXIT_OK && ret != EXIT_ALREADY_INITIALIZED) {
        ESP_LOGW(TAG, "bsp_init: %s", error_code_name(ret));
        return ret;
    }

    if (!s_demag_timer) {
        const esp_timer_create_args_t args = {
            .callback = &demag_timer_cb,
            .arg = NULL,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "mag_demag",
            .skip_unhandled_events = true,
        };
        if (esp_timer_create(&args, &s_demag_timer) != ESP_OK) {
            electromagnet_bsp_deinit();
            return EXIT_NO_MEMORY;
        }
    }

    s_hold_duty = ELECTROMAGNET_DEFAULT_HOLD_DUTY_PCT;
    s_demag_duty = ELECTROMAGNET_DEFAULT_DEMAG_DUTY_PCT;
    s_demag_ms = ELECTROMAGNET_DEFAULT_DEMAG_MS;
    s_state = MAGNET_STATE_IDLE;
    s_ready = true;
    ESP_LOGI(TAG, "init OK hold=%u%% demag=%ums@%u%%",
             (unsigned)s_hold_duty, (unsigned)s_demag_ms, (unsigned)s_demag_duty);
    return EXIT_OK;
}

exit_code_t electromagnet_service_deinit(void)
{
    if (!s_ready) {
        return EXIT_OK;
    }
    lock();
    cancel_demag_timer_unlocked();
    (void)electromagnet_bsp_off();
    s_state = MAGNET_STATE_IDLE;
    s_ready = false;
    unlock();

    if (s_demag_timer) {
        esp_timer_delete(s_demag_timer);
        s_demag_timer = NULL;
    }
    electromagnet_bsp_deinit();
    return EXIT_OK;
}

bool electromagnet_service_is_ready(void)
{
    return s_ready;
}

exit_code_t electromagnet_service_grab(void)
{
    if (!s_ready) {
        return EXIT_NOT_INITIALIZED;
    }
    lock();
    cancel_demag_timer_unlocked();
    exit_code_t r = electromagnet_bsp_set_output(true, s_hold_duty);
    if (r == EXIT_OK) {
        s_state = MAGNET_STATE_HOLDING;
    }
    unlock();
    return r;
}

exit_code_t electromagnet_service_release(void)
{
    if (!s_ready) {
        return EXIT_NOT_INITIALIZED;
    }
    lock();
    cancel_demag_timer_unlocked();

    if (s_demag_ms == 0 || s_demag_duty == 0) {
        (void)electromagnet_bsp_off();
        s_state = MAGNET_STATE_IDLE;
        unlock();
        return EXIT_OK;
    }

    exit_code_t r = electromagnet_bsp_set_output(false, s_demag_duty);
    if (r != EXIT_OK) {
        unlock();
        return r;
    }
    s_state = MAGNET_STATE_DEMAG;

    const int64_t us = (int64_t)s_demag_ms * 1000;
    if (esp_timer_start_once(s_demag_timer, us) != ESP_OK) {
        (void)electromagnet_bsp_off();
        s_state = MAGNET_STATE_IDLE;
        unlock();
        return EXIT_FAIL;
    }
    unlock();
    return EXIT_OK;
}

magnet_state_t electromagnet_service_get_state(void)
{
    magnet_state_t st = MAGNET_STATE_IDLE;
    if (!s_ready) {
        return st;
    }
    lock();
    st = s_state;
    unlock();
    return st;
}

exit_code_t electromagnet_service_set_hold_duty(uint8_t duty_pct)
{
    if (duty_pct > 100) {
        return EXIT_INVALID_PARAM;
    }
    if (!s_ready) {
        return EXIT_NOT_INITIALIZED;
    }
    lock();
    s_hold_duty = duty_pct;
    if (s_state == MAGNET_STATE_HOLDING) {
        (void)electromagnet_bsp_set_duty_percent(s_hold_duty);
    }
    unlock();
    return EXIT_OK;
}

uint8_t electromagnet_service_get_hold_duty(void)
{
    return s_hold_duty;
}

exit_code_t electromagnet_service_set_demag_params(uint32_t demag_ms, uint8_t duty_pct)
{
    if (duty_pct > 100) {
        return EXIT_INVALID_PARAM;
    }
    if (!s_ready) {
        return EXIT_NOT_INITIALIZED;
    }
    lock();
    s_demag_ms = demag_ms;
    s_demag_duty = duty_pct;
    unlock();
    return EXIT_OK;
}

void electromagnet_service_get_demag_params(uint32_t *demag_ms, uint8_t *duty_pct)
{
    if (demag_ms) {
        *demag_ms = s_demag_ms;
    }
    if (duty_pct) {
        *duty_pct = s_demag_duty;
    }
}
