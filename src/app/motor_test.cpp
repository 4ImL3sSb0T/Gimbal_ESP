/*
 * Standalone dual-motor FOC smoke test (app layer).
 * Safe defaults: short jogs, low open-loop speed / low closed-loop velocity.
 */

#include "app/motor_test.hpp"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

extern "C" {
#include "service/motor/motor_service.h"
}

static const char *TAG = "MOTOR_TEST";

/** Open-loop electrical velocity [rad/s] — keep low on first power-up */
static constexpr float kOlVelRadS = 2.0f;
/** Closed-loop shaft velocity [rad/s] when foc_ready */
static constexpr float kClVelRadS = 3.0f;
/** Each jog duration */
static constexpr uint32_t kJogMs = 2500;
/** Status print period during jog */
static constexpr uint32_t kLogPeriodMs = 500;

static void log_axis(motor_axis_t axis)
{
    motor_axis_status_t st{};
    if (motor_service_get_status(axis, &st) != EXIT_OK) {
        ESP_LOGW(TAG, "axis%d: status read fail", static_cast<int>(axis));
        return;
    }
    ESP_LOGI(TAG,
             "axis%d: en=%d foc=%d ang=%.3f rad (%.1f deg) vel=%.3f rad/s tgt=%.3f",
             static_cast<int>(axis),
             st.enabled ? 1 : 0,
             st.foc_ready ? 1 : 0,
             st.angle_rad,
             st.angle_rad * 57.2957795f,
             st.velocity_rad_s,
             st.target);
}

static void log_both(void)
{
    log_axis(MOTOR_AXIS_0);
    log_axis(MOTOR_AXIS_1);
}

static bool axis_foc_ready(motor_axis_t axis)
{
    motor_axis_status_t st{};
    if (motor_service_get_status(axis, &st) != EXIT_OK) {
        return false;
    }
    return st.foc_ready;
}

static void stop_axis(motor_axis_t axis)
{
    (void)motor_service_set_target(axis, 0.0f);
    (void)motor_service_enable(axis, false);
    (void)motor_service_set_mode(axis, MOTOR_MODE_DISABLED);
}

static void stop_all(void)
{
    stop_axis(MOTOR_AXIS_0);
    stop_axis(MOTOR_AXIS_1);
}

/**
 * Enable axis, apply mode/target, log for duration, then stop that axis.
 * @return false if a service call fails
 */
static bool jog_axis(motor_axis_t axis,
                     motor_control_mode_t mode,
                     float target,
                     uint32_t duration_ms,
                     const char *label)
{
    const int ai = static_cast<int>(axis);
    ESP_LOGI(TAG, "--- axis%d %s: mode=%d target=%.3f for %u ms ---",
             ai, label, static_cast<int>(mode), target,
             static_cast<unsigned>(duration_ms));

    if (motor_service_set_mode(axis, mode) != EXIT_OK) {
        ESP_LOGE(TAG, "axis%d: set_mode failed", ai);
        return false;
    }
    if (motor_service_set_target(axis, target) != EXIT_OK) {
        ESP_LOGE(TAG, "axis%d: set_target failed", ai);
        return false;
    }
    if (motor_service_enable(axis, true) != EXIT_OK) {
        ESP_LOGE(TAG, "axis%d: enable failed", ai);
        return false;
    }

    const uint32_t steps = (duration_ms + kLogPeriodMs - 1) / kLogPeriodMs;
    for (uint32_t i = 0; i < steps; ++i) {
        vTaskDelay(pdMS_TO_TICKS(kLogPeriodMs));
        log_axis(axis);
    }

    stop_axis(axis);
    vTaskDelay(pdMS_TO_TICKS(300));
    log_axis(axis);
    return true;
}

void app_motor_test_run(void)
{
    ESP_LOGW(TAG, "========== MOTOR TEST START ==========");
    ESP_LOGW(TAG, "Hold mechanics clear; supply ~12 V; EN/PWM/I2C per motor_pins.hpp");

    exit_code_t ret = motor_service_init();
    if (ret != EXIT_OK && ret != EXIT_ALREADY_INITIALIZED) {
        ESP_LOGE(TAG, "motor_service_init: %s — abort test", error_code_name(ret));
        ESP_LOGW(TAG, "========== MOTOR TEST FAIL ==========");
        return;
    }

    ret = motor_service_start();
    if (ret != EXIT_OK && ret != EXIT_ALREADY_INITIALIZED) {
        ESP_LOGE(TAG, "motor_service_start: %s — abort test", error_code_name(ret));
        ESP_LOGW(TAG, "========== MOTOR TEST FAIL ==========");
        return;
    }

    if (!motor_service_is_ready()) {
        ESP_LOGE(TAG, "motor service not ready");
        ESP_LOGW(TAG, "========== MOTOR TEST FAIL ==========");
        return;
    }

    ESP_LOGI(TAG, "post-init status:");
    log_both();

    /* 1) Open-loop velocity — works even if initFOC failed (no encoder lock). */
    for (int a = 0; a < 2; ++a) {
        const motor_axis_t axis = (a == 0) ? MOTOR_AXIS_0 : MOTOR_AXIS_1;
        if (!jog_axis(axis, MOTOR_MODE_VELOCITY_OPENLOOP, kOlVelRadS, kJogMs, "openloop_vel+")) {
            stop_all();
            ESP_LOGW(TAG, "========== MOTOR TEST FAIL ==========");
            return;
        }
        if (!jog_axis(axis, MOTOR_MODE_VELOCITY_OPENLOOP, -kOlVelRadS, kJogMs, "openloop_vel-")) {
            stop_all();
            ESP_LOGW(TAG, "========== MOTOR TEST FAIL ==========");
            return;
        }
    }

    /* 2) Closed-loop velocity only when encoder FOC alignment succeeded. */
    for (int a = 0; a < 2; ++a) {
        const motor_axis_t axis = (a == 0) ? MOTOR_AXIS_0 : MOTOR_AXIS_1;
        if (!axis_foc_ready(axis)) {
            ESP_LOGW(TAG, "axis%d: foc not ready — skip closed-loop velocity", a);
            continue;
        }
        if (!jog_axis(axis, MOTOR_MODE_VELOCITY, kClVelRadS, kJogMs, "closedloop_vel+")) {
            stop_all();
            ESP_LOGW(TAG, "========== MOTOR TEST FAIL ==========");
            return;
        }
        if (!jog_axis(axis, MOTOR_MODE_VELOCITY, -kClVelRadS, kJogMs, "closedloop_vel-")) {
            stop_all();
            ESP_LOGW(TAG, "========== MOTOR TEST FAIL ==========");
            return;
        }
    }

    stop_all();
    ESP_LOGI(TAG, "final status (motors disabled):");
    log_both();

    ESP_LOGI(TAG, "Manual CLI after test:");
    ESP_LOGI(TAG, "  motor status");
    ESP_LOGI(TAG, "  motor mode 0 vel_ol | motor target 0 2 | motor enable 0 1");
    ESP_LOGI(TAG, "  motor enable 0 0");
    ESP_LOGW(TAG, "========== MOTOR TEST DONE ==========");
}
