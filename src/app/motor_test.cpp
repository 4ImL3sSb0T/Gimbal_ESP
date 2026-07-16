/*
 * Axis-0 closed-loop only FOC test (velocity ±, angle step).
 */

#include "app/motor_test.hpp"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <cstdio>

extern "C" {
#include "service/motor/motor_service.h"
}

static const char *TAG = "MOTOR_TEST";

static constexpr motor_axis_t kAxis = MOTOR_AXIS_0;
static constexpr uint32_t kAxisMask = 0x01u;

/** Closed-loop shaft velocity [rad/s] */
static constexpr float kClVelRadS = 1.5f;
/** Closed-loop angle step [rad] */
static constexpr float kClAngleStepRad = 0.4f;  // ~23 deg

/** Each closed-loop segment (vel+, vel-, angle) runs at least this long */
static constexpr uint32_t kJogMs = 10000;
static constexpr uint32_t kLogPeriodMs = 250;
static constexpr uint32_t kSettleMs = 500;

static const char *mode_str(motor_control_mode_t m)
{
    switch (m) {
    case MOTOR_MODE_VELOCITY: return "vel";
    case MOTOR_MODE_ANGLE: return "angle";
    default: return "?";
    }
}

static void print_pin_map(void)
{
    ESP_LOGI(TAG, "======== AXIS0 CLOSED-LOOP TEST ========");
    ESP_LOGI(TAG, "  PWM A/B/C : GPIO 17 / 18 / 21");
    ESP_LOGI(TAG, "  Enable    : GPIO 16");
    ESP_LOGI(TAG, "  AS5600    : I2C0  SDA=8  SCL=9");
    ESP_LOGI(TAG, "  Items     : CL vel ±%.1f rad/s, angle +%.0f deg",
             static_cast<double>(kClVelRadS),
             static_cast<double>(kClAngleStepRad * 57.2957795f));
    ESP_LOGI(TAG, "  Skipped   : open-loop, sensor idle, axis1");
    ESP_LOGI(TAG, "========================================");
}

static bool get_st(motor_axis_status_t *st)
{
    for (int attempt = 0; attempt < 8; ++attempt) {
        const exit_code_t r = motor_service_get_status(kAxis, st);
        if (r == EXIT_OK) {
            return true;
        }
        if (r != EXIT_TIMEOUT) {
            ESP_LOGW(TAG, "get_status fail: %s", error_code_name(r));
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    ESP_LOGW(TAG, "get_status fail: EXIT_TIMEOUT (after retries)");
    return false;
}

static void log_status(const char *tag, const motor_axis_status_t *st, float ang0)
{
    const float deg = st->angle_rad * 57.2957795f;
    const float rpm = st->velocity_rad_s * 9.5492966f;
    const float d_ang = st->angle_rad - ang0;
    ESP_LOGI(TAG,
             "[%s] en=%d foc=%d | ang=%.4f rad (%.2f deg) d_ang=%.4f | "
             "vel=%.3f rad/s (%.1f rpm) | tgt=%.3f",
             tag,
             st->enabled ? 1 : 0,
             st->foc_ready ? 1 : 0,
             st->angle_rad, deg, d_ang,
             st->velocity_rad_s, rpm,
             st->target);
}

static void stop_axis(void)
{
    (void)motor_service_set_target(kAxis, 0.0f);
    (void)motor_service_enable(kAxis, false);
    (void)motor_service_set_mode(kAxis, MOTOR_MODE_DISABLED);
}

static bool run_segment(const char *name,
                        motor_control_mode_t mode,
                        float target,
                        uint32_t duration_ms,
                        float *out_delta_ang)
{
    motor_axis_status_t st{};
    ESP_LOGW(TAG, "----- PHASE: %s -----", name);
    ESP_LOGI(TAG, "  mode=%s target=%.4f duration=%u ms period=%u ms",
             mode_str(mode), target,
             static_cast<unsigned>(duration_ms),
             static_cast<unsigned>(kLogPeriodMs));

    if (motor_service_set_mode(kAxis, mode) != EXIT_OK) {
        ESP_LOGE(TAG, "  set_mode fail");
        return false;
    }
    if (motor_service_set_target(kAxis, target) != EXIT_OK) {
        ESP_LOGE(TAG, "  set_target fail");
        return false;
    }
    if (motor_service_enable(kAxis, true) != EXIT_OK) {
        ESP_LOGE(TAG, "  enable fail");
        return false;
    }
    ESP_LOGI(TAG, "  motor ENABLED (closed-loop)");

    if (!get_st(&st)) {
        stop_axis();
        return false;
    }
    const float ang0 = st.angle_rad;
    log_status("t=0", &st, ang0);

    float vel_sum = 0.0f;
    float vel_abs_max = 0.0f;
    uint32_t n = 0;
    uint32_t miss = 0;
    const int64_t t_start = esp_timer_get_time();
    const uint32_t steps = (duration_ms + kLogPeriodMs - 1) / kLogPeriodMs;

    for (uint32_t i = 1; i <= steps; ++i) {
        vTaskDelay(pdMS_TO_TICKS(kLogPeriodMs));
        if (!get_st(&st)) {
            ++miss;
            ESP_LOGW(TAG, "  sample skip (%u)", static_cast<unsigned>(miss));
            if (miss >= 4) {
                ESP_LOGE(TAG, "  too many status misses");
                stop_axis();
                return false;
            }
            continue;
        }
        const float t_ms = static_cast<float>(esp_timer_get_time() - t_start) / 1000.0f;
        char tag[24];
        snprintf(tag, sizeof(tag), "t=%.0f", static_cast<double>(t_ms));
        log_status(tag, &st, ang0);
        vel_sum += st.velocity_rad_s;
        const float av = (st.velocity_rad_s >= 0.0f) ? st.velocity_rad_s : -st.velocity_rad_s;
        if (av > vel_abs_max) {
            vel_abs_max = av;
        }
        ++n;
    }

    stop_axis();
    vTaskDelay(pdMS_TO_TICKS(kSettleMs));
    if (!get_st(&st)) {
        return false;
    }
    const float delta = st.angle_rad - ang0;
    if (out_delta_ang) {
        *out_delta_ang = delta;
    }
    const float vel_avg = (n > 0) ? (vel_sum / static_cast<float>(n)) : 0.0f;
    ESP_LOGI(TAG, "  SUMMARY %s: delta_ang=%.4f rad (%.2f deg) | "
             "vel_avg=%.3f rad/s vel_abs_max=%.3f | samples=%u",
             name, delta, delta * 57.2957795f, vel_avg, vel_abs_max,
             static_cast<unsigned>(n));
    log_status("after_stop", &st, ang0);
    return true;
}

void app_motor_test_run(void)
{
    ESP_LOGW(TAG, "########## CLOSED-LOOP TEST: AXIS 0 ##########");
    print_pin_map();

    ESP_LOGW(TAG, "----- PHASE: init axis0 (mask=0x01) -----");
    const int64_t t_init = esp_timer_get_time();
    exit_code_t ret = motor_service_init_axes(kAxisMask);
    const float init_ms = static_cast<float>(esp_timer_get_time() - t_init) / 1000.0f;
    if (ret != EXIT_OK && ret != EXIT_ALREADY_INITIALIZED) {
        ESP_LOGE(TAG, "init_axes failed: %s (%.0f ms)", error_code_name(ret), init_ms);
        ESP_LOGW(TAG, "########## MOTOR TEST FAIL ##########");
        return;
    }
    ESP_LOGI(TAG, "init_axes OK in %.0f ms", init_ms);

    ret = motor_service_start();
    if (ret != EXIT_OK && ret != EXIT_ALREADY_INITIALIZED) {
        ESP_LOGE(TAG, "motor_service_start: %s", error_code_name(ret));
        ESP_LOGW(TAG, "########## MOTOR TEST FAIL ##########");
        return;
    }
    ESP_LOGI(TAG, "FOC task started");

    motor_axis_status_t st{};
    if (!get_st(&st)) {
        ESP_LOGW(TAG, "########## MOTOR TEST FAIL ##########");
        return;
    }
    ESP_LOGI(TAG, "post-init: foc_ready=%d ang=%.4f vel=%.4f",
             st.foc_ready ? 1 : 0, st.angle_rad, st.velocity_rad_s);

    if (!st.foc_ready) {
        ESP_LOGE(TAG, "foc_ready=0 — closed-loop test aborted (need initFOC OK + encoder)");
        ESP_LOGW(TAG, "########## MOTOR TEST FAIL ##########");
        return;
    }

    float d = 0.0f;

    /* 1) closed-loop velocity + */
    if (!run_segment("closedloop_vel +", MOTOR_MODE_VELOCITY, kClVelRadS, kJogMs, &d)) {
        stop_axis();
        ESP_LOGW(TAG, "########## MOTOR TEST FAIL ##########");
        return;
    }
    if ((d > -0.1f) && (d < 0.1f)) {
        ESP_LOGW(TAG, "  WARN: little motion on +vel — check supply / load / PID");
    }

    /* 2) closed-loop velocity - */
    if (!run_segment("closedloop_vel -", MOTOR_MODE_VELOCITY, -kClVelRadS, kJogMs, &d)) {
        stop_axis();
        ESP_LOGW(TAG, "########## MOTOR TEST FAIL ##########");
        return;
    }

    /* 3) closed-loop angle step */
    if (!get_st(&st)) {
        stop_axis();
        ESP_LOGW(TAG, "########## MOTOR TEST FAIL ##########");
        return;
    }
    const float ang_tgt = st.angle_rad + kClAngleStepRad;
    ESP_LOGI(TAG, "angle step: current=%.4f target=%.4f (+%.2f deg)",
             st.angle_rad, ang_tgt, kClAngleStepRad * 57.2957795f);
    if (!run_segment("closedloop_angle +step", MOTOR_MODE_ANGLE, ang_tgt, kJogMs, &d)) {
        stop_axis();
        ESP_LOGW(TAG, "########## MOTOR TEST FAIL ##########");
        return;
    }

    stop_axis();
    vTaskDelay(pdMS_TO_TICKS(200));
    if (get_st(&st)) {
        ESP_LOGI(TAG, "final: foc=%d ang=%.4f rad (%.2f deg) vel=%.4f en=%d",
                 st.foc_ready ? 1 : 0, st.angle_rad, st.angle_rad * 57.2957795f,
                 st.velocity_rad_s, st.enabled ? 1 : 0);
    }

    ESP_LOGI(TAG, "Manual CLI:");
    ESP_LOGI(TAG, "  motor mode 0 vel | motor target 0 1.5 | motor enable 0 1");
    ESP_LOGI(TAG, "  motor mode 0 angle | motor target 0 <rad> | motor enable 0 1");
    ESP_LOGI(TAG, "  motor enable 0 0");
    ESP_LOGW(TAG, "########## CLOSED-LOOP TEST DONE ##########");
}
