/*
 * Axis-0 only FOC bring-up test with step-by-step telemetry.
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

/** Only test axis 0 */
static constexpr motor_axis_t kAxis = MOTOR_AXIS_0;
static constexpr uint32_t kAxisMask = 0x01u;

/** Open-loop electrical velocity [rad/s] */
static constexpr float kOlVelRadS = 2.0f;
/** Closed-loop shaft velocity [rad/s] */
static constexpr float kClVelRadS = 3.0f;
/** Closed-loop angle step [rad] */
static constexpr float kClAngleStepRad = 0.5f;  // ~28.6 deg

static constexpr uint32_t kSensorSampleMs = 2000;
static constexpr uint32_t kJogMs = 3000;
static constexpr uint32_t kLogPeriodMs = 250;
static constexpr uint32_t kSettleMs = 500;

static const char *mode_str(motor_control_mode_t m)
{
    switch (m) {
    case MOTOR_MODE_TORQUE_VOLTAGE: return "torque";
    case MOTOR_MODE_VELOCITY: return "vel";
    case MOTOR_MODE_ANGLE: return "angle";
    case MOTOR_MODE_VELOCITY_OPENLOOP: return "vel_ol";
    case MOTOR_MODE_ANGLE_OPENLOOP: return "angle_ol";
    default: return "disabled";
    }
}

static void print_pin_map(void)
{
    ESP_LOGI(TAG, "======== AXIS0 PIN MAP (motor_pins.hpp) ========");
    ESP_LOGI(TAG, "  PWM A/B/C : GPIO 17 / 18 / 21");
    ESP_LOGI(TAG, "  Enable    : GPIO 16");
    ESP_LOGI(TAG, "  MCPWM     : group 0");
    ESP_LOGI(TAG, "  AS5600    : I2C0  SDA=GPIO8  SCL=GPIO9  addr=0x36");
    ESP_LOGI(TAG, "  Supply    : ~12 V bus (driver Vlim=4.0 V, align=1.5 V)");
    ESP_LOGI(TAG, "  Axis1     : SKIPPED for this test");
    ESP_LOGI(TAG, "===============================================");
}

static bool get_st(motor_axis_status_t *st)
{
    /* FOC task may hold mutex during AS5600 I2C; retry instead of aborting test. */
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

/**
 * Run a motion segment with periodic detailed prints.
 * @return angle delta (end - start) on success; NAN semantics via ok flag
 */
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

    exit_code_t r = motor_service_set_mode(kAxis, mode);
    if (r != EXIT_OK) {
        ESP_LOGE(TAG, "  set_mode fail: %s", error_code_name(r));
        return false;
    }
    r = motor_service_set_target(kAxis, target);
    if (r != EXIT_OK) {
        ESP_LOGE(TAG, "  set_target fail: %s", error_code_name(r));
        return false;
    }
    r = motor_service_enable(kAxis, true);
    if (r != EXIT_OK) {
        ESP_LOGE(TAG, "  enable fail: %s", error_code_name(r));
        return false;
    }
    ESP_LOGI(TAG, "  motor ENABLED");

    if (!get_st(&st)) {
        stop_axis();
        return false;
    }
    const float ang0 = st.angle_rad;
    log_status("t=0", &st, ang0);

    float vel_sum = 0.0f;
    float vel_abs_max = 0.0f;
    uint32_t n = 0;
    const int64_t t_start = esp_timer_get_time();
    const uint32_t steps = (duration_ms + kLogPeriodMs - 1) / kLogPeriodMs;
    uint32_t miss = 0;

    for (uint32_t i = 1; i <= steps; ++i) {
        vTaskDelay(pdMS_TO_TICKS(kLogPeriodMs));
        if (!get_st(&st)) {
            ++miss;
            ESP_LOGW(TAG, "  sample skip (%u) — continue segment", static_cast<unsigned>(miss));
            if (miss >= 4) {
                ESP_LOGE(TAG, "  too many status misses — abort segment");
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

static bool phase_sensor_idle(void)
{
    ESP_LOGW(TAG, "----- PHASE: sensor idle sample (%u ms) -----",
             static_cast<unsigned>(kSensorSampleMs));
    ESP_LOGI(TAG, "  motor disabled; watch AS5600 angle noise / hand-turn");

    motor_axis_status_t st{};
    if (!get_st(&st)) {
        return false;
    }
    const float ang0 = st.angle_rad;
    log_status("t=0", &st, ang0);

    float min_a = ang0;
    float max_a = ang0;
    const uint32_t steps = (kSensorSampleMs + kLogPeriodMs - 1) / kLogPeriodMs;
    for (uint32_t i = 0; i < steps; ++i) {
        vTaskDelay(pdMS_TO_TICKS(kLogPeriodMs));
        if (!get_st(&st)) {
            return false;
        }
        if (st.angle_rad < min_a) {
            min_a = st.angle_rad;
        }
        if (st.angle_rad > max_a) {
            max_a = st.angle_rad;
        }
        char tag[16];
        snprintf(tag, sizeof(tag), "idle%u", static_cast<unsigned>(i + 1));
        log_status(tag, &st, ang0);
    }
    ESP_LOGI(TAG, "  sensor span: min=%.4f max=%.4f range=%.4f rad (%.2f deg)",
             min_a, max_a, max_a - min_a, (max_a - min_a) * 57.2957795f);
    if ((max_a - min_a) < 1e-4f) {
        ESP_LOGW(TAG, "  angle almost static — if you hand-turned shaft, encoder may not update");
    }
    return true;
}

void app_motor_test_run(void)
{
    ESP_LOGW(TAG, "########## MOTOR TEST: AXIS 0 ONLY ##########");
    print_pin_map();

    /* ---- init ---- */
    ESP_LOGW(TAG, "----- PHASE: init axis0 only (mask=0x01) -----");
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

    if (!motor_service_is_ready()) {
        ESP_LOGE(TAG, "service not ready");
        ESP_LOGW(TAG, "########## MOTOR TEST FAIL ##########");
        return;
    }

    motor_axis_status_t st{};
    if (!get_st(&st)) {
        ESP_LOGW(TAG, "########## MOTOR TEST FAIL ##########");
        return;
    }
    ESP_LOGI(TAG, "post-init: foc_ready=%d en=%d ang=%.4f vel=%.4f",
             st.foc_ready ? 1 : 0, st.enabled ? 1 : 0, st.angle_rad, st.velocity_rad_s);
    if (!st.foc_ready) {
        ESP_LOGW(TAG, "foc_ready=0 → closed-loop phases will be SKIPPED; open-loop still runs");
    }

    /* ---- idle encoder ---- */
    if (!phase_sensor_idle()) {
        stop_axis();
        ESP_LOGW(TAG, "########## MOTOR TEST FAIL ##########");
        return;
    }

    float d = 0.0f;

    /* ---- open-loop velocity both directions ---- */
    if (!run_segment("openloop_vel +", MOTOR_MODE_VELOCITY_OPENLOOP, kOlVelRadS, kJogMs, &d)) {
        stop_axis();
        ESP_LOGW(TAG, "########## MOTOR TEST FAIL ##########");
        return;
    }
    if ((d > -0.05f) && (d < 0.05f)) {
        ESP_LOGW(TAG, "  WARN: almost no angle change on +OL — check 12V / EN / PWM / free shaft");
    }

    if (!run_segment("openloop_vel -", MOTOR_MODE_VELOCITY_OPENLOOP, -kOlVelRadS, kJogMs, &d)) {
        stop_axis();
        ESP_LOGW(TAG, "########## MOTOR TEST FAIL ##########");
        return;
    }

    /* ---- closed-loop if FOC ok ---- */
    if (!get_st(&st)) {
        stop_axis();
        ESP_LOGW(TAG, "########## MOTOR TEST FAIL ##########");
        return;
    }

    if (st.foc_ready) {
        if (!run_segment("closedloop_vel +", MOTOR_MODE_VELOCITY, kClVelRadS, kJogMs, &d)) {
            stop_axis();
            ESP_LOGW(TAG, "########## MOTOR TEST FAIL ##########");
            return;
        }
        if (!run_segment("closedloop_vel -", MOTOR_MODE_VELOCITY, -kClVelRadS, kJogMs, &d)) {
            stop_axis();
            ESP_LOGW(TAG, "########## MOTOR TEST FAIL ##########");
            return;
        }

        /* angle step relative to current shaft angle */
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
    } else {
        ESP_LOGW(TAG, "----- SKIP closed-loop (foc_ready=0) -----");
        ESP_LOGW(TAG, "  Check: AS5600 magnet, I2C, motor supply during initFOC");
    }

    stop_axis();
    vTaskDelay(pdMS_TO_TICKS(200));
    if (get_st(&st)) {
        ESP_LOGI(TAG, "final: foc=%d ang=%.4f rad (%.2f deg) vel=%.4f en=%d",
                 st.foc_ready ? 1 : 0, st.angle_rad, st.angle_rad * 57.2957795f,
                 st.velocity_rad_s, st.enabled ? 1 : 0);
    }

    ESP_LOGI(TAG, "Manual CLI (axis0):");
    ESP_LOGI(TAG, "  motor status");
    ESP_LOGI(TAG, "  motor mode 0 vel_ol");
    ESP_LOGI(TAG, "  motor target 0 2");
    ESP_LOGI(TAG, "  motor enable 0 1");
    ESP_LOGI(TAG, "  motor enable 0 0");
    ESP_LOGW(TAG, "########## MOTOR TEST AXIS0 DONE ##########");
}
