/**
 * @file servo_bsp.c
 * @brief 舵机 LEDC 50 Hz 驱动。
 */

#include "bsp/servo/servo_bsp.h"
#include "bsp/servo/servo_pins.h"
#include "service/servo/servo_config.h"

#include "driver/ledc.h"
#include "esp_err.h"
#include "esp_log.h"

#include <math.h>
#include <stdbool.h>

#define TAG "SERVO_BSP"

#define SERVO_PERIOD_US  (1000000u / SERVO_PWM_FREQ_HZ)

static bool s_ready = false;
static uint32_t s_max_duty = 0;
static uint32_t s_pulse_us = 0;

static uint32_t us_to_duty(uint32_t pulse_us)
{
    if (pulse_us > SERVO_PERIOD_US) {
        pulse_us = SERVO_PERIOD_US;
    }
    return (s_max_duty * pulse_us) / SERVO_PERIOD_US;
}

static uint32_t clamp_pulse(uint32_t pulse_us)
{
    if (pulse_us < SERVO_PULSE_MIN_US) {
        return SERVO_PULSE_MIN_US;
    }
    if (pulse_us > SERVO_PULSE_MAX_US) {
        return SERVO_PULSE_MAX_US;
    }
    return pulse_us;
}

static exit_code_t apply_pulse(uint32_t pulse_us)
{
    pulse_us = clamp_pulse(pulse_us);
    const uint32_t duty = us_to_duty(pulse_us);
    esp_err_t err = ledc_set_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL, duty);
    if (err != ESP_OK) {
        return EXIT_HW_FAILURE;
    }
    err = ledc_update_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL);
    if (err != ESP_OK) {
        return EXIT_HW_FAILURE;
    }
    s_pulse_us = pulse_us;
    return EXIT_OK;
}

exit_code_t servo_bsp_init(void)
{
    if (s_ready) {
        return EXIT_ALREADY_INITIALIZED;
    }

    s_max_duty = (1u << SERVO_LEDC_DUTY_RES) - 1u;

    ledc_timer_config_t tcfg = {
        .speed_mode = SERVO_LEDC_MODE,
        .duty_resolution = SERVO_LEDC_DUTY_RES,
        .timer_num = SERVO_LEDC_TIMER,
        .freq_hz = SERVO_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    if (ledc_timer_config(&tcfg) != ESP_OK) {
        ESP_LOGE(TAG, "ledc_timer_config failed");
        return EXIT_HW_FAILURE;
    }

    ledc_channel_config_t ccfg = {
        .gpio_num = SERVO_SIG_GPIO,
        .speed_mode = SERVO_LEDC_MODE,
        .channel = SERVO_LEDC_CHANNEL,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = SERVO_LEDC_TIMER,
        .duty = 0,
        .hpoint = 0,
    };
    if (ledc_channel_config(&ccfg) != ESP_OK) {
        ESP_LOGE(TAG, "ledc_channel_config failed");
        return EXIT_HW_FAILURE;
    }

    s_ready = true;

    /* 中间脉宽占位，正式角度由 servo_service 按 config 设置 */
    const uint32_t mid_us =
        SERVO_PULSE_MIN_US + (SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US) / 2u;
    exit_code_t r = apply_pulse(mid_us);
    if (r != EXIT_OK) {
        s_ready = false;
        return r;
    }

    ESP_LOGI(TAG, "init OK SIG=GPIO%d 50Hz pulse=[%u,%u] us",
             (int)SERVO_SIG_GPIO,
             (unsigned)SERVO_PULSE_MIN_US, (unsigned)SERVO_PULSE_MAX_US);
    return EXIT_OK;
}

exit_code_t servo_bsp_deinit(void)
{
    if (!s_ready) {
        return EXIT_OK;
    }
    ledc_stop(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL, 0);
    s_ready = false;
    s_pulse_us = 0;
    return EXIT_OK;
}

bool servo_bsp_is_ready(void)
{
    return s_ready;
}

exit_code_t servo_bsp_set_pulse_us(uint32_t pulse_us)
{
    if (!s_ready) {
        return EXIT_NOT_INITIALIZED;
    }
    return apply_pulse(pulse_us);
}

uint32_t servo_bsp_get_pulse_us(void)
{
    return s_pulse_us;
}

exit_code_t servo_bsp_set_angle(float angle_deg, float max_angle_deg)
{
    if (!s_ready) {
        return EXIT_NOT_INITIALIZED;
    }
    if (!(max_angle_deg > 0.0f) || !isfinite(angle_deg) || !isfinite(max_angle_deg)) {
        return EXIT_INVALID_PARAM;
    }
    if (angle_deg < 0.0f) {
        angle_deg = 0.0f;
    }
    if (angle_deg > max_angle_deg) {
        angle_deg = max_angle_deg;
    }

    const float span = (float)(SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US);
    const uint32_t pulse = SERVO_PULSE_MIN_US +
                           (uint32_t)lroundf((angle_deg / max_angle_deg) * span);
    return apply_pulse(pulse);
}

float servo_bsp_get_angle(float max_angle_deg)
{
    if (!s_ready || !(max_angle_deg > 0.0f)) {
        return 0.0f;
    }
    const float span = (float)(SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US);
    if (span <= 0.0f) {
        return 0.0f;
    }
    const float t = ((float)s_pulse_us - (float)SERVO_PULSE_MIN_US) / span;
    float ang = t * max_angle_deg;
    if (ang < 0.0f) {
        ang = 0.0f;
    }
    if (ang > max_angle_deg) {
        ang = max_angle_deg;
    }
    return ang;
}
