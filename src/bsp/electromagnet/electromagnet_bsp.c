/**
 * @file electromagnet_bsp.c
 * @brief DRV PH/EN 电磁铁：DIR GPIO + LEDC PWM。
 */

#include "bsp/electromagnet/electromagnet_bsp.h"
#include "bsp/electromagnet/electromagnet_pins.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"
#include "esp_log.h"

#include <stdbool.h>

#define TAG "MAGNET_BSP"

static bool s_ready = false;
static uint32_t s_max_duty = 0;

static uint32_t pct_to_duty(uint8_t duty_pct)
{
    if (duty_pct > 100) {
        duty_pct = 100;
    }
    return (s_max_duty * (uint32_t)duty_pct) / 100u;
}

static exit_code_t apply_duty(uint8_t duty_pct)
{
    const uint32_t duty = pct_to_duty(duty_pct);
    esp_err_t err = ledc_set_duty(ELECTROMAGNET_LEDC_MODE, ELECTROMAGNET_LEDC_CHANNEL, duty);
    if (err != ESP_OK) {
        return EXIT_HW_FAILURE;
    }
    err = ledc_update_duty(ELECTROMAGNET_LEDC_MODE, ELECTROMAGNET_LEDC_CHANNEL);
    return (err == ESP_OK) ? EXIT_OK : EXIT_HW_FAILURE;
}

exit_code_t electromagnet_bsp_init(void)
{
    if (s_ready) {
        return EXIT_ALREADY_INITIALIZED;
    }

    s_max_duty = (1u << ELECTROMAGNET_LEDC_DUTY_RES) - 1u;

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << ELECTROMAGNET_DIR_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&io) != ESP_OK) {
        ESP_LOGE(TAG, "DIR gpio_config failed");
        return EXIT_HW_FAILURE;
    }
    gpio_set_level(ELECTROMAGNET_DIR_GPIO, ELECTROMAGNET_DIR_ATTRACT_LEVEL ? 0 : 1);

    ledc_timer_config_t tcfg = {
        .speed_mode = ELECTROMAGNET_LEDC_MODE,
        .duty_resolution = ELECTROMAGNET_LEDC_DUTY_RES,
        .timer_num = ELECTROMAGNET_LEDC_TIMER,
        .freq_hz = ELECTROMAGNET_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    if (ledc_timer_config(&tcfg) != ESP_OK) {
        ESP_LOGE(TAG, "ledc_timer_config failed");
        return EXIT_HW_FAILURE;
    }

    ledc_channel_config_t ccfg = {
        .gpio_num = ELECTROMAGNET_PWM_GPIO,
        .speed_mode = ELECTROMAGNET_LEDC_MODE,
        .channel = ELECTROMAGNET_LEDC_CHANNEL,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = ELECTROMAGNET_LEDC_TIMER,
        .duty = 0,
        .hpoint = 0,
    };
    if (ledc_channel_config(&ccfg) != ESP_OK) {
        ESP_LOGE(TAG, "ledc_channel_config failed");
        return EXIT_HW_FAILURE;
    }

    s_ready = true;
    ESP_LOGI(TAG, "init OK PWM=GPIO%d DIR=GPIO%d %dHz",
             (int)ELECTROMAGNET_PWM_GPIO, (int)ELECTROMAGNET_DIR_GPIO,
             ELECTROMAGNET_PWM_FREQ_HZ);
    return EXIT_OK;
}

exit_code_t electromagnet_bsp_deinit(void)
{
    if (!s_ready) {
        return EXIT_OK;
    }
    (void)apply_duty(0);
    ledc_stop(ELECTROMAGNET_LEDC_MODE, ELECTROMAGNET_LEDC_CHANNEL, 0);
    s_ready = false;
    return EXIT_OK;
}

bool electromagnet_bsp_is_ready(void)
{
    return s_ready;
}

exit_code_t electromagnet_bsp_set_dir(bool attract)
{
    if (!s_ready) {
        return EXIT_NOT_INITIALIZED;
    }
    const int level = attract
                          ? (ELECTROMAGNET_DIR_ATTRACT_LEVEL ? 1 : 0)
                          : (ELECTROMAGNET_DIR_ATTRACT_LEVEL ? 0 : 1);
    gpio_set_level(ELECTROMAGNET_DIR_GPIO, level);
    return EXIT_OK;
}

exit_code_t electromagnet_bsp_set_duty_percent(uint8_t duty_pct)
{
    if (!s_ready) {
        return EXIT_NOT_INITIALIZED;
    }
    return apply_duty(duty_pct);
}

exit_code_t electromagnet_bsp_set_output(bool attract, uint8_t duty_pct)
{
    exit_code_t r = electromagnet_bsp_set_dir(attract);
    if (r != EXIT_OK) {
        return r;
    }
    return electromagnet_bsp_set_duty_percent(duty_pct);
}

exit_code_t electromagnet_bsp_off(void)
{
    return electromagnet_bsp_set_duty_percent(0);
}
