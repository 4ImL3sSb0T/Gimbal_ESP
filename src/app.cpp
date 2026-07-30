/*
 * Gimbal_ESP application bootstrap.
 *
 * Layer: app only orchestrates service/bsp init order.
 *
 * Set APP_MOTOR_TEST_ONLY=1 to run the standalone dual-FOC bring-up test
 * (skips WiFi / IMU / gimbal). Shell stays available for manual motor cmds.
 */

#include "app.hpp"
#include "app/motor_test.hpp"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/**
 * 1 = only CLI + motor test (recommended for first FOC power-up)
 * 0 = full system (WiFi / IMU / motors / gimbal)
 */
#ifndef APP_MOTOR_TEST_ONLY
#define APP_MOTOR_TEST_ONLY 1
#endif

extern "C" {
#include "service/event_bus/event_bus.h"
#include "bsp/uart/uart_async.h"
#include "service/cli/port/shell_port.h"
#include "service/electromagnet/electromagnet_service.h"
#include "service/servo/servo_service.h"
#include "service/gbp/gbp.h"
#if !APP_MOTOR_TEST_ONLY
#include "service/wifi/wifi_service.h"
#include "service/tcp/tcp_server.h"
#include "service/imu/imu_service.h"
#include "service/motor/motor_service.h"
#include "service/gimbal/gimbal_service.h"
#endif
}

static const char *TAG = "APP";

#if !APP_MOTOR_TEST_ONLY
static constexpr uint16_t kTcpServerPort = 3333;

static void on_tcp_data(int client_sock, const char *data, int len)
{
    if (data && len > 0) {
        gbp_feed(client_sock, reinterpret_cast<const uint8_t *>(data),
                 static_cast<size_t>(len));
    }
}

static void on_tcp_connect(int client_sock, const char *ip_str)
{
    ESP_LOGI(TAG, "TCP client connected: sock=%d ip=%s (GBP binary)",
             client_sock, ip_str ? ip_str : "?");
}

static void on_tcp_disconnect(int client_sock)
{
    gbp_on_client_closed(client_sock);
    ESP_LOGI(TAG, "TCP client disconnected: sock=%d", client_sock);
}
#endif

static exit_code_t init_core(void)
{
    exit_code_t ret = eventbus_init(32, 5, 4096);
    if (ret != EXIT_OK && ret != EXIT_ALREADY_INITIALIZED) {
        ESP_LOGE(TAG, "eventbus_init failed: %s", error_code_name(ret));
        return ret;
    }

    ret = uart_async_init();
    if (ret != EXIT_OK) {
        ESP_LOGE(TAG, "uart_async_init failed: %s", error_code_name(ret));
        return ret;
    }

    ret = shell_port_init();
    if (ret != EXIT_OK) {
        ESP_LOGE(TAG, "shell_port_init failed: %s", error_code_name(ret));
        return ret;
    }

    ret = shell_port_start();
    if (ret != EXIT_OK) {
        ESP_LOGE(TAG, "shell_port_start failed: %s", error_code_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "CLI ready (UART2 TX=GPIO4 RX=GPIO5 @115200)");
    return EXIT_OK;
}

static void init_magnet(void)
{
    exit_code_t ret = electromagnet_service_init();
    if (ret != EXIT_OK) {
        ESP_LOGW(TAG, "Electromagnet init skipped/failed: %s", error_code_name(ret));
        return;
    }
    ESP_LOGI(TAG, "Electromagnet ready (shell: magnet grab|release)");
}

static void init_servo(void)
{
    exit_code_t ret = servo_service_init();
    if (ret != EXIT_OK) {
        ESP_LOGW(TAG, "Servo init skipped/failed: %s", error_code_name(ret));
        return;
    }
    ESP_LOGI(TAG, "Servo ready (shell: servo angle <deg>)");
}

#if !APP_MOTOR_TEST_ONLY
static exit_code_t init_network(void)
{
    exit_code_t ret = wifi_service_init();
    if (ret != EXIT_OK) {
        ESP_LOGE(TAG, "wifi_service_init failed: %s", error_code_name(ret));
        return ret;
    }

    ret = gbp_init();
    if (ret != EXIT_OK) {
        ESP_LOGE(TAG, "gbp_init failed: %s", error_code_name(ret));
        return ret;
    }

    const tcp_server_callbacks_t tcp_cbs = {
        .on_data = on_tcp_data,
        .on_connect = on_tcp_connect,
        .on_disconnect = on_tcp_disconnect,
    };

    ret = tcp_server_init(kTcpServerPort, &tcp_cbs);
    if (ret != EXIT_OK) {
        ESP_LOGE(TAG, "tcp_server_init failed: %s", error_code_name(ret));
        return ret;
    }

    ret = wifi_service_start();
    if (ret != EXIT_OK) {
        ESP_LOGE(TAG, "wifi_service_start failed: %s", error_code_name(ret));
        return ret;
    }

    ret = tcp_server_start();
    if (ret != EXIT_OK) {
        ESP_LOGE(TAG, "tcp_server_start failed: %s", error_code_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "Network + GBP binary on TCP port %u (after WiFi up)",
             static_cast<unsigned>(kTcpServerPort));
    return EXIT_OK;
}

static void init_imu(void)
{
    exit_code_t ret = imu_service_init();
    if (ret != EXIT_OK) {
        ESP_LOGW(TAG, "IMU init skipped/failed: %s", error_code_name(ret));
        return;
    }
    ret = imu_service_start();
    if (ret != EXIT_OK) {
        ESP_LOGW(TAG, "IMU start failed: %s", error_code_name(ret));
        return;
    }
    ESP_LOGI(TAG, "IMU attitude ready (shell: att)");
}

static void init_motors(void)
{
    exit_code_t ret = motor_service_init();
    if (ret != EXIT_OK) {
        ESP_LOGW(TAG, "Motor init skipped/failed: %s", error_code_name(ret));
        return;
    }
    ret = motor_service_start();
    if (ret != EXIT_OK) {
        ESP_LOGW(TAG, "Motor FOC task start failed: %s", error_code_name(ret));
        return;
    }
    ESP_LOGI(TAG, "Dual FOC ready (shell: motor ...)");
}

static void init_gimbal(void)
{
    if (!motor_service_is_ready()) {
        ESP_LOGW(TAG, "Gimbal skipped: motors not ready");
        return;
    }

    exit_code_t ret = gimbal_service_init();
    if (ret != EXIT_OK) {
        ESP_LOGW(TAG, "Gimbal init failed: %s", error_code_name(ret));
        return;
    }
    ret = gimbal_service_start();
    if (ret != EXIT_OK) {
        ESP_LOGW(TAG, "Gimbal start failed: %s", error_code_name(ret));
        return;
    }
    ESP_LOGI(TAG, "Gimbal ready (shell: gimbal mode lock|follow|manual|off)");
}
#endif /* !APP_MOTOR_TEST_ONLY */

void app_run()
{
    ESP_LOGI(TAG, "Gimbal_ESP boot");

    if (init_core() != EXIT_OK) {
        ESP_LOGE(TAG, "Core init failed — halt app task");
        return;
    }

    /* Actuators: independent of FOC/WiFi; available in motor-test mode too */
    init_magnet();
    init_servo();

#if APP_MOTOR_TEST_ONLY
    ESP_LOGW(TAG, "APP_MOTOR_TEST_ONLY=1 — skip WiFi/IMU/gimbal, run motor test");
    app_motor_test_run();
    ESP_LOGI(TAG, "Motor test finished; shell remains for manual control");
    return;
#else
    if (init_network() != EXIT_OK) {
        ESP_LOGW(TAG, "Network init incomplete — shell still available");
    }

    init_imu();
    init_motors();
    init_gimbal();

    ESP_LOGI(TAG, "System initialized");
#endif
}
