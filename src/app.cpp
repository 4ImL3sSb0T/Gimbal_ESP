/*
 * Gimbal_ESP application bootstrap.
 */

#include "app.hpp"

#include <cstdio>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

extern "C" {
#include "service/event_bus/event_bus.h"
#include "bsp/uart/uart_async.h"
#include "service/cli/port/shell_port.h"
#include "service/wifi/wifi_service.h"
#include "service/tcp/tcp_server.h"
#include "bsp/imu963ra/imu963ra.h"
}

static const char *TAG = "APP";

/** Default TCP port for telemetry / remote console bridge */
static constexpr uint16_t kTcpServerPort = 3333;

static void on_tcp_data(int client_sock, const char *data, int len)
{
    ESP_LOGI(TAG, "TCP[%d] rx %d bytes", client_sock, len);
    (void)data;
}

static void on_tcp_connect(int client_sock, const char *ip_str)
{
    ESP_LOGI(TAG, "TCP client connected: sock=%d ip=%s", client_sock, ip_str ? ip_str : "?");
}

static void on_tcp_disconnect(int client_sock)
{
    ESP_LOGI(TAG, "TCP client disconnected: sock=%d", client_sock);
}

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

static exit_code_t init_network(void)
{
    exit_code_t ret = wifi_service_init();
    if (ret != EXIT_OK) {
        ESP_LOGE(TAG, "wifi_service_init failed: %s", error_code_name(ret));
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

    ESP_LOGI(TAG, "Network services started (TCP port %u after WiFi up)",
             static_cast<unsigned>(kTcpServerPort));
    return EXIT_OK;
}

static void init_sensors(void)
{
    exit_code_t ret = imu963ra_init();
    if (ret != EXIT_OK) {
        ESP_LOGW(TAG, "IMU init skipped/failed: %s (hardware optional at boot)",
                 error_code_name(ret));
        return;
    }

    ESP_LOGI(TAG, "IMU963RA ready");
}

void app_run()
{
    ESP_LOGI(TAG, "Gimbal_ESP boot");

    if (init_core() != EXIT_OK) {
        ESP_LOGE(TAG, "Core init failed — halt app task");
        return;
    }

    if (init_network() != EXIT_OK) {
        ESP_LOGW(TAG, "Network init incomplete — shell still available");
    }

    init_sensors();

    ESP_LOGI(TAG, "System initialized");

    // app_main returns; FreeRTOS tasks keep running.
}
