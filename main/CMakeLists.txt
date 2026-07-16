# Application sources live under ../src (project root src/)
set(APP_SRCS
    "../src/app.cpp"

    # tools
    "../src/service/tools/common_def.c"
    "../src/service/tools/vec_math.c"

    # event bus
    "../src/service/event_bus/event_bus.c"

    # CLI (letter-shell)
    "../src/service/cli/shell.c"
    "../src/service/cli/shell_ext.c"
    "../src/service/cli/shell_cmd_list.c"
    "../src/service/cli/shell_companion.c"
    "../src/service/cli/cpu_cmd.c"
    "../src/service/cli/log/log.c"
    "../src/service/cli/port/shell_port.c"

    # BSP
    "../src/bsp/uart/uart_async.c"
    "../src/bsp/wifi/wifi_bsp.c"
    "../src/bsp/imu963ra/imu963ra.c"

    # services
    "../src/service/wifi/wifi_service.c"
    "../src/service/tcp/tcp_server.c"
)

idf_component_register(
    SRCS "main.cpp" ${APP_SRCS}
    INCLUDE_DIRS
        "."
        "../src"
        "../src/service/cli"
        "../src/service/cli/log"
        "../src/service/cli/port"
        "../src/service/tools"
        "../src/service/event_bus"
        "../src/service/wifi"
        "../src/service/tcp"
        "../src/bsp/uart"
        "../src/bsp/wifi"
        "../src/bsp/imu963ra"
    PRIV_REQUIRES
        spi_flash
        nvs_flash
        esp_wifi
        esp_event
        esp_netif
        esp_driver_uart
        esp_driver_gpio
        esp_driver_spi
        esp_timer
        freertos
        log
        heap
)
