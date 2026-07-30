# Application sources live under ../src (project root src/)
set(APP_SRCS
    "../src/app.cpp"
    "../src/app/motor_test.cpp"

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
    "../src/service/cli/motor_cmd.c"
    "../src/service/cli/gimbal_cmd.c"
    "../src/service/cli/magnet_cmd.c"
    "../src/service/cli/servo_cmd.c"
    "../src/service/cli/log/log.c"
    "../src/service/cli/port/shell_port.c"

    # BSP
    "../src/bsp/uart/uart_async.c"
    "../src/bsp/wifi/wifi_bsp.c"
    "../src/bsp/imu963ra/imu963ra.c"
    "../src/bsp/electromagnet/electromagnet_bsp.c"
    "../src/bsp/servo/servo_bsp.c"

    # services
    "../src/service/wifi/wifi_service.c"
    "../src/service/tcp/tcp_server.c"
    "../src/service/imu/imu_service.c"
    "../src/service/imu/MadgwickAHRS/MadgwickAHRS.c"
    "../src/service/motor/motor_service.cpp"
    "../src/service/gimbal/gimbal_service.c"
    "../src/service/electromagnet/electromagnet_service.c"
    "../src/service/servo/servo_service.c"
    "../src/service/gbp/gbp_frame.c"
    "../src/service/gbp/gbp.c"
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
        "../src/service/imu"
        "../src/service/imu/MadgwickAHRS"
        "../src/service/motor"
        "../src/service/gimbal"
        "../src/service/electromagnet"
        "../src/service/servo"
        "../src/service/gbp"
        "../src/bsp/uart"
        "../src/bsp/wifi"
        "../src/bsp/imu963ra"
        "../src/bsp/motor"
        "../src/bsp/electromagnet"
        "../src/bsp/servo"
    PRIV_REQUIRES
        spi_flash
        nvs_flash
        esp_wifi
        esp_event
        esp_netif
        esp_driver_uart
        esp_driver_gpio
        esp_driver_spi
        esp_driver_i2c
        esp_driver_ledc
        esp_timer
        freertos
        log
        heap
        espressif__esp_simplefoc
)

# letter-shell uses K&R-style int (*)() function pointers.
# ESP-IDF v6 defaults to C23 where () means (void), which breaks those casts.
set_source_files_properties(
    "../src/service/cli/shell.c"
    "../src/service/cli/shell_ext.c"
    PROPERTIES COMPILE_OPTIONS "-std=gnu17"
)
