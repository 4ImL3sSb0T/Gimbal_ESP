/*
 * BSP: dual FOC pin map for ESP32-S3 (board-level only).
 *
 * Reserved by existing firmware (do not reuse):
 *   UART2 CLI : TX=GPIO4  RX=GPIO5
 *   IMU SPI   : MOSI=11 MISO=12 SCK=13 CS=10 INT1=14
 *
 * AS5600 fixed 7-bit address 0x36 → two sensors need two I2C controllers.
 * MCPWM: ESP32-S3 has 2 groups → one 3PWM motor per group (preferred).
 *
 * Change these values to match your PCB; keep this file as the single pin source.
 */
#pragma once

#include "driver/gpio.h"
/* Use HAL types only — do not include driver/i2c.h (legacy). That typedefs
 * i2c_config_t and conflicts with espressif/i2c_bus on IDF >= 5.3 when
 * CONFIG_I2C_BUS_BACKWARD_CONFIG is off (esp_simplefoc AS5600 path). */
#include "hal/i2c_types.h"

namespace motor_pins {

/**
 * SimpleFOC pin "not connected" sentinel (same as NOT_SET / -12345).
 * Use for driver EN if the gate driver is always-on.
 */
inline constexpr int kNoPin = -12345;

// ── Axis 0 (e.g. pitch) ──────────────────────────────────────────────────────
inline constexpr int kAxis0PwmA = 17;
inline constexpr int kAxis0PwmB = 18;
inline constexpr int kAxis0PwmC = 21;
/** Shared driver enable; set to kNoPin if board has no EN pin */
inline constexpr int kAxis0Enable = 16;
inline constexpr int kAxis0McpwmGroup = 0;

inline constexpr i2c_port_t kAxis0I2cPort = I2C_NUM_0;
inline constexpr gpio_num_t kAxis0EncSda = GPIO_NUM_8;
inline constexpr gpio_num_t kAxis0EncScl = GPIO_NUM_9;

// ── Axis 1 (e.g. yaw / roll) ─────────────────────────────────────────────────
inline constexpr int kAxis1PwmA = 38;
inline constexpr int kAxis1PwmB = 39;
inline constexpr int kAxis1PwmC = 40;
inline constexpr int kAxis1Enable = 41;  // or kNoPin
inline constexpr int kAxis1McpwmGroup = 1;

inline constexpr i2c_port_t kAxis1I2cPort = I2C_NUM_1;
inline constexpr gpio_num_t kAxis1EncSda = GPIO_NUM_1;
inline constexpr gpio_num_t kAxis1EncScl = GPIO_NUM_2;

}  // namespace motor_pins
