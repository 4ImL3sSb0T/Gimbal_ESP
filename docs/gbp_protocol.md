# Gimbal Binary Protocol（GBP 帧，v1.1）

PC ↔ Gimbal_ESP **二进制**控制协议。帧布局与 StepMotor GBP **相同**（可共用编解码），命令集为云台侧执行器（电磁铁 / 舵机）。

## 链路

| 项 | 值 |
|----|-----|
| 传输 | **TCP:3333**（WiFi 连上后监听） |
| 字节序 | 小端 |
| Shell | UART2 文本，与本协议独立 |

需 `APP_MOTOR_TEST_ONLY=0` 并配置 WiFi。

## 帧格式

| 字段 | 大小 | 说明 |
|------|------|------|
| sof0 | 1 | `0xAA` |
| sof1 | 1 | `0x55` |
| len | 1 | `seq+cmd+payload` 字节数，范围 [2, 64] |
| seq | 1 | 主机序号，应答原样回显 |
| cmd | 1 | 命令字 |
| payload | 0..62 | |
| crc16 | 2 | CRC-16/IBM（poly `0xA001`，初值 `0xFFFF`），覆盖 **len..payload** |

整帧 ≤ 69 字节。

## 主机 → 设备

| cmd | 名称 | payload |
|-----|------|---------|
| 0x01 | PING | — |
| 0x02 | GET_VER | — |
| 0x40 | MAGNET_GRAB | — |
| 0x41 | MAGNET_RELEASE | —（反向退磁后关断，非阻塞） |
| 0x42 | MAGNET_GET | — → 成功回 **MAGNET_STATUS** |
| 0x43 | MAGNET_SET_HOLD | `u8 duty`（0–100） |
| 0x44 | MAGNET_SET_DEMAG | `u32 ms` + `u8 duty` |
| 0x50 | SERVO_SET_ANGLE | `f32 deg` |
| 0x51 | SERVO_GET | — → 成功回 **SERVO_STATUS** |
| 0x52 | SERVO_SET_MAX | `f32`（180 或 270） |
| 0x53 | SERVO_SET_PULSE | `u32 us` |

## 设备 → 主机

| cmd | 名称 | payload |
|-----|------|---------|
| 0x80 | ACK | `u8 req_cmd` + `i16 err` [+ extra] |
| 0x85 | MAGNET_STATUS | `u8 state` + `u8 hold_duty` + `u32 demag_ms` + `u8 demag_duty` |
| 0x86 | SERVO_STATUS | `f32 angle` + `f32 max_angle` + `u32 pulse_us` |
| 0x8F | NACK_FRAME | `u8 reason`（0=CRC，1=LEN，2=OVERFLOW），seq=0 |

`err` 为 `exit_code_t` 数值（0=OK）。

PING/GET_VER 成功 extra：`u8 major=1, u8 minor=1`。

### MAGNET_STATUS.state

| 值 | 含义 |
|----|------|
| 0 | IDLE |
| 1 | HOLDING |
| 2 | DEMAG |

## 时序

- 即时命令：仅 **ACK**
- MAGNET_GET / SERVO_GET：成功为专用状态帧，失败为 ACK+err
- MAGNET_RELEASE：ACK 表示已启动退磁；结束后状态变为 IDLE（可再 GET）

## 相关代码 / 配置

| 路径 | 说明 |
|------|------|
| `src/service/gbp/gbp_frame.*` | 帧编解码 |
| `src/service/gbp/gbp.*` | 命令分发 → electromagnet / servo service |
| `src/app.cpp` | TCP `on_data` → `gbp_feed` |
| `src/service/electromagnet/electromagnet_config.h` | 吸合/退磁默认 |
| `src/service/servo/servo_config.h` | 行程/上电角/脉宽默认 |
| `src/bsp/electromagnet/electromagnet_pins.h` | 电磁铁引脚 |
| `src/bsp/servo/servo_pins.h` | 舵机引脚 |
