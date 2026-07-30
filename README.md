# Gimbal_ESP

ESP32-S3 **双轴云台**控制固件（ESP-IDF）。FreeRTOS + 事件总线 + CLI + WiFi/TCP；IMU Madgwick 姿态 + 双路 SimpleFOC + 稳定环。

## 硬件目标

| 项目 | 说明 |
|------|------|
| MCU | ESP32-S3 |
| CLI UART | UART2，TX=GPIO4，RX=GPIO5，115200 |
| IMU SPI | MOSI=11，MISO=12，SCK=13，CS=10，INT1=14 |
| 电机 | 双路 2804 云台无刷（12N14P，**极对数 7**，KV220，Rs=2.3Ω，Ls=0.86mH） |
| 磁编 | 双 **AS5600** I2C（地址固定 0x36 → 两路独立 I2C） |
| FOC | `esp_simplefoc`，MCPWM 3PWM ×2（group0/1） |
| WiFi | STA 模式，凭据见 `src/service/wifi/wifi_config.h` |
| TCP | 连接成功后监听 **3333** |

默认电机引脚见 `src/bsp/motor/motor_pins.hpp`（可按板子修改）：

| 轴 | PWM A/B/C | EN | 编码器 I2C |
|----|-----------|----|------------|
| 0 | GPIO17/18/21 | 16 | I2C0 SDA=8 SCL=9 |
| 1 | GPIO38/39/40 | 41 | I2C1 SDA=1 SCL=2 |

电磁铁 / 舵机配置分层：

| 类型 | 文件 | 内容 |
|------|------|------|
| 板级引脚 | `src/bsp/electromagnet/electromagnet_pins.h` | PWM/DIR GPIO、LEDC、PWM 频率 |
| 板级引脚 | `src/bsp/servo/servo_pins.h` | SIG GPIO、LEDC |
| 行为默认 | `src/service/electromagnet/electromagnet_config.h` | 吸合 duty、退磁 duty/时间 |
| 行为默认 | `src/service/servo/servo_config.h` | 行程 180/270、上电角、脉宽 min/max |

默认占位引脚：电磁铁 PWM=42 DIR=47；舵机 SIG=48。

Shell：

```text
magnet status|grab|release|duty <0-100>|demag <ms> [duty]
servo  status|angle <deg>|max <180|270>|pulse <us>
```

松开电磁铁时反向通电退磁（默认 80 ms @ 40% duty），完成后关断。

**二进制协议（GBP 帧）**：WiFi 后 TCP **3333** 收发 `AA 55 … CRC` 帧，命令含电磁铁 `0x40–0x44`、舵机 `0x50–0x53`。详见 [`docs/gbp_protocol.md`](docs/gbp_protocol.md)。

## 目录结构

```
Gimbal_ESP/
├── main/                      # app_main 入口与组件依赖
├── src/
│   ├── app.cpp                # 系统初始化编排（只调 service / bsp API）
│   ├── bsp/                   # 板级：引脚、总线、芯片寄存器
│   │   ├── uart/ wifi/ imu963ra/
│   │   ├── motor/             # 电机 PWM / I2C 引脚表
│   │   ├── electromagnet/     # DRV 电磁铁 PWM+DIR
│   │   └── servo/             # 舵机 50 Hz LEDC
│   └── service/               # 业务：任务、协议、控制逻辑
│       ├── cli/               # Shell（motor / gimbal / magnet / servo）
│       ├── event_bus/ wifi/ tcp/ tools/
│       ├── imu/               # 姿态服务 + Madgwick
│       ├── motor/             # FOC 服务 + 电机电气参数
│       ├── gimbal/            # 云台稳定环（LOCK/FOLLOW/MANUAL）
│       ├── electromagnet/     # 吸起 / 松开退磁
│       ├── servo/             # 角度 / 脉宽
│       └── gbp/               # 二进制协议（TCP，电磁铁/舵机）
├── managed_components/
├── CMakeLists.txt
├── sdkconfig.defaults
└── main/idf_component.yml
```

分层约定：

| 层 | 职责 | 允许依赖 |
|----|------|----------|
| `app` | 启动顺序编排 | service、bsp |
| `service/*` | 业务 API、FreeRTOS 任务、控制算法 | bsp、其它 service、组件库 |
| `bsp/*` | 引脚、外设初始化、寄存器/总线读写 | ESP-IDF driver、组件库 |
| `service/cli` | 命令解析，只调 service API | service |

## 依赖

- ESP-IDF **v5.5.x**（当前工程按 v5.5.4 配置）
- Component Manager：
  - `espressif/esp_simplefoc`
  - `espressif/esp-dsp`

## 构建与烧录

在已 `export` ESP-IDF 环境的终端中：

```bash
# 首次或切换目标
idf.py set-target esp32s3

# 配置 WiFi（编辑后保存）
# src/service/wifi/wifi_config.h

idf.py build
idf.py -p COMx flash monitor
```

Windows（PowerShell）示例：

```powershell
. D:\Software\Esp\v5.5.4\esp-idf\export.ps1
cd D:\Project\Gimbal_ESP
idf.py set-target esp32s3
idf.py build
```

## 启动流程

1. `event_bus` + UART CLI  
2. 电磁铁 / 舵机 service  
3. WiFi + TCP:3333（`gbp` 二进制帧 → 电磁铁/舵机）  
4. `imu_service`：IMU963RA + Madgwick @ 200 Hz（失败仅告警）  
5. `motor_service`：双路 FOC + AS5600（对齐时电机会轻微摆动）  
6. `gimbal_service`：100 Hz 稳定环（默认 `off`，需 shell 开模式）

## 控制链路

```
IMU → Madgwick(roll/pitch/yaw)
        ↓
  gimbal PD (100 Hz) → 关节角目标
        ↓
  motor angle FOC (1 kHz) → 2804 + AS5600
```

| 模式 | 行为 |
|------|------|
| `off` | 电机 disarm |
| `manual` | 关节角直接跟 `gimbal set`（度） |
| `lock` | 锁定姿态 setpoint，抗晃动 |
| `follow` | setpoint 慢跟底座，抑高频 |

轴映射与增益：`src/service/gimbal/gimbal_config.h`  
（默认轴0=pitch，轴1=yaw；方向/行程/KpKd 都在此改）

## Shell

默认用户：`letter`（无密码）。

**云台（推荐）**

```text
att                          # 看姿态
gimbal status
gimbal mode manual
gimbal set 0 0               # pitch/axis1 单位：度
gimbal mode lock             # 需 IMU
gimbal level                 # 以当前姿态为零点
gimbal nudge 5 0             # 相对微调（度）
gimbal center
gimbal mode off
```

**底层电机**

- `motor status` / `motor enable` / `motor mode` / `motor target`
- 其它：`help`、`cpu`、`clear`

## 电机参数

`src/service/motor/motor_params.hpp`：`BLDCMotor(7, 2.3, 220, 0.86e-3)`，母线 12 V，`voltage_limit` 默认 4 V。

**注意：** `CONFIG_FREERTOS_HZ=1000`（`sdkconfig.defaults`）。

## 说明

- 装机后若稳定方向反了：改 `GIMBAL_DIR_PITCH` / `GIMBAL_DIR_AXIS1` 为 ±1。  
- 第二轴若是 roll 而非 yaw：`GIMBAL_AXIS1_USE_YAW` 设为 `0`。  
- `sdkconfig` 本地生成；公共默认写在 `sdkconfig.defaults`。
