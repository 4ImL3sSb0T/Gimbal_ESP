# Gimbal_ESP

ESP32-S3 云台控制固件（ESP-IDF）。基于 FreeRTOS，集成事件总线、UART CLI、WiFi、TCP 服务与 IMU 驱动，后续扩展 FOC 电机控制（SimpleFOC / esp-dsp）。

## 硬件目标

| 项目 | 说明 |
|------|------|
| MCU | ESP32-S3 |
| CLI UART | UART2，TX=GPIO4，RX=GPIO5，115200 |
| IMU SPI | MOSI=11，MISO=12，SCK=13，CS=10，INT1=14 |
| WiFi | STA 模式，凭据见 `src/service/wifi/wifi_config.h` |
| TCP | 连接成功后监听 **3333** |

## 目录结构

```
Gimbal_ESP/
├── main/                 # app_main 入口与组件依赖
├── src/
│   ├── app.cpp           # 系统初始化编排
│   ├── bsp/              # 板级驱动 (UART / WiFi / IMU)
│   └── service/          # 业务服务 (CLI / EventBus / WiFi / TCP / tools)
├── managed_components/   # IDF Component Manager 拉取的依赖
├── CMakeLists.txt
├── sdkconfig.defaults
└── main/idf_component.yml
```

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

1. `event_bus` 初始化  
2. UART + letter-shell CLI 任务  
3. WiFi service + TCP server（订阅 WiFi 连接事件）  
4. IMU963RA（硬件未接时仅告警，不阻断启动）

## Shell

外接串口到 UART2 后：

- 默认用户：`letter`（无密码）
- 常用命令：`help`、`cmds`、`cpu`、`clear`

## 新增源文件

在 `main/CMakeLists.txt` 的 `APP_SRCS` 中追加路径，例如：

```cmake
"../src/motor/foc.cpp"
```

## 说明

- `sdkconfig` 由本地 `idf.py` 生成，不纳入版本库；公共默认项写在 `sdkconfig.defaults`。
- ST 示例 `lsm6dsr_multi_read_fifo.c` 未编入工程，正式驱动使用 `imu963ra.c`。
