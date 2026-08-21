# BLDC 电机控制器 (ESP32)

基于 ESP32 的三相无刷直流电机 (BLDC) 控制器,由 STM32 原工程 `stm32f103c8t6_bldcV1.71` 移植而来。

包含两部分:

- **`esp32_bld/`** —— 固件 (PlatformIO + Arduino)
- **`BLDC_Driver/`** —— 驱动板硬件设计 (Altium Designer 原理图 + PCB)

## 硬件

- **主控板**:WeAct Studio ESP32 Core V1.1(ESP32-D0WD-V3,双核,自带 WiFi + 蓝牙)
- **驱动板**:自研 `BLDC_Driver`(Altium 设计,三相 N 沟道 MOSFET 逆变桥,功率管 NYC065N07T;板尺寸 152.4 × 101.6 mm,约 107 个元件)
- **电机**:带霍尔传感器的三相无刷直流电机

## 功能特性

- 三相六步换相 (H_PWM_L_ON 策略,霍尔双沿中断换相)
- PID 闭环调速 (50ms 周期,位置式 PID)
- 堵转保护
- **四种控制方式**,统一汇入命令总线:
  1. 串口命令
  2. 物理按键
  3. 手机网页 (WiFi 热点)
  4. 蓝牙 BLE (nRF Connect)

## 编译与烧录

用 [PlatformIO](https://platformio.org/)(或 VS Code + PlatformIO 插件)打开 `esp32_bld/` 目录:

```bash
# 编译
platformio run -e esp32dev

# 烧录 (修改 platformio.ini 里的 upload_port 为你电脑上的 COM 口)
platformio run -e esp32dev -t upload

# 打开串口监视器 (115200)
platformio device monitor -b 115200
```

## 控制方式

### 1. 串口命令

串口 115200,发送 ASCII `1`~`6`(或原始字节 `0x01`~`0x06`):

| 命令 | 十六进制 | 作用 |
|------|---------|------|
| `1` | `0x01` | 停止 |
| `2` | `0x02` | 启动 |
| `3` | `0x03` | 正转 |
| `4` | `0x04` | 反转 |
| `5` | `0x05` | 加速 10% |
| `6` | `0x06` | 减速 10% |

### 2. 物理按键

| 按键 | GPIO | 作用 |
|------|------|------|
| KEY1 | GPIO4  | 停止 |
| KEY2 | GPIO16 | 正转 |
| KEY3 | GPIO17 | 反转 |
| KEY4 | GPIO5  | 加速 |

### 3. 手机网页 (WiFi 热点)

开机后 ESP32 会开一个热点:

- SSID:`BLDC`
- 密码:`12345678`

手机连上后,浏览器打开 **http://192.168.4.1** ,点网页上的六个按钮即可控制。

> 热点名 / 密码 / 网页端口在 `esp32_bld/include/config.h` 里修改 (`WIFI_AP_SSID` / `WIFI_AP_PASSWORD` / `WIFI_AP_PORT`)。

### 4. 蓝牙 BLE

用 [nRF Connect](https://www.nordicsemi.com/Products/Development-tools/nrf-connect-for-mobile) 扫描连接广播名 `BLDC` 的设备,识别为 Nordic UART Service (NUS) 后,发送 `1`~`6` 控制电机。

## 引脚映射

| 功能 | ESP32 GPIO |
|------|-----------|
| 上桥 A 相 PWM | 25 |
| 上桥 B 相 PWM | 26 |
| 上桥 C 相 PWM | 27 |
| 下桥 A 相 | 12 |
| 下桥 B 相 | 13 |
| 下桥 C 相 | 14 |
| 霍尔 A / B / C | 32 / 33 / 34 |
| 电位器 (ADC) | 36 |
| LED | 22 |
| 串口 | UART0 (GPIO1=TX, GPIO3=RX) |

完整引脚定义见 `esp32_bld/include/config.h`。

## 项目结构

```
.
├── esp32_bld/          # 固件 (PlatformIO)
│   ├── src/            #   源码
│   │   ├── main.cpp        # 主循环 / 串口与按键采集 / PID 定时
│   │   ├── motor_ctrl.cpp  # 电机命令分发 + 电机状态
│   │   ├── motor_tim.cpp   # PWM / 霍尔中断换相 / 速度计算
│   │   ├── pid.cpp         # PID 算法
│   │   ├── wifi_ctrl.cpp   # WiFi 热点 + 网页 (独立后台任务)
│   │   ├── ble_ctrl.cpp    # BLE 控制
│   │   └── cmd_bus.cpp     # 命令总线 (四路控制方式统一入口)
│   └── include/        #   头文件
└── BLDC_Driver/        # 硬件设计 (Altium Designer)
```

## 命令总线设计

四路控制方式 (串口 / 按键 / WiFi / BLE) 本质上都是"产生一条 `0x01~0x06` 命令",
它们统一通过 `cmd_bus` 模块投递到同一个 FreeRTOS 队列,由主循环 `cmd_bus_dispatch()`
取出并交给 `motor_command_dispatch()` 执行。新增控制方式只需调用 `cmd_bus_post()`。

底层基于 FreeRTOS(Arduino-ESP32 框架本身就运行在 FreeRTOS 之上):

- **命令总线** = 一个 `xQueueCreate` 队列;四路输入用 `xQueueSend` 投递,主循环用 `xQueueReceive` 取出。
- **WiFi 独立任务** = `xTaskCreatePinnedToCore` 固定在 core 0 上运行 `wifi_task()`,`server.accept()` 的阻塞不再卡主循环。
- **电机命令执行**始终在主循环单线程串行执行,天然无竞态。

## 许可证

[MIT](./LICENSE)
