/*
 * ESP32 BLDC 控制器 - 全局配置与引脚定义
 * 对应原 STM32 工程 motor_tim.h / motor_ctrl.h / adc.h / key.h / led.h
 *
 * 硬件平台: WeAct Studio ESP32 Core V1.1 (ESP32-D0WD-V3)
 * 框架: Arduino-ESP32
 * 驱动板: N 沟道 MOSFET 三相逆变桥 (如 NYC065N07T)
 */

#ifndef _BLDC_CONFIG_H_
#define _BLDC_CONFIG_H_

#include <Arduino.h>

/* ===================== PWM 参数 (对应原 motor_tim.h) ===================== */
// ESP32 LEDC PWM: 通道 0-15, 高速通道 0-7
// 频率 15kHz 与原工程一致, 分辨率 12 位 (0-4095)
#define PWM_FREQ_HZ          15000      // PWM 频率 15kHz
#define PWM_RESOLUTION_BITS  12         // 12 位分辨率
#define PWM_PERIOD_COUNT     4096       // 2^12 = 4096 (对应原 STM32 的 2400)
#define PWM_MAX_DUTY         (PWM_PERIOD_COUNT - 100)  // 留 100 余量

// 三相 PWM 通道 (上桥臂, 高速 LEDC 通道)
#define PWM_CH_A            0           // LEDC 通道 0 -> 上桥 A 相
#define PWM_CH_B            1           // LEDC 通道 1 -> 上桥 B 相
#define PWM_CH_C            2           // LEDC 通道 2 -> 上桥 C 相

/* ===================== 引脚映射 (核心!) =====================
 * STM32 原工程引脚 -> ESP32 引脚
 *
 * 上桥臂 PWM (原 TIM1_CH1/2/3 = PA8/PA9/PA10):
 *   PA8  -> GPIO 25  (上桥 A 相 PWM)
 *   PA9  -> GPIO 26  (上桥 B 相 PWM)
 *   PA10 -> GPIO 27  (上桥 C 相 PWM)
 *
 * 下桥臂控制 (原 PA5/PA6/PA7, GPIO 输出):
 *   PA5  -> GPIO 12  (下桥 A 相, 注意启动电平限制)
 *   PA6  -> GPIO 13  (下桥 B 相)
 *   PA7  -> GPIO 14  (下桥 C 相)
 *
 * 霍尔传感器 (原 TIM4_CH1/2/3 = PB6/PB7/PB8, 用中断):
 *   PB6  -> GPIO 32  (霍尔 A)
 *   PB7  -> GPIO 33  (霍尔 B)
 *   PB8  -> GPIO 34  (霍尔 C, 仅输入)
 *
 * ADC 电位器 (原 ADC1_CH1 = PA1):
 *   PA1  -> GPIO 36  (ADC1_CH0, 仅输入)
 *
 * 按键 (原 PB11/PB12/PB13/PB14):
 *   PB11 -> GPIO 4   (KEY1 启动/停止)
 *   PB12 -> GPIO 16  (KEY2 正转)
 *   PB13 -> GPIO 17  (KEY3 反转)
 *   PB14 -> GPIO 5   (KEY4 加速/减速)
 *
 * LED (原 PC13):
 *   PC13 -> GPIO 22  (板载 STA LED)
 *
 * 串口 (原 USART2 = PA2/PA3):
 *   使用 ESP32 默认 UART0 (GPIO1=TX, GPIO3=RX) 或 USB-CDC
 * ========================================================== */

// 上桥臂 PWM 引脚 (LEDC 输出)
#define PIN_HA_PWM          25          // 上桥 A 相 PWM
#define PIN_HB_PWM          26          // 上桥 B 相 PWM
#define PIN_HC_PWM          27          // 上桥 C 相 PWM

// 下桥臂控制引脚 (普通 GPIO, 高电平导通 N 沟道)
#define PIN_LA_CTRL         12          // 下桥 A 相
#define PIN_LB_CTRL         13          // 下桥 B 相
#define PIN_LC_CTRL         14          // 下桥 C 相

// 霍尔传感器输入引脚 (按实际接线: A=32, B=33, C=34)
#define PIN_HALL_A          32          // 霍尔 A
#define PIN_HALL_B          33          // 霍尔 B
#define PIN_HALL_C          34          // 霍尔 C (仅输入, 无内部上拉)

// ADC 电位器引脚
#define PIN_POT_ADC         36          // 电位器 (ADC1_CH0, 仅输入)

// 按键引脚
#define PIN_KEY1            4           // 启动/停止
#define PIN_KEY2            16          // 正转
#define PIN_KEY3            17          // 反转
#define PIN_KEY4            5           // 加速/减速

// LED 引脚 (板载 STA LED)
#define PIN_LED             22

/* ===================== 电机方向枚举 (对应 motor_ctrl.h) ===================== */
typedef enum {
  MOTOR_FWD = 0,
  MOTOR_REV,
} motor_dir_t;

/* ===================== 电机数据结构 (对应 motor_ctrl.h) ===================== */
typedef struct {
  motor_dir_t direction;       // 方向
  uint16_t    dutyfactor;     // 占空比
  uint8_t     is_enable;      // 使能标志
  uint32_t    lock_timeout;   // 堵转超时
} bldcm_data_t;

/* ===================== 速度滤波参数 (对应 motor_tim.h) ===================== */
#define SPEED_FILTER_NUM    30          // 速度滤波次数

typedef struct {
  int32_t timeout;                                  // 超时计数
  float   speed;                                     // 电机速度 rps
  int32_t enable_flag;                               // 使能标志
  int32_t speed_group[SPEED_FILTER_NUM];             // 速度滤波数组
} motor_rotate_t;

/* ===================== 串口命令协议 (对应 main.c) ===================== */
#define CMD_STOP            0x01        // 停止
#define CMD_START           0x02        // 启动
#define CMD_FWD             0x03        // 正转
#define CMD_REV             0x04        // 反转
#define CMD_SPEED_UP        0x05        // 加速 10%
#define CMD_SPEED_DOWN      0x06        // 减速 10%

/* ===================== WiFi 热点 + 网页控制 (手机) ===================== */
#define WIFI_AP_SSID        "BLDC"          // 热点名 (手机搜到的 WiFi 名字)
#define WIFI_AP_PASSWORD    "12345678"      // 热点密码 (至少 8 位)
#define WIFI_AP_PORT        80              // 网页端口 (浏览器默认 80)

/* ===================== 命令来源开关 =====================
 * 1 = 启用该输入来源, 0 = 关闭。
 * 四路控制方式: 串口 / 按键 / 手机网页(WiFi) / 蓝牙(BLE), 都汇入命令总线。
 * 串口和按键有这里的开关; WiFi/BLE 始终启用(在各自模块里初始化)。
 * 想临时只留某一路, 把串口/按键的开关改回 0 即可。Serial 调试打印不受此开关影响。 */
#define ENABLE_SERIAL_CMD   1               // 串口命令输入 (1=开)
#define ENABLE_KEY_SCAN     1               // 物理按键扫描 (1=开)

/* ===================== 调试开关 =====================
 * 1 = 打开调试功能: 霍尔偏移切换(串口发 '7')、霍尔状态打印、PID 输出、堵转保持模式。
 *     用于调试电机时打开。
 * 0 = 关闭 (正式运行 / 开源展示时用, 此时堵转会正常关断电机)。
 */
#define DEBUG_MODE          0               // 调试模式 (0=关)

/* ===================== BLE 蓝牙控制 (nRF Connect) ===================== */
#define BLE_DEVICE_NAME     "BLDC"          // BLE 广播名 (nRF Connect 里看到的名字)

/* ===================== 堵转保护参数 ===================== */
#define STALL_TIMEOUT_COUNT 2          // 超时阈值 (约 200ms 无霍尔信号)

/* ===================== PID 周期 (对应 general_tim.h) ===================== */
#define PID_PERIOD_MS       50          // PID 计算周期 50ms

#endif /* _BLDC_CONFIG_H_ */
