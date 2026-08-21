/*
 * ESP32 BLDC 控制器 - 主程序
 * 对应原 STM32 工程 main.c
 *
 * 功能:
 * 1. 三种调速方式: 串口命令 / 电位器(ADC) / 按键
 * 2. PID 闭环控制 (50ms 周期)
 * 3. 堵转保护
 * 4. 串口命令协议 (与原 STM32 工程一致)
 *
 * 串口命令 (与原工程一致):
 *   0x01 = 停止    0x02 = 启动
 *   0x03 = 正转    0x04 = 反转
 *   0x05 = 加速 10%  0x06 = 减速 10%
 *
 * 接线:
 *   电机主线 (黄/绿/蓝粗) -> 驱动板 MOTOR A/B/C
 *   电机霍尔 (紫/黑/蓝细/灰/白) -> 驱动板或 ESP32 (VCC/GND/Ha/Hb/Hc)
 *   驱动板排针 -> ESP32 GPIO (见 config.h)
 */

#include <Arduino.h>
#include "config.h"
#include "motor_ctrl.h"
#include "motor_tim.h"
#include "pid.h"
#include "wifi_ctrl.h"
#include "ble_ctrl.h"
#include "cmd_bus.h"

/* ===================== 全局变量 ===================== */
bool     pid_timer_flag = false;             // PID 定时标志
hw_timer_t *pid_timer = NULL;                // ESP32 硬件定时器

/* ===================== PID 定时器中断 ===================== */
void IRAM_ATTR onPidTimer(void)
{
  pid_timer_flag = true;
}

/* ===================== 速度映射函数 (对应原 speed_rglt) ===================== */
uint16_t speed_rglt(uint16_t val, uint16_t I_min, uint16_t I_max,
                    uint16_t O_min, uint16_t O_max)
{
  if (val < I_min) return O_min;
  if (val > I_max) return O_max;
  return ((val - I_min) * (O_max - O_min)) / (I_max - I_min) + O_min;
}

/* ===================== 按键扫描 (对应原 Key_Scan) ===================== */
uint8_t key_scan(void)
{
  // KEY1 (PB11 -> GPIO 4): 停止
  if (digitalRead(PIN_KEY1) == LOW) {
    delay(20);  // 消抖
    while (digitalRead(PIN_KEY1) == LOW);
    return CMD_STOP;
  }
  // KEY2 (PB12 -> GPIO 16): 正转
  if (digitalRead(PIN_KEY2) == LOW) {
    delay(20);
    while (digitalRead(PIN_KEY2) == LOW);
    return CMD_FWD;
  }
  // KEY3 (PB13 -> GPIO 17): 反转
  if (digitalRead(PIN_KEY3) == LOW) {
    delay(20);
    while (digitalRead(PIN_KEY3) == LOW);
    return CMD_REV;
  }
  // KEY4 (PB14 -> GPIO 5): 加速
  if (digitalRead(PIN_KEY4) == LOW) {
    delay(20);
    while (digitalRead(PIN_KEY4) == LOW);
    return CMD_SPEED_UP;
  }
  return 0;
}

/* ===================== 电位器调速 (对应原 ADC 采集) ===================== */
uint16_t read_potentiometer(void)
{
  // ESP32 ADC 12 位 (0-4095), 对应原 STM32 ADC
  uint16_t adc_val = analogRead(PIN_POT_ADC);
  // 映射到 PWM 占空比
  return speed_rglt(adc_val, 100, 4000, 0, PWM_MAX_DUTY);
}

/* ===================== Setup ===================== */
void setup()
{
  // ---------- 1. 串口 ----------
  Serial.begin(115200);
  Serial.println();
  Serial.println("=== ESP32 BLDC Controller ===");
  Serial.println("Based on stm32f103c8t6_bldcV1.71");
  Serial.println("Commands: 0x01-0x06 (stop/start/fwd/rev/up/down)");

  // ---------- 1.5 命令总线 ----------
  cmd_bus_init();  // WiFi/BLE/串口/按键 共用的一条命令队列

  // ---------- 2. 按键 ----------
  pinMode(PIN_KEY1, INPUT_PULLUP);
  pinMode(PIN_KEY2, INPUT_PULLUP);
  pinMode(PIN_KEY3, INPUT_PULLUP);
  pinMode(PIN_KEY4, INPUT_PULLUP);

  // ---------- 3. LED ----------
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);  // 初始熄灭

  // ---------- 4. ADC (电位器) ----------
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);  // 0-3.3V 量程

  // ---------- 5. 电机 ----------
  bldcm_init();
  set_bldcm_speed(PWM_MAX_DUTY / 2);  // 初始占空比 50% (临时测试), 否则 current_pwm_duty=0 无扭矩
  PID_param_init();
  set_pid_target(600);  // 默认目标速度 600 rps

  // ---------- 6. PID 定时器 (50ms 周期, 对应原 TIM3) ----------
  pid_timer = timerBegin(0, 80, true);  // 80 分频 -> 1MHz
  timerAttachInterrupt(pid_timer, &onPidTimer, true);
  timerAlarmWrite(pid_timer, 50000, true);  // 50ms
  timerAlarmEnable(pid_timer);

  // ---------- 7. WiFi 热点 + 网页控制 ----------
  wifi_ctrl_init();

  // ---------- 8. BLE 蓝牙控制 (nRF Connect) ----------
  ble_ctrl_init();

  Serial.println(">> System Ready");
  Serial.printf(">> PWM Freq: %d Hz, Resolution: %d bits\n",
                PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
  Serial.printf(">> PWM Max Duty: %d, Default: %d (%.1f%%)\n",
                PWM_MAX_DUTY, motor_get_duty(),
                (float)motor_get_duty() / PWM_MAX_DUTY * 100);
}

/* ===================== Loop ===================== */
void loop()
{
  // ---------- 1. 串口命令 (ENABLE_SERIAL_CMD=0 时关闭) ----------
#if ENABLE_SERIAL_CMD
  if (Serial.available()) {
    uint8_t rx_cmd = Serial.read();
    // 兼容 ASCII 数字输入: '1'~'6' 映射为 0x01~0x06,
    // 这样在普通串口监视器里直接敲 "2" 回车即可, 无需 HEX 工具。
    if (rx_cmd >= '1' && rx_cmd <= '6') {
      rx_cmd -= '0';
    }
#if DEBUG_MODE
    if (rx_cmd == '7') {
      // 调试: 循环切换霍尔偏移(60° 步进), 找能让电机转的那一个
      cycle_phase_perm();
    } else
#endif
    {
      cmd_bus_post(rx_cmd);
    }
  }
#endif

  // ---------- 2. 按键扫描 (ENABLE_KEY_SCAN=0 时关闭) ----------
#if ENABLE_KEY_SCAN
  uint8_t key_cmd = key_scan();
  if (key_cmd != 0) {
    cmd_bus_post(key_cmd);
  }
#endif

  // ---------- 命令总线统一派发 ----------
  // WiFi/BLE 任务已经把命令直接 post 到总线, 这里连同串口/按键的命令
  // 一起顺序执行; 电机命令仍在主 loop 单线程执行, 无竞态。
  cmd_bus_dispatch();

  // ---------- 3. 电位器调速 (可选, 注释掉则用串口/按键调速) ----------
  // uint16_t pot_speed = read_potentiometer();
  // set_bldcm_speed(pot_speed);

  // ---------- 4. PID 定时回调 ----------
  if (pid_timer_flag) {
    pid_timer_flag = false;
    bldcm_pid_control();

    // 堵转检测
    if (motor_is_running() && motor_check_stall()) {
#if DEBUG_MODE
      // 调试模式: 只告警不断电, 方便万用表量电压
      Serial.println("!! STALL (hold, not disabling)");
      digitalWrite(PIN_LED, HIGH);  // 点亮 LED 报警
#else
      Serial.println("!! STALL, motor disabled");
      set_bldcm_disable();          // 正式运行: 堵转直接关断
#endif
    }
  }

  // ---------- 5. 处理霍尔事件 (浮点转速计算, 移出中断) ----------
  motor_tim_process_hall_event();

#if DEBUG_MODE
  // ---------- 6. 霍尔状态监控 (调试) ----------
  // 手转电机, 霍尔值应按 1→3→2→6→4→5 (或反向) 循环变化;
  // 若始终是 0x00 或 0x07, 说明霍尔没供电或接线错误。
  static uint8_t last_hall_dbg = 0xFF;
  uint8_t hall_dbg = get_hall_state();
  if (hall_dbg != last_hall_dbg) {
    last_hall_dbg = hall_dbg;
    Serial.printf("[HALL] 0x%02X\n", hall_dbg);
  }
#endif

  // ---------- 7. 主循环延时 ----------
  delay(10);
}
