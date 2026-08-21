/*
 * ESP32 BLDC 控制器 - 电机 PWM 与换相模块
 * 对应原 STM32 工程 motor_tim.c
 *
 * 核心实现:
 * - 上桥臂: ESP32 LEDC PWM (3 个独立通道, 15kHz, 12 位分辨率)
 * - 下桥臂: 普通 GPIO 高低电平控制
 * - 霍尔接口: GPIO 中断 (下降沿+上升沿) + 软件换相
 * - 换相表: 与原 STM32 工程完全一致 (N 沟道 MOSFET, H_PWM_L_ON 策略)
 */

#include "motor_tim.h"

/* ===================== 全局变量 ===================== */
motor_rotate_t mt_rotate_para = {0};

// ESP32 LEDC PWM 通道句柄
static uint8_t current_pwm_duty = 0;  // 当前 PWM 占空比缓存

// 霍尔状态计数 (用于堵转检测)
static volatile uint32_t hall_timeout_count = 0;
static volatile bool     hall_signal_active  = false;

// 速度计算变量
static uint8_t  speed_index = 0;
static unsigned long last_hall_time = 0;

// 中断 -> 主循环传递的霍尔事件 (浮点运算移出中断用)
static volatile uint32_t last_hall_interval_us = 0;
static volatile uint8_t  last_hall_step = 0;
static volatile bool     hall_event_pending = false;

/* ===================== 内部函数声明 ===================== */
static void IRAM_ATTR hall_gpio_isr(void *arg);
static void update_motor_speed(uint8_t step, uint32_t time_interval_us);
static void update_turn_dir(uint8_t dir_in);
static void commutate_motor(uint8_t step);

/* ===================== 初始化 ===================== */
void motor_tim_init(void)
{
  // ---------- 1. 上桥臂 PWM 引脚 (LEDC) ----------
  uint32_t fa = ledcSetup(PWM_CH_A, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
  uint32_t fb = ledcSetup(PWM_CH_B, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
  uint32_t fc = ledcSetup(PWM_CH_C, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
  Serial.printf("[LEDC] 实际频率 A=%u B=%u C=%u (0=初始化失败)\n", fa, fb, fc);

  ledcAttachPin(PIN_HA_PWM, PWM_CH_A);
  ledcAttachPin(PIN_HB_PWM, PWM_CH_B);
  ledcAttachPin(PIN_HC_PWM, PWM_CH_C);

  // 初始占空比为 0 (PWM 关断)
  ledcWrite(PWM_CH_A, 0);
  ledcWrite(PWM_CH_B, 0);
  ledcWrite(PWM_CH_C, 0);

  // ---------- 2. 下桥臂控制引脚 (GPIO) ----------
  pinMode(PIN_LA_CTRL, OUTPUT);
  pinMode(PIN_LB_CTRL, OUTPUT);
  pinMode(PIN_LC_CTRL, OUTPUT);
  digitalWrite(PIN_LA_CTRL, LOW);
  digitalWrite(PIN_LB_CTRL, LOW);
  digitalWrite(PIN_LC_CTRL, LOW);

  // ---------- 3. 霍尔传感器输入引脚 ----------
  pinMode(PIN_HALL_A, INPUT_PULLUP);
  pinMode(PIN_HALL_B, INPUT_PULLUP);
  pinMode(PIN_HALL_C, INPUT_PULLUP);

  // 挂载 GPIO 中断 (双沿触发, 对应 STM32 TIM4 异或模式)
  attachInterruptArg(PIN_HALL_A, hall_gpio_isr, (void*)1, CHANGE);
  attachInterruptArg(PIN_HALL_B, hall_gpio_isr, (void*)2, CHANGE);
  attachInterruptArg(PIN_HALL_C, hall_gpio_isr, (void*)3, CHANGE);

  Serial.println("[MOTOR] PWM + Hall init OK");
}

/* ===================== 设置 PWM 占空比 ===================== */
void set_pwm_pulse(uint16_t pulse)
{
  if (pulse > PWM_MAX_DUTY) pulse = PWM_MAX_DUTY;
  current_pwm_duty = pulse;
  // 注意: 这里只更新缓存, 实际写入由 commutate_motor 完成
  // 因为只有当前导通相的 PWM 才需要更新
}

/* ===================== 停止 PWM 输出 ===================== */
void stop_pwm_output(void)
{
  ledcWrite(PWM_CH_A, 0);
  ledcWrite(PWM_CH_B, 0);
  ledcWrite(PWM_CH_C, 0);
  digitalWrite(PIN_LA_CTRL, LOW);
  digitalWrite(PIN_LB_CTRL, LOW);
  digitalWrite(PIN_LC_CTRL, LOW);
}

/* ===================== 获取电机转速 ===================== */
float get_motor_speed(void)
{
  return mt_rotate_para.speed;
}

/* ===================== 使能霍尔接口 ===================== */
void hall_enable(void)
{
  hall_timeout_count = 0;
  hall_signal_active = false;

  // 初始换相: 静止的电机没有霍尔跳变, 不会触发中断,
  // 必须在这里主动换相一次, 给电机第一拍激励才能启动。
  commutate_motor(get_hall_state());
}

/* ===================== 禁用霍尔接口 ===================== */
void hall_disable(void)
{
  // ESP32 中断保持挂载, 但停止换相
  hall_signal_active = false;
}

/* ===================== 获取霍尔状态 (对应原 get_hall_state) ===================== */
uint8_t get_hall_state(void)
{
  uint8_t state = 0;
  if (digitalRead(PIN_HALL_A) == HIGH) state |= 0x01;
  if (digitalRead(PIN_HALL_B) == HIGH) state |= 0x02;
  if (digitalRead(PIN_HALL_C) == HIGH) state |= 0x04;
  return state;
}

/* ===================== 霍尔中断服务 (IRAM_ATTR 必须放 RAM) ===================== */
static void IRAM_ATTR hall_gpio_isr(void *arg)
{
  // 中断里只做轻量、IRAM 安全的工作, 浮点运算移到主循环(motor_tim_process_hall_event)。
  // 1. 记录时间间隔 (整数运算)
  unsigned long now = micros();
  if (last_hall_time > 0) {
    last_hall_interval_us = now - last_hall_time;
  }
  last_hall_time = now;

  // 2. 读取当前霍尔状态
  uint8_t step = get_hall_state();

  // 3. 换相 (必须及时, 不能移到主循环)
  commutate_motor(step);

  // 4. 重置堵转计数
  hall_timeout_count = 0;
  hall_signal_active = true;

  // 5. 标记有待处理的转速事件, 交给主循环做浮点计算
  last_hall_step = step;
  hall_event_pending = true;
}

/* ===================== 处理霍尔事件 (在 loop 中调用) ===================== */
// 浮点转速计算从 IRAM 中断里移到这里, 避免中断内使用 FPU 导致崩溃。
void motor_tim_process_hall_event(void)
{
  if (!hall_event_pending) return;
  hall_event_pending = false;
  update_motor_speed(last_hall_step, last_hall_interval_us);
}

/* ===================== 速度计算 (对应原 update_motor_speed) ===================== */
static void update_motor_speed(uint8_t step, uint32_t time_interval_us)
{
  float speed_rpm = 0;

  if (time_interval_us == 0) {
    mt_rotate_para.speed_group[speed_index] = 0;
  } else {
    // 电机每转一圈产生 12 个霍尔跳变 (6 步 × 2 跳变/步)
    // 速度 (RPM) = 60 × 1e6 / (12 × interval_us)
    speed_rpm = 60.0f * 1000000.0f / (12.0f * (float)time_interval_us);
    mt_rotate_para.speed_group[speed_index] = (int32_t)speed_rpm;
  }

  // 方向判定
  update_turn_dir(step);

  speed_index++;
  if (speed_index >= SPEED_FILTER_NUM) speed_index = 0;

  // 计算平均速度
  int32_t sum = 0;
  for (int i = 0; i < SPEED_FILTER_NUM; i++) {
    sum += mt_rotate_para.speed_group[i];
  }
  mt_rotate_para.speed = (float)sum / SPEED_FILTER_NUM;
}

/* ===================== 方向判定 (对应原 update_turn_dir) ===================== */
static void update_turn_dir(uint8_t dir_in)
{
  // 标准 120° 霍尔布置的状态序列
  static const uint8_t step_table[6] = {1, 3, 2, 6, 4, 5};
  static uint8_t num_old = 0;
  uint8_t step_loc = 0;
  int8_t dir = 1;

  for (step_loc = 0; step_loc < 6; step_loc++) {
    if (step_table[step_loc] == dir_in) break;
  }

  if (step_loc >= 6) return;  // 无效状态

  // 端点处理
  if (step_loc == 0) {
    if (num_old == 1) dir = 1;
    else if (num_old == 5) dir = -1;
  } else if (step_loc == 5) {
    if (num_old == 0) dir = 1;
    else if (num_old == 4) dir = -1;
  } else if (step_loc > num_old) {
    dir = -1;
  } else if (step_loc < num_old) {
    dir = 1;
  }

  num_old = step_loc;

  // 应用方向
  if (speed_index > 0) {
    mt_rotate_para.speed_group[speed_index - 1] *= dir;
  }
}

/* ===================== 六步换相表 (核心! 对应原 STM32 工程) =====================
 * N 沟道 MOSFET, H_PWM_L_ON 策略:
 *   - 上桥臂: PWM 调制 (LEDC 输出)
 *   - 下桥臂: 恒通 (GPIO 高电平)
 *
 * 霍尔状态 -> 导通相 对应关系 (标准 120° 霍尔表, 霍尔正转序列 1→3→2→6→4→5):
 *   case 1 (001): A+ → B-
 *   case 2 (010): B+ → C-
 *   case 3 (011): A+ → C-
 *   case 4 (100): C+ → A-
 *   case 5 (101): C+ → B-
 *   case 6 (110): B+ → A-
 *
 * 调试支持: 霍尔偏移 hall_offset (0-5, 60° 步进), 串口发 '7' 循环切换,
 * 用来解决"电机抖动不转"时换相表与电机实际相位/霍尔错位的问题。
 * ======================================================================== */

// ===== 霍尔偏移调试 (60° 步进) =====
// 电机"抖动不转"通常是换相表与霍尔/三相错开 60° 或 120°,
// 通过偏移霍尔循环逐一尝试, 找到能让电机转的那一个偏移。
static uint8_t hall_offset = 0;  // 0-5

// 霍尔状态循环顺序 (正转): 1,3,2,6,4,5
static const uint8_t hall_cycle[6] = {1, 3, 2, 6, 4, 5};

static uint8_t hall_to_idx(uint8_t s) {
  for (int i = 0; i < 6; i++) {
    if (hall_cycle[i] == s) return i;
  }
  return 0;
}

// 导通一个逻辑相位对: 上桥 high + 下桥 low (逻辑 0=A,1=B,2=C)
static void energize(uint8_t log_high, uint8_t log_low, uint8_t duty) {
  const uint8_t pwm[3] = {PWM_CH_A, PWM_CH_B, PWM_CH_C};
  const uint8_t pin[3] = {PIN_LA_CTRL, PIN_LB_CTRL, PIN_LC_CTRL};
  ledcWrite(pwm[log_high], duty);
  digitalWrite(pin[log_low], HIGH);
}

static void commutate_motor(uint8_t step)
{
  // 先关闭所有相
  ledcWrite(PWM_CH_A, 0);
  ledcWrite(PWM_CH_B, 0);
  ledcWrite(PWM_CH_C, 0);
  digitalWrite(PIN_LA_CTRL, LOW);
  digitalWrite(PIN_LB_CTRL, LOW);
  digitalWrite(PIN_LC_CTRL, LOW);

  // 根据方向选择换相表
  // (这里使用全局 bldcm_data 的方向, 由 motor_ctrl 模块设置)
  extern bldcm_data_t bldcm_data;
  uint8_t pwm_duty = current_pwm_duty;

  // 应用霍尔偏移 (60° 步进), 调试换相对齐
  uint8_t idx = hall_to_idx(step);
  step = hall_cycle[(idx + hall_offset) % 6];

  // 逻辑相位: 0=A, 1=B, 2=C
  if (bldcm_data.direction == MOTOR_FWD) {
    // 正转换相表 (标准 120° 霍尔, 磁场按 60° 平滑转动)
    switch (step) {
      case 1:  energize(0, 1, pwm_duty); break;  // A+ → B-
      case 2:  energize(1, 2, pwm_duty); break;  // B+ → C-
      case 3:  energize(0, 2, pwm_duty); break;  // A+ → C-
      case 4:  energize(2, 0, pwm_duty); break;  // C+ → A-
      case 5:  energize(2, 1, pwm_duty); break;  // C+ → B-
      case 6:  energize(1, 0, pwm_duty); break;  // B+ → A-
      default: break;  // 无效状态, 全关断
    }
  } else {
    // 反转换相表 (上表反向)
    switch (step) {
      case 1:  energize(2, 1, pwm_duty); break;  // C+ → B-
      case 2:  energize(1, 0, pwm_duty); break;  // B+ → A-
      case 3:  energize(2, 0, pwm_duty); break;  // C+ → A-
      case 4:  energize(0, 2, pwm_duty); break;  // A+ → C-
      case 5:  energize(0, 1, pwm_duty); break;  // A+ → B-
      case 6:  energize(1, 2, pwm_duty); break;  // B+ → C-
      default: break;
    }
  }
}

/* 循环切换霍尔偏移 (调试用, 串口发 '7') */
void cycle_phase_perm(void)
{
  hall_offset = (hall_offset + 1) % 6;
  Serial.printf("[OFFSET] 霍尔偏移 = %d (60° 步进)\n", hall_offset);
  commutate_motor(get_hall_state());  // 立即用新偏移换相一次
}

/* ===================== 堵转检测 (在 loop 中调用) ===================== */
bool motor_check_stall(void)
{
  hall_timeout_count++;
  if (hall_timeout_count > STALL_TIMEOUT_COUNT) {
    hall_timeout_count = 0;  // 触发后清零, 避免每 50ms 连续触发
    return true;  // 堵转
  }
  return false;
}
