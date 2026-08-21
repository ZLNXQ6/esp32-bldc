/*
 * ESP32 BLDC 控制器 - 电机控制模块
 * 对应原 STM32 工程 motor_ctrl.c
 */

#include "motor_ctrl.h"
#include "motor_tim.h"
#include "pid.h"

bldcm_data_t bldcm_data;

// 电机运行状态标志 (区别于 is_enable, is_enable 只表示 PID 是否启用)
static bool s_motor_running = false;

void bldcm_init(void)
{
  motor_tim_init();   // 电机 PWM 与霍尔接口初始化
}

void set_bldcm_speed(uint16_t v)
{
  if (v > PWM_MAX_DUTY) v = PWM_MAX_DUTY;
  bldcm_data.dutyfactor = v;
  set_pwm_pulse(v);
}

void set_bldcm_direction(motor_dir_t dir)
{
  bldcm_data.direction = dir;
}

motor_dir_t get_bldcm_direction(void)
{
  return bldcm_data.direction;
}

// 使能电机 (开环模式, 不启用 PID)
void set_bldcm_enable(void)
{
  bldcm_data.is_enable = 0;
#if DEBUG_MODE
  // 诊断: 打印启动瞬间的霍尔状态(hex)、占空比、方向
  Serial.printf(">> [DIAG] hall=0x%02X duty=%d dir=%d\n",
                get_hall_state(), bldcm_data.dutyfactor, bldcm_data.direction);
#endif
  hall_enable();
  s_motor_running = true;
}

// 使能电机 (闭环模式, 启用 PID)
void set_pid_bldcm_enable(void)
{
  bldcm_data.is_enable = 1;
  hall_enable();
  s_motor_running = true;
}

void set_bldcm_disable(void)
{
  s_motor_running = false;
  hall_disable();
  stop_pwm_output();
}

bool motor_is_running(void)
{
  return s_motor_running;
}

// PID 闭环控制 (在定时器中断或 loop 中周期调用)
void bldcm_pid_control(void)
{
  int32_t speed_actual = (int32_t)get_motor_speed();

  if (bldcm_data.is_enable) {
    float cont_val = PID_realize((float)speed_actual);

    if (cont_val < 0) {
      cont_val = -cont_val;
      bldcm_data.direction = MOTOR_REV;
    } else {
      bldcm_data.direction = MOTOR_FWD;
    }

    if (cont_val > PWM_PERIOD_COUNT) cont_val = PWM_PERIOD_COUNT;
    set_bldcm_speed((uint16_t)cont_val);

#if DEBUG_MODE
    Serial.printf("actl:%d tgt:%.0f ctrl:%.0f\n",
                  speed_actual, get_pid_target(), cont_val);
#endif
  }
}

// 当前目标占空比 (速度), 由 motor_command_dispatch 增/减, 或外部 set_bldcm_speed 设定
uint16_t motor_get_duty(void)
{
  return bldcm_data.dutyfactor;
}

// 电机命令统一入口: 0x01~0x06 (原 main.cpp 的 process_serial_command)。
// WiFi / BLE / 串口 / 按键 四路命令源都通过 cmd_bus 汇到这里执行。
void motor_command_dispatch(uint8_t cmd)
{
  static int is_run_flag = 0;

  switch (cmd) {
    case CMD_STOP:    // 0x01 停止
      set_bldcm_disable();
      Serial.println(">> Motor STOP");
      break;

    case CMD_START:   // 0x02 启动
      set_bldcm_enable();
      Serial.println(">> Motor START");
      break;

    case CMD_FWD:      // 0x03 正转
      set_bldcm_disable();
      delay(10);
      set_bldcm_direction(MOTOR_FWD);
      delay(10);
      set_bldcm_enable();
      Serial.println(">> Motor FORWARD");
      break;

    case CMD_REV:      // 0x04 反转
      set_bldcm_disable();
      delay(10);
      set_bldcm_direction(MOTOR_REV);
      delay(10);
      set_bldcm_enable();
      Serial.println(">> Motor REVERSE");
      break;

    case CMD_SPEED_UP: {   // 0x05 加速 10%
      uint16_t duty = motor_get_duty();
      if (duty == 0) is_run_flag = 1;
      duty += PWM_MAX_DUTY / 10;
      if (duty > PWM_MAX_DUTY) duty = PWM_MAX_DUTY;
      set_bldcm_speed(duty);
      if (is_run_flag) {
        set_bldcm_enable();
        is_run_flag = 0;
      }
      Serial.printf(">> Speed UP: %d/%d (%.1f%%)\n",
                    duty, PWM_MAX_DUTY, (float)duty / PWM_MAX_DUTY * 100);
      break;
    }

    case CMD_SPEED_DOWN: { // 0x06 减速 10%
      uint16_t duty = motor_get_duty();
      if (duty < PWM_MAX_DUTY / 10) duty = 0;
      else duty -= PWM_MAX_DUTY / 10;
      set_bldcm_speed(duty);
      Serial.printf(">> Speed DOWN: %d/%d (%.1f%%)\n",
                    duty, PWM_MAX_DUTY, (float)duty / PWM_MAX_DUTY * 100);
      break;
    }

    default:
      break;
  }
}
