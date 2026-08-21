/*
 * ESP32 BLDC 控制器 - PID 控制模块
 * 对应原 STM32 工程 pid.c
 */

#include "pid.h"

pid_ctrl_t pid;

void PID_param_init(void)
{
  pid.target_val = 0.0;
  pid.actual_val = 0.0;
  pid.err        = 0.0;
  pid.err_last   = 0.0;
  pid.integral   = 0.0;

  // 与原 STM32 工程相同的 PID 参数
  pid.Kp = 0.07;
  pid.Ki = 0.03;
  pid.Kd = 0.0;
}

void set_pid_target(float temp_val)
{
  pid.target_val = temp_val;
}

float get_pid_target(void)
{
  return pid.target_val;
}

void set_p_i_d(float p, float i, float d)
{
  pid.Kp = p;
  pid.Ki = i;
  pid.Kd = d;
}

float PID_realize(float actual_val)
{
  pid.err = pid.target_val - actual_val;
  pid.integral += pid.err;

  // 抗积分饱和: 限制积分项范围
  if (pid.integral > 5000)  pid.integral = 5000;
  if (pid.integral < -5000) pid.integral = -5000;

  pid.actual_val = pid.Kp * pid.err
                 + pid.Ki * pid.integral
                 + pid.Kd * (pid.err - pid.err_last);

  pid.err_last = pid.err;
  return pid.actual_val;
}
