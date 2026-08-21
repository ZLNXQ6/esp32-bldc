/*
 * ESP32 BLDC 控制器 - PID 控制模块
 * 对应原 STM32 工程 pid.c / pid.h
 *
 * 位置式 PID 算法, 与原工程完全一致
 */

#ifndef _PID_H_
#define _PID_H_

#include <Arduino.h>

typedef struct {
  float target_val;     // 目标值
  float actual_val;     // 实际值
  float err;             // 当前偏差
  float err_last;        // 上一次偏差
  float Kp, Ki, Kd;     // PID 系数
  float integral;        // 积分累计
} pid_ctrl_t;

extern pid_ctrl_t pid;

void  PID_param_init(void);
void  set_pid_target(float temp_val);
float get_pid_target(void);
void  set_p_i_d(float p, float i, float d);
float PID_realize(float actual_val);

#endif
