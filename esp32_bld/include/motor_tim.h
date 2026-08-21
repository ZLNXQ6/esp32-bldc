/*
 * ESP32 BLDC 控制器 - 电机 PWM 与换相模块
 * 对应原 STM32 工程 motor_tim.c / motor_tim.h
 *
 * 核心差异:
 * 1. STM32 用 TIM1 高级定时器 + 互补 PWM, ESP32 用 LEDC PWM + 普通 GPIO
 * 2. STM32 用 TIM4 异或模式读霍尔, ESP32 用 GPIO 中断 + 软件异或
 * 3. STM32 用 HAL_TIM_GenerateEvent 同步换相, ESP32 直接写寄存器
 */

#ifndef _MOTOR_TIM_H_
#define _MOTOR_TIM_H_

#include "config.h"

// 电机旋转参数 (对应原 motor_tim.c 的 mt_rotate_para)
extern motor_rotate_t mt_rotate_para;

// 初始化电机 PWM 与霍尔接口
void motor_tim_init(void);

// 设置 PWM 占空比 (对应原 set_pwm_pulse)
void set_pwm_pulse(uint16_t pulse);

// 停止 PWM 输出 (对应原 stop_pwm_output)
void stop_pwm_output(void);

// 获取电机转速 (对应原 get_motor_speed)
float get_motor_speed(void);

// 使能/禁用霍尔传感器接口 (对应原 hall_enable / hall_disable)
void hall_enable(void);
void hall_disable(void);

// 获取当前霍尔状态 (对应原 get_hall_state)
uint8_t get_hall_state(void);

// 堵转检测 (在 loop 中调用)
bool motor_check_stall(void);

// 处理霍尔中断产生的转速事件 (在 loop 中调用, 把浮点运算移出中断)
void motor_tim_process_hall_event(void);

// 循环切换霍尔偏移 (调试换相表用, 串口发 '7', 60° 步进)
void cycle_phase_perm(void);

#endif /* _MOTOR_TIM_H_ */
