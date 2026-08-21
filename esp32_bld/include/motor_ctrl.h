/*
 * ESP32 BLDC 控制器 - 电机控制模块
 * 对应原 STM32 工程 motor_ctrl.c / motor_ctrl.h
 */

#ifndef _MOTOR_CTRL_H_
#define _MOTOR_CTRL_H_

#include "config.h"

extern bldcm_data_t bldcm_data;

void bldcm_init(void);
void set_bldcm_speed(uint16_t v);
void set_bldcm_direction(motor_dir_t dir);
motor_dir_t get_bldcm_direction(void);
void set_bldcm_enable(void);
void set_bldcm_disable(void);
void bldcm_pid_control(void);
void set_pid_bldcm_enable(void);
bool motor_is_running(void);
uint16_t motor_get_duty(void);              // 当前目标占空比
void motor_command_dispatch(uint8_t cmd);   // 执行一条电机命令 (0x01~0x06)

#endif
