/*
 * ESP32 BLDC 控制器 - 命令总线模块
 *
 * 作用: 统一接收 WiFi / BLE / 串口 / 按键 四路命令源, 全部投进同一个
 *       FreeRTOS 队列, 由主 loop 里的 cmd_bus_dispatch() 顺序取出执行。
 *       新增输入来源只需调 cmd_bus_post(), 其余地方零改动。
 */

#ifndef _CMD_BUS_H_
#define _CMD_BUS_H_

#include <stdint.h>
#include <stdbool.h>

void cmd_bus_init(void);          // 创建命令队列 (setup 里调用一次)
bool cmd_bus_post(uint8_t cmd);   // 任意任务/回调投递命令 (队列满返回 false)
void cmd_bus_dispatch(void);      // 取出并执行队列里所有命令 (loop 里调用, 非阻塞)

#endif
