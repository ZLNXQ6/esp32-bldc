/*
 * ESP32 BLDC 控制器 - 命令总线实现
 */

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include "cmd_bus.h"

// 命令执行入口 (定义在 motor_ctrl.cpp), 即原 main.cpp 里的 process_serial_command。
extern void motor_command_dispatch(uint8_t cmd);

static QueueHandle_t s_cmd_queue = NULL;

void cmd_bus_init(void)
{
  s_cmd_queue = xQueueCreate(16, sizeof(uint8_t));
}

bool cmd_bus_post(uint8_t cmd)
{
  if (s_cmd_queue == NULL) return false;
  return xQueueSend(s_cmd_queue, &cmd, 0) == pdPASS;
}

void cmd_bus_dispatch(void)
{
  if (s_cmd_queue == NULL) return;

  uint8_t cmd;
  while (xQueueReceive(s_cmd_queue, &cmd, 0) == pdPASS) {
    motor_command_dispatch(cmd);
  }
}
