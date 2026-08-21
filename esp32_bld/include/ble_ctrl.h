/*
 * ESP32 BLDC 控制器 - BLE 蓝牙控制模块
 *
 * 功能: 让手机用 nRF Connect 通过 BLE 连接 ESP32, 发命令控制电机,
 *       作为 WiFi 网页控制之外的又一条命令来源。
 *
 * 用法:
 *   1. 打开 nRF Connect 扫描, 找到 BLE 广播名 BLE_DEVICE_NAME (默认 "BLDC")
 *   2. 连接后会自动识别出 "Nordic UART Service", 出现 UART 终端界面
 *   3. 发送 1~6 (ASCII) 或原始字节 0x01~0x06:
 *        1 停止  2 启动  3 正转  4 反转  5 加速10%  6 减速10%
 *   4. ESP32 会回一句 FORWARD / REVERSE 等确认
 */

#ifndef _BLE_CTRL_H_
#define _BLE_CTRL_H_

void ble_ctrl_init(void);   // 初始化 BLE 从机 + 广播 (setup 里调用一次, 命令走命令总线)

#endif
