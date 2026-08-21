/*
 * ESP32 BLDC 控制器 - WiFi 热点 + 网页控制模块
 *
 * 功能: 让手机连上 ESP32 自己开的热点, 用浏览器里的按钮控制电机,
 *       替代原来的串口命令和物理按键。
 *
 * 用法:
 *   1. 手机连接热点 WIFI_AP_SSID (密码 WIFI_AP_PASSWORD)
 *   2. 浏览器打开 http://<softAPIP> (默认 192.168.4.1)
 *   3. 点页面上的六个按钮, 对应原来的 0x01~0x06 命令
 */

#ifndef _WIFI_CTRL_H_
#define _WIFI_CTRL_H_

void wifi_ctrl_init(void);   // 开热点 + 启动网页服务器 (setup 里调用一次, 内部自建后台任务)

#endif
