/*
 * ESP32 BLDC 控制器 - WiFi 热点 + 网页控制模块
 * 对应 wifi_ctrl.h
 *
 * 只用了 ESP32 自带的 WiFi 库, 不引入第三方依赖 (lib_deps 保持空)。
 * 网页请求会解析成 0x01~0x06, 经 cmd_bus_post 投递到命令总线统一执行。
 */

#include <Arduino.h>
#include <WiFi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "config.h"
#include "wifi_ctrl.h"
#include "cmd_bus.h"

static WiFiServer server(WIFI_AP_PORT);

// 内联网页: 六个大按钮, 点一下发 GET /cmd?c=N (N = 1~6 对应 0x01~0x06)
// 用 C++ 原始字符串字面量, 内容原样存储, 不需要转义。
static const char INDEX_HTML[] = R"rawliteral(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no">
<title>BLDC 控制</title>
<style>
  * { box-sizing: border-box; }
  body {
    font-family: system-ui, -apple-system, sans-serif;
    background: #16161f; color: #eee;
    margin: 0; padding: 20px; text-align: center;
    -webkit-tap-highlight-color: transparent;
  }
  h1 { font-size: 20px; font-weight: 600; margin: 8px 0 4px; }
  .sub { font-size: 12px; color: #888; margin-bottom: 20px; }
  .grid {
    display: grid; grid-template-columns: 1fr 1fr; gap: 14px;
    max-width: 380px; margin: 0 auto;
  }
  button {
    font-size: 20px; font-weight: 600; padding: 30px 0;
    border: none; border-radius: 16px; color: #fff;
    cursor: pointer; transition: transform .05s;
  }
  button:active { transform: scale(0.95); }
  .fwd   { background: #2e9e5b; }   /* 正转 绿 */
  .rev   { background: #c96a16; }   /* 反转 橙 */
  .start { background: #2f6fd6; }   /* 启动 蓝 */
  .stop  { background: #d33a3a; }   /* 停止 红 */
  .spd   { background: #5c6270; }   /* 加减速 灰 */
</style>
</head>
<body>
  <h1>BLDC 电机控制</h1>
  <div class="sub">已连接热点, 点按钮发送命令</div>
  <div class="grid">
    <button class="fwd"   onclick="send(3)">正转</button>
    <button class="rev"   onclick="send(4)">反转</button>
    <button class="start" onclick="send(2)">启动</button>
    <button class="stop"  onclick="send(1)">停止</button>
    <button class="spd"   onclick="send(5)">加速 10%</button>
    <button class="spd"   onclick="send(6)">减速 10%</button>
  </div>
  <script>
    function send(c) { fetch('/cmd?c=' + c).catch(function(){}); }
  </script>
</body>
</html>
)rawliteral";

// 解析一个 HTTP 请求行, 返回电机命令 (1~6), 不是命令请求返回 0。
static int parse_request(WiFiClient &client)
{
  // 等请求头到达。现在跑在独立任务里, 超时可以放宽, 不再占用主循环。
  uint32_t t0 = millis();
  while (client.connected() && !client.available() && (millis() - t0) < 250) {
    vTaskDelay(pdMS_TO_TICKS(1));
  }

  String request = client.readStringUntil('\n');  // 例如 "GET /cmd?c=3 HTTP/1.1"
  request.trim();

  int cmd = 0;
  int idx = request.indexOf("GET /cmd?c=");
  if (idx >= 0) {
    cmd = request.substring(idx + 11).toInt();    // "GET /cmd?c=" 长 11 字符
  }
  return (cmd >= CMD_STOP && cmd <= CMD_SPEED_DOWN) ? cmd : 0;
}

// WiFi 后台任务 (固定 core 0): 只负责 server.available() + 读请求 + 发响应。
// 收到命令经 cmd_bus_post 投递到命令总线, 不直接动电机;
// 真正执行命令由主 loop 里的 cmd_bus_dispatch() 统一做, 保持单线程无竞态。
static void wifi_task(void *pv)
{
  Serial.printf("[WiFi] 后台任务已启动 (core %d)\n", xPortGetCoreID());

  while (1) {
    WiFiClient client = server.available();
    if (!client) {
      vTaskDelay(pdMS_TO_TICKS(10));  // 没连接时让出 CPU
      continue;
    }

    int cmd = parse_request(client);

    if (cmd != 0) {
      uint8_t c = (uint8_t)cmd;
      if (!cmd_bus_post(c)) {
        Serial.println("!! [WiFi] 命令总线已满, 丢弃本条命令");
      }
      client.print("HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\nOK");
    } else {
      // 其它任何请求 (包括打开首页 "/") 都返回按钮页面
      client.print("HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nConnection: close\r\n\r\n");
      client.print(INDEX_HTML);
    }

    client.flush();
    vTaskDelay(pdMS_TO_TICKS(1));
    client.stop();
  }
}

void wifi_ctrl_init(void)
{
  // 开热点 (softAP), 手机连 WIFI_AP_SSID, 密码 WIFI_AP_PASSWORD
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD)) {
    Serial.println("!! WiFi 热点启动失败");
    return;
  }

  server.begin();

  // 建独立任务。任务固定到 core 0, 让主 loop (默认 core 1) 专心跑电机/PID,
  // 不被网络 I/O 抢占; 收到的命令经 cmd_bus_post 投递到命令总线。
  xTaskCreatePinnedToCore(wifi_task, "wifi_ctrl", 8192, NULL, 1, NULL, 0);

  Serial.println(">> WiFi 热点已启动");
  Serial.printf(">> SSID: %s  密码: %s\n", WIFI_AP_SSID, WIFI_AP_PASSWORD);
  Serial.print(">> 手机浏览器打开: http://");
  Serial.println(WiFi.softAPIP());
}
