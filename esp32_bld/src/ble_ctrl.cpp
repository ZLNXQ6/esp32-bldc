/*
 * ESP32 BLDC 控制器 - BLE 蓝牙控制模块
 * 对应 ble_ctrl.h
 *
 * 只用 ESP32 内核自带的 BLE 库 (core 2.x 内置 BLEDevice/Bluedroid), 不加第三方库。
 * 采用 Nordic UART Service (NUS), nRF Connect 连上后能自动识别出 UART 终端。
 */

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include "config.h"
#include "ble_ctrl.h"
#include "cmd_bus.h"

// Nordic UART Service (NUS) 标准 UUID
#define BLE_SERVICE_UUID  "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_CHAR_RX_UUID  "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"  // 手机 -> ESP32 (写)
#define BLE_CHAR_TX_UUID  "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"  // ESP32 -> 手机 (通知)

static BLEServer        *s_server   = NULL;
static BLECharacteristic *s_tx_char  = NULL;

// BLE 回调运行在独立的 Bluedroid 任务里, 不在主 loop。
// cmd_bus_post 只是入队(线程安全), 不碰电机状态; 真正执行由主 loop 的
// cmd_bus_dispatch 完成, 保持单线程无竞态。这里先前向声明 notify_ack 供回调用。
static void notify_ack(uint8_t cmd);

/* ===================== 连接状态回调 ===================== */
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *server) {
    Serial.println("[BLE] 已连接");
  }
  void onDisconnect(BLEServer *server) {
    Serial.println("[BLE] 已断开, 重新广播");
    server->startAdvertising();  // 断连后继续广播, 方便手机重连
  }
};

/* ===================== 写特征值回调 (手机发命令) ===================== */
class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *ch) {
    std::string v = ch->getValue();
    for (size_t i = 0; i < v.size(); i++) {
      uint8_t c = (uint8_t)v[i];
      uint8_t cmd = 0;
      if (c >= '1' && c <= '6') {                          // 敲 ASCII '1'~'6'
        cmd = c - '0';
      } else if (c >= CMD_STOP && c <= CMD_SPEED_DOWN) {   // 直接发 0x01~0x06
        cmd = c;
      } else {
        continue;  // 忽略其它字节 (换行/空格等)
      }
      cmd_bus_post(cmd);   // 投递到命令总线
      notify_ack(cmd);     // 回显一句 FORWARD / REVERSE 等
    }
  }
};

/* ===================== 命令 -> 回显文字 ===================== */
static const char *cmd_label(uint8_t c) {
  switch (c) {
    case CMD_STOP:       return "STOP";
    case CMD_START:      return "START";
    case CMD_FWD:        return "FORWARD";
    case CMD_REV:        return "REVERSE";
    case CMD_SPEED_UP:   return "SPEED UP";
    case CMD_SPEED_DOWN: return "SPEED DOWN";
    default:             return "?";
  }
}

static void notify_ack(uint8_t cmd) {
  if (s_tx_char == NULL) return;
  s_tx_char->setValue(std::string(cmd_label(cmd)));
  s_tx_char->notify();  // 若手机没订阅通知, 这里是空操作, 无害
}

/* ===================== 初始化 ===================== */
void ble_ctrl_init(void)
{
  BLEDevice::init(BLE_DEVICE_NAME);

  s_server = BLEDevice::createServer();
  s_server->setCallbacks(new ServerCallbacks());

  BLEService *svc = s_server->createService(BLE_SERVICE_UUID);

  // 手机写命令的特征值 (支持写 + 无响应写)
  BLECharacteristic *rx = svc->createCharacteristic(
      BLE_CHAR_RX_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new RxCallbacks());

  // ESP32 回显的特征值 (通知)
  s_tx_char = svc->createCharacteristic(
      BLE_CHAR_TX_UUID,
      BLECharacteristic::PROPERTY_NOTIFY);
  s_tx_char->addDescriptor(new BLE2902());  // 订阅通知所需的 CCCD 描述符

  svc->start();

  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(BLE_SERVICE_UUID);
  adv->start();

  Serial.printf(">> BLE 从机已启动, 设备名: %s\n", BLE_DEVICE_NAME);
  Serial.println(">> 用 nRF Connect 扫描连接后, 发 1~6 控制电机");
}
