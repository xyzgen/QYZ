#ifndef __ESP32_S3_LINK_H
#define __ESP32_S3_LINK_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "main.h"

#define ESP32_S3_LINK_PROTOCOL_VERSION 1U
#define ESP32_S3_LINK_MAX_PAYLOAD       2048U

enum esp32_s3_link_frame_type {
    ESP32_S3_LINK_HELLO = 0x01,
    /* 0x02 原本是 ESP32_S3_LINK_LINK_STATUS: 全工程从未发送过, 网关侧也没有这个帧.
     * 编号保留不复用, 防止以后有人照着协议表实现出一个单边存在的帧. */
    ESP32_S3_LINK_MQTT_PUBLISH = 0x10,
    ESP32_S3_LINK_MQTT_SUBSCRIBE = 0x11,
    ESP32_S3_LINK_MQTT_UNSUBSCRIBE = 0x12,
    ESP32_S3_LINK_NETWORK_RECONNECT = 0x13,
    ESP32_S3_LINK_MQTT_MESSAGE = 0x20,
    ESP32_S3_LINK_MQTT_EVENT = 0x21,
    ESP32_S3_LINK_PING = 0x30,
    ESP32_S3_LINK_PONG = 0x31,
    /* ---- 蓝牙 / 云端配置 (2026-10-20) ----
     * 蓝牙由 ESP32-S3 (WiFi+BLE 双模) 承担, STM32 侧不接蓝牙模组.
     * 手机经 BLE 把数据发给 ESP32-S3, 由它转发给 STM32 执行业务. */
    ESP32_S3_LINK_BLE_DATA = 0x40,      /* ESP32 -> STM32: 手机原始载荷 */
    ESP32_S3_LINK_BLE_STATUS = 0x41,    /* ESP32 -> STM32: BLE 连接状态 */
    ESP32_S3_LINK_CLOUD_CONFIG = 0x42,  /* ESP32 -> STM32: 云端参数(JSON) */
    ESP32_S3_LINK_BLE_RESPONSE = 0x43,  /* STM32 -> ESP32: 回传给手机 */
    ESP32_S3_LINK_WIFI_STATUS = 0x44    /* ESP32 -> STM32: WiFi 连接状态 */
};

enum esp32_s3_link_mqtt_event {
    ESP32_S3_LINK_MQTT_DISCONNECTED = 0,
    ESP32_S3_LINK_MQTT_CONNECTED = 1,
    ESP32_S3_LINK_MQTT_ERROR = 2
};

/* 链路状态 (BLE_STATUS / WIFI_STATUS 帧的载荷) */
enum esp32_s3_link_status {
    ESP32_S3_LINK_STATUS_OFF = 0,
    ESP32_S3_LINK_STATUS_ON = 1
};

typedef void (*esp32_s3_link_message_handler_t)(const char *topic,
                                                  const uint8_t *data,
                                                  uint16_t data_length);
typedef void (*esp32_s3_link_event_handler_t)(uint8_t event_code);
/* 手机经蓝牙下发的原始载荷 */
typedef void (*esp32_s3_link_ble_data_handler_t)(const uint8_t *data,
                                                  uint16_t data_length);
/* 云端参数 JSON: {"device_name":"..","product_key":"..","device_secret":".."} */
typedef void (*esp32_s3_link_cloud_config_handler_t)(const uint8_t *json,
                                                     uint16_t json_length);
/* BLE / WiFi 连接状态 */
typedef void (*esp32_s3_link_status_handler_t)(uint8_t which, uint8_t status);

void esp32_s3_link_start(void);
void esp32_s3_link_uart_rx_event(uint16_t size);
void esp32_s3_link_uart_error(void);
void esp32_s3_link_set_message_handler(esp32_s3_link_message_handler_t handler);
void esp32_s3_link_set_event_handler(esp32_s3_link_event_handler_t handler);
void esp32_s3_link_set_ble_data_handler(esp32_s3_link_ble_data_handler_t handler);
void esp32_s3_link_set_cloud_config_handler(esp32_s3_link_cloud_config_handler_t handler);
void esp32_s3_link_set_status_handler(esp32_s3_link_status_handler_t handler);
int esp32_s3_link_publish(const char *topic, const uint8_t *data,
                          uint16_t data_length, uint8_t qos);
int esp32_s3_link_subscribe(const char *topic, uint8_t qos);
int esp32_s3_link_unsubscribe(const char *topic);
int esp32_s3_link_request_reconnect(void);
int esp32_s3_link_request_status(void);
/* 把数据回传给手机 (经 ESP32-S3 的 BLE 透传) */
int esp32_s3_link_send_ble_response(const uint8_t *data, uint16_t length);

#ifdef __cplusplus
}
#endif

#endif /* __ESP32_S3_LINK_H */
