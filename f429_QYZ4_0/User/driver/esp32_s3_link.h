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
    /* ★ 0x14 云端上报(2026-10-30): STM32 只说"发什么", **topic 和信封由网关拼**.
     *   载荷 = [kind:1][payload:0..2047]. 见 enum esp32_s3_link_report_kind.
     *   为什么这样分: product key / device name 的权威副本在网关(ESP32-S3)那边,
     *   STM32 这份 Flash 记录可能是旧的甚至结构体布局不兼容 -> 拼出畸形 topic,
     *   snprintf 静默截断 -> 上报全被丢掉(2026-10-30 实机故障). */
    ESP32_S3_LINK_MQTT_REPORT = 0x14,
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

/* ★ 云端上报种类(2026-10-30): 与网关侧 enum link_report_kind 一一对应.
 *   每种对应一个"云端 topic + 信封", 由网关拼好再发布; STM32 只提供内容. */
enum esp32_s3_link_report_kind {
    ESP32_S3_LINK_REPORT_PROPERTY = 1,     /* 物模型属性上报(载荷=params JSON) */
    ESP32_S3_LINK_REPORT_VERSION = 2,      /* 固件版本上报(载荷=版本号) */
    ESP32_S3_LINK_REPORT_OTA_PROGRESS = 3, /* OTA 进度(载荷=step) */
    ESP32_S3_LINK_REPORT_OTA_GET = 4,      /* 请求 OTA 升级包(无载荷) */
    ESP32_S3_LINK_REPORT_OTA_DOWNLOAD = 5, /* 请求下载分片(载荷=fileInfo JSON) */
    ESP32_S3_LINK_REPORT_NTP = 6           /* 请求 NTP 时间(无载荷) */
};

/* ★ 链路启动状态(2026-10-30): 开机那一次的失败原因最容易错过,
 *   所以把状态码一直留着, 由 net_work 的 30 秒状态行带出来. */
enum esp32_s3_link_start_state {
    ESP32_S3_LINK_START_NONE = 0,         /* 还没尝试过 */
    ESP32_S3_LINK_START_BUSY = 1,         /* 正在尝试 */
    ESP32_S3_LINK_START_FAIL_MUTEX = 2,   /* 互斥量分配失败(通常是堆还没就绪) */
    ESP32_S3_LINK_START_FAIL_RX = 3,      /* UART7 接收启动失败 */
    ESP32_S3_LINK_START_FAIL_THREAD = 4,  /* 链路线程创建失败 */
    ESP32_S3_LINK_START_READY = 5         /* 就绪 */
};

/* 链路运行状态快照: 全部塞进一行状态行, 现场不用再翻开机日志 */
typedef struct {
    uint8_t  start_state;   /* enum esp32_s3_link_start_state */
    uint8_t  running;       /* 链路线程是否已创建 */
    uint32_t rx_bytes;      /* UART7 收到的原始字节数 */
    uint32_t rx_frames;     /* 校验通过的帧数 */
    uint32_t rx_bad;        /* 校验失败的帧数 */
    uint32_t tx_ok;         /* 发送成功次数 */
    uint32_t tx_fail;       /* 发送失败次数 */
    uint32_t uart_err;      /* UART7 错误次数 */
} esp32_s3_link_stats_t;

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
/* ★ 链路是否就绪; 未就绪时调用 esp32_s3_link_start() 可以重试(自愈用) */
uint8_t esp32_s3_link_is_ready(void);
/* 取链路状态快照(供状态行一次性打印所有判据) */
void esp32_s3_link_get_stats(esp32_s3_link_stats_t *stats);
void esp32_s3_link_uart_rx_event(uint16_t size);
void esp32_s3_link_uart_error(void);
void esp32_s3_link_set_message_handler(esp32_s3_link_message_handler_t handler);
void esp32_s3_link_set_event_handler(esp32_s3_link_event_handler_t handler);
void esp32_s3_link_set_ble_data_handler(esp32_s3_link_ble_data_handler_t handler);
void esp32_s3_link_set_cloud_config_handler(esp32_s3_link_cloud_config_handler_t handler);
void esp32_s3_link_set_status_handler(esp32_s3_link_status_handler_t handler);
int esp32_s3_link_publish(const char *topic, const uint8_t *data,
                          uint16_t data_length, uint8_t qos);
/* ★ 云端上报(2026-10-30): 只给内容, topic/信封由网关拼.
 *   见 enum esp32_s3_link_report_kind */
int esp32_s3_link_report(uint8_t kind, const char *payload, uint16_t length);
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
