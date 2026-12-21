#ifndef __AI_WB2_07S_H
#define __AI_WB2_07S_H

#ifdef __cplusplus
extern "C" {
#endif

#include "../../Core/Inc/main.h"
#include "aiot_mqtt_data.h"
#include "rtthread.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ---------- Thread configuration ---------- */
#define AI_WB2_PRIORITY        12
#define AI_WB2_STACK_SIZE      4096
#define AI_WB2_TIMESLICE       10

/* ---------- Buffer / timeout ---------- */
#define AI_WB2_RX_BUF_SIZE        2048
#define AI_WB2_TX_TIMEOUT_MS      2000
#define AI_WB2_DEFAULT_TIMEOUT_MS 2000
#define AI_WB2_CONNECT_TIMEOUT_MS 10000

/* ---------- Event bit ---------- */
#define EVENT_AI_WB2_READ  (1 << 0)

/* ---------- Extern variables ---------- */
extern UART_HandleTypeDef *ai_wb2_uart;
extern uint8_t ai_wb2_rx_buff[AI_WB2_RX_BUF_SIZE];
extern struct rt_event ai_wb2_read_event;
extern rt_mq_t AI_WB2_DATA_MQ;
extern char MAC_DATA[20];

/* ---------- WiFi scan result structure ---------- */
#define MAX_SCAN_RESULTS 50

typedef struct {
    char ssid[33];       /* SSID name */
    uint8_t channel;     /* Channel number */
    char security[20];   /* Security type */
    int8_t rssi;         /* Signal strength */
    char bssid[18];      /* MAC address */
} wifi_scan_result_t;

/* ---------- WiFi (replaces initialize_esp8266_wifi) ---------- */
uint8_t ai_wb2_wifi_init(void);
uint8_t ai_wb2_wifi_scan(wifi_scan_result_t *results, uint8_t max_count);
uint8_t ai_wb2_wifi_connect_with_fallback(const char *ssid, const char *password);
int ssid_similarity(const char *ssid1, const char *ssid2);
const char *ai_wb2_get_wifi_error_reason(void);

/* ---------- MQTT (replaces esp8266_xxx) ---------- */
uint8_t ai_wb2_mqtt_init(void);
uint8_t ai_wb2_mqtt_clean(void);
void    ai_wb2_mqtt_sub(char *topic, uint8_t qos);
void    ai_wb2_mqtt_unsub(char *topic);
void    ai_wb2_mqtt_pub(char *topic, char *data, uint8_t qos);
int     ai_wb2_mqtt_pub_raw(char *topic, char *data, uint8_t qos);

/* ---------- BLE (replaces wh_ble_setup) ---------- */
void ai_wb2_ble_setup(void);
uint8_t ai_wb2_ble_send(const char *data);
uint8_t ai_wb2_ble_send_raw(const char *data);  /* AT+BLESENDRAW,无转义问题 */
/* 主机模式自动重连接口(当前从机模式不调用,留作未来切主机时启用) */
void ai_wb2_ble_setup_auto_connect(const char *mac, const char *uuid);
void ai_wb2_ble_send_wifi_status(void);
void ai_wb2_ble_send_response(void);
void ai_wb2_ble_send_wifi_error(const char *reason);
void ai_wb2_ble_send_wifi_list(void);

#ifdef __cplusplus
}
#endif

#endif /* __AI_WB2_07S_H */