#ifndef __BLE_SERVICE_H
#define __BLE_SERVICE_H

#ifdef __cplusplus
extern "C" {
#endif
#include "main.h"
#include "rtthread.h"

/* ==========================================================================
 * STM32 侧的蓝牙业务处理
 *
 * 架构 (2026-10-20 确认):
 *   新板的无线模组是 ESP32-S3 (WiFi + BLE 双模), 由它承担蓝牙角色.
 *   STM32 侧不接任何蓝牙模组 —— WH-BLE105 / AI-WB2-07S 都不再使用.
 *
 *   手机 ──BLE──> ESP32-S3 ──UART1 (COBS/CRC 协议)──> STM32
 *
 * 分工:
 *   ESP32-S3 : BLE 从机、WiFi 扫描/连接、MQTT 连接, 以及把手机的载荷转发给 STM32
 *   STM32     : 业务逻辑(泵阀/状态机)、物模型属性、云端参数落盘
 *
 * 协议帧 (见 docs/stm32_esp32_protocol.md):
 *   0x40 BLE_DATA      ESP32 -> STM32  手机原始载荷
 *   0x41 BLE_STATUS    ESP32 -> STM32  BLE 连接状态
 *   0x42 CLOUD_CONFIG  ESP32 -> STM32  云端参数 JSON
 *   0x43 BLE_RESPONSE  STM32 -> ESP32  回传给手机
 *   0x44 WIFI_STATUS   ESP32 -> STM32  WiFi 连接状态
 *
 * 载荷格式:
 *   - 以 '{' 开头 视为物模型属性设置, 包装成标准信封后复用 json_analysis.c 解析
 *   - 含 "Year:"  视为手机对时, 直接写 RTC
 *   - 其余 (SSID/PASS 等) 由 ESP32-S3 自己处理连网, STM32 不重复解析
 * ========================================================================== */

int ble_service_init(void);

/* 蓝牙当前是否已连接 (0=断开, 1=已连接) */
uint8_t ble_service_is_connected(void);

/* WiFi 当前是否已连接 (0=断开, 1=已连接) */
uint8_t ble_service_wifi_connected(void);

#ifdef __cplusplus
}
#endif

#endif /* __BLE_SERVICE_H */
