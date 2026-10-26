#ifndef __AIOT_MQTT_DATA_H
#define __AIOT_MQTT_DATA_H

#ifdef __cplusplus
extern "C" {
#endif
#include "flsh_flash.h"
#include "main.h"
#include "rtthread.h"
#include "sys_config.h" /* SYS_TYPE_* 版本宏的唯一权威来源 */
#include <stdbool.h>
#include "aliot_data_types.h"   /* 物模型结构体(独立出来, 便于主机侧单元测试) */
#include "aliot_data_store.h"   /* Flash 记录区布局与迁移判定逻辑 */

/* OTA 期间置 1,Aliot_entry 检测到后挂起自己,业务 publish 暂停
 * OTA 完重启后此值自动失效 */
extern volatile uint8_t g_ota_in_progress;


/* 旧 ESP-07S 模块的固件版本宏 FIRMWARE_VERSIONS 已于 2026-10-26 删除.
   全工程只有死文件 esp7s.c 用过它, 而 esp7s.c 现在还 include 了已删除的
   aiot_mqtt_sign.h, 本来就编不过. 现固件版本一律用 OTA.h 的 CURRENT_VERSIONS. */

#define FLASH_SEVE_CONNECT_DATA_ADDR 0x08008000
#define FLASH_SEVE_USER_DATA_ADDR 0x0800C000
#define FLASH_SEVE_USER_DATA_SECTOR_SIZE 16384 // 新增：Sector 3大小：16KB
#define FLASH_SEVE_USER_DATA_END_ADDR                                          \
  (FLASH_SEVE_USER_DATA_ADDR +                                                 \
   FLASH_SEVE_USER_DATA_SECTOR_SIZE) // 新增：Sector 3结束地址
/* 记录区起点 = 用户数据区起点 + 版本头(sizeof(struct Aliot_store_header), 16 字节) */
#define FLASH_SEVE_USER_DATA_RECORD_ADDR                                        \
  (FLASH_SEVE_USER_DATA_ADDR + (uint32_t)sizeof(struct Aliot_store_header))
/* 记录区可用长度 */
#define FLASH_SEVE_USER_DATA_RECORD_SIZE                                        \
  (FLASH_SEVE_USER_DATA_SECTOR_SIZE - (uint32_t)sizeof(struct Aliot_store_header))

#define ALIOT_APP_PRIORITY 25
#define ALIOT_APP_STACK_SIZE 4096
#define ALIOT_APP_TIMESLICE 10

struct Aliot_mqtt_reception {
  char topic[256]; // topic
  char data[2048]; // 收到的数据
  int dataLength;  // json的
};

struct User_data {
  char WIFI_SSID[30];
  char WIFI_PASSWORD[30];
  char EXAMPLE_PRODUCT_KEY[60];
  char EXAMPLE_DEVICE_NAME[60];
  /* ★ device_secret 不在这里: 签名与 MQTT 连接都在网关(ESP32-S3)侧,
   *   STM32 只保留拼 topic 需要的 product_key + device_name,
   *   secret 落在 STM32 的 Flash 里就多了一个泄露点. */
  char Bootloader_fig;
};

struct OTA_data {
  long size; // 固件大小
  long
      streamId; // 通过MQTT协议下载OTA升级包时的唯一标识。仅升级包下载协议为MQTT时，包含该参数。
char version[15]; // 固件版本
  char md5[50];     // MD5校验码
  int bOffset;
  int fileLength;
  int bSize;
  uint8_t data[512];
  char json[200];
};

// extern struct MqttMessage message;

extern struct Aliot_mqtt_reception aliot_mqtt_reception; // 从阿里云收到的信息

extern struct Aliot_data aliot_data; // 阿里云数据
extern struct User_data user_data;   // 连接数据
extern struct OTA_data ota_data;     // OTA参数

uint8_t parseMqttMessage(char *mqttMessage); // 分析MQTT
void aiot_mqtt_receive(const char *topic, const uint8_t *data, uint16_t data_length);

void save_connect_data(struct User_data *user_data); // 保存连接数据
void read_connect_data(struct User_data *user_data); // 读取连接数据
rt_err_t save_aiot_data(struct Aliot_data *aliot_data);  // 保存阿里云数据(RT_EOK=成功)
/* 物模型数据落盘: is_changed = 与上次快照比较, save_now = 立即落盘 */
uint8_t aliot_data_is_changed(void);
rt_err_t aliot_data_save_now(struct Aliot_data *data);
void read_aiot_data(struct Aliot_data *aliot_data);  // 读取阿里云数据

void Aliyun_Property_Reported(const char *data); // 属性上报
void Aliyun_version_Reported(char *data);  // 固件版本上报
void Aliyun_Progress_Reported(int data);   // OTA升级进度
void Aliyun_GET_OTA_DATA(void);            // 获取OTA信息
void Aliyun_OTA_Download_Reported(long streamId, long size,
                                  long offset); // MQTT分片下载
void Aliyun_Subscribe_OTA(void);                // OTA需要订阅的 topic
void Aliyun_GET_NTP(void);                      // 获取系统时间

#ifdef __cplusplus
}
#endif

#endif /* __AIOT_MQTT_DATA_H */
