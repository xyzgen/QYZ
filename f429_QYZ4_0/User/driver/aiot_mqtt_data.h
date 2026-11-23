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

/* ★ 25 -> 18 (2026-10-30): 发布线程的优先级原来**低于**它的生产者
 *   (DC_CURRENT 20 / 各种业务线程 20) -> 队列一满 rt_mq_send 阻塞,
 *   生产者反过来卡在发布上, 电流等上报被拖住. 消费者不该低于生产者. */
#define ALIOT_APP_PRIORITY 18
#define ALIOT_APP_STACK_SIZE 4096
#define ALIOT_APP_TIMESLICE 10

struct Aliot_mqtt_reception {
  char topic[256]; // topic
  char data[2048]; // 收到的数据
  int dataLength;  // json的
};

/* ★ DC 电流每路零点标定(2026-11-03)
 *
 *   背景: INA180A2 在 **24V 共模**下的失调/CMRR 误差, 折算到 5 mΩ 分流 =
 *   每路一点点"底噪电流"。实测(输出打开、端子不接负载):
 *       DC8 ≈ 3 码 / 其它路 ≈ 4 码  ← 每颗器件离散, 各路"起步"不一样
 *   逐路标定后基线拉平, 小电流读数不再被偏置抬高。
 *   ⚠ 之前记录的"DC7 0.28 A / DC4 0.14 A"是**接上负载**时的读数,
 *     不是空载零点 —— 别把它当成失调造成的假电流(根因尚未坐实)。
 *
 *   ⚠ 为什么放在 User_data 里, 而不是策略区(扇区3):
 *     策略区的版本头校验 sizeof(struct Aliot_data), **加字段就整区作废**
 *     -> 用户的加热棒/杀菌灯/水泵策略会被清掉(见 aliot_data_store.h 顶部)。
 *     而 User_data 与配网数据是**同一次写入**(save_connect_data 写整个结构体),
 *     零点与配网原子更新, 改配网/OTA 也不会把零点弄丢。
 *   ⚠ 老设备上这个结构体后面是空白(0xFF) -> 用 magic 判"未标定"。
 *   ⚠ 零点随温度漂移(共模误差随温度变), 标定要在**工作温度**下做。 */
#define DC_ZERO_CALIB_SLOTS 9U
#define DC_ZERO_CALIB_MAGIC 0xDCC0U

struct User_data {
  char WIFI_SSID[30];
  char WIFI_PASSWORD[30];
  char EXAMPLE_PRODUCT_KEY[60];
  char EXAMPLE_DEVICE_NAME[60];
  /* ★★★ 2026-11-03: 这 60 字节**必须保留** —— 它是 bootloader 里
   *   `struct User_data` 的 EXAMPLE_DEVICE_SECRET 字段。
   *
   *   App 侧确实已经不用 device_secret 了(签名与 MQTT 连接都在 ESP32 网关侧),
   *   但**不能删掉这个字段**: 删了之后 `Bootloader_fig` 在 Flash 里的偏移
   *   从 240 变成 180, 而 bootloader(现场无法 OTA、只能 ST-Link 换)是按 240
   *   读的 —— 结果就是 OTA 下载完、进度也报完了, 重启后 bootloader 读到标志=0,
   *   **压根不搬运**, 设备继续跑旧固件, 版本号永远不变。
   *
   *   2026-11-03 现场"OTA 两次版本没变"就是这个原因: 下载和落盘都对,
   *   断点只在"重启后的搬运"。
   *
   *   字段值不再使用, 只作布局占位: **不要删、不要挪位置**。
   *   不变量由 tools/check_boot_flag_layout.py 盯住。 */
  char EXAMPLE_DEVICE_SECRET[60];   /* 布局占位, 勿删(见上) */
  char Bootloader_fig;
  /* DC 电流每路零点(INA180 输出 mV) + 标定有效标志 */
  uint16_t dc_zero_mv[DC_ZERO_CALIB_SLOTS];
  uint16_t dc_zero_magic;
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
/* ★ 连接数据是否已从 Flash 读进 RAM(read_connect_data 置 1)。
 *   往 User_data 写东西并落盘前必须检查它, 否则会把没读出来的 user_data
 *   写回 Flash, 把 SSID/密码/product key 一起抹掉。 */
extern volatile uint8_t g_connect_data_ready;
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
/* 长文本分块打印: 控制台缓冲装不下时会被静默截断, 走这个函数保证日志完整 */
void aiot_print_long(const char *tag, const char *text);
void Aliyun_version_Reported(char *data);  // 固件版本上报
void Aliyun_Progress_Reported(int data);   // OTA升级进度
void Aliyun_GET_OTA_DATA(void);            // 获取OTA信息
void Aliyun_OTA_Download_Reported(long streamId, long size,
                                  long offset); // MQTT分片下载
void Aliyun_Subscribe_OTA(void);                // OTA需要订阅的 topic
void Aliyun_Subscribe_Downlink(void);            // 只订阅下行 topic(周期重订阅自愈用)
void Aliyun_GET_NTP(void);                      // 获取系统时间

#ifdef __cplusplus
}
#endif

#endif /* __AIOT_MQTT_DATA_H */
