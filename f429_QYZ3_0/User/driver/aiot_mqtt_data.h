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

/* OTA 期间置 1,Aliot_entry 检测到后挂起自己,业务 publish 暂停
 * OTA 完重启后此值自动失效 */
extern volatile uint8_t g_ota_in_progress;


#define FIRMWARE_VERSIONS "1.0.0"

/* 喂食期间停循环泵的时间上限(秒)：云端下发时裁剪，固件内部再兜一次 */
#define FEED_PAUSE_TIME_MAX_SEC (60U * 60U)

#define FLASH_SEVE_CONNECT_DATA_ADDR 0x08008000
#define FLASH_SEVE_USER_DATA_ADDR 0x0800C000
#define FLASH_SEVE_USER_DATA_SECTOR_SIZE 16384 // 新增：Sector 3大小：16KB
#define FLASH_SEVE_USER_DATA_END_ADDR                                          \
  (FLASH_SEVE_USER_DATA_ADDR +                                                 \
   FLASH_SEVE_USER_DATA_SECTOR_SIZE) // 新增：Sector 3结束地址
#define MAX_ALIOT_DATA_COUNT                                                   \
  ((FLASH_SEVE_USER_DATA_SECTOR_SIZE) /                                        \
   sizeof(struct Aliot_data)) // 新增：最大存储数量

#define ALIOT_APP_PRIORITY 25
#define ALIOT_APP_STACK_SIZE 4096
#define ALIOT_APP_TIMESLICE 10

struct Aliot_mqtt_reception {
  char topic[256]; // topic
  char data[2048]; // 收到的数据
  int dataLength;  // json的
};

// 杀菌的数据
struct Germicidal_Data {
  uint8_t Germicidal_lamp; // 杀菌灯总开关
  uint8_t days_mask;       // 杀菌灯日期策略
  uint32_t time_param_1;   // 杀菌灯时间策略1
  uint32_t time_param_2;   // 杀菌灯时间策略2
  uint32_t time_param_3;   // 杀菌灯时间策略3
  uint32_t time_param_4;   // 杀菌灯时间策略4
  uint32_t time_param_5;   // 杀菌灯时间策略5
};

//喂食的数据
struct Feed_Data{				
	uint8_t Feed;		        //喂食总开关
	uint8_t days_mask;				//喂食日期策略
	uint32_t time_param_1;			//喂食时间策略1
	uint32_t time_param_2;			//喂食时间策略2
	uint32_t time_param_3;			//喂食时间策略3
	uint32_t time_param_4;			//喂食时间策略4
	uint32_t time_param_5;			//喂食时间策略5
};

// Temp5的数据
struct Temp5_Data {
  uint8_t Temp5;         // Temp5总开关
  uint8_t days_mask;     // Temp5日期策略
  uint32_t time_param_1; // Temp5时间策略1
  uint32_t time_param_2; // Temp5时间策略2
  uint32_t time_param_3; // Temp5时间策略3
  uint32_t time_param_4; // Temp5时间策略4
  uint32_t time_param_5; // Temp5时间策略5
};

// Temp6的数据
struct Temp6_Data {
  uint8_t Temp6;         // Temp6总开关
  uint8_t days_mask;     // Temp6日期策略
  uint32_t time_param_1; // Temp6时间策略1
  uint32_t time_param_2; // Temp6时间策略2
  uint32_t time_param_3; // Temp6时间策略3
  uint32_t time_param_4; // Temp6时间策略4
  uint32_t time_param_5; // Temp6时间策略5
};
// Temp7的数据
struct Temp7_Data {
  uint8_t Temp7;         // Temp6总开关
  uint8_t days_mask;     // Temp6日期策略
  uint32_t time_param_1; // Temp6时间策略1
  uint32_t time_param_2; // Temp6时间策略2
  uint32_t time_param_3; // Temp6时间策略3
  uint32_t time_param_4; // Temp6时间策略4
  uint32_t time_param_5; // Temp6时间策略5
};
// 换水数据
struct Change_Water_Data {
  uint8_t ChangeWater;            // 换水总开关
  uint32_t One_Change_Water_Time; // 单次换水时间
};
// 反冲数据
struct Rinse_Data {
  uint8_t RinsePump;       // 反冲洗总开关
  uint32_t One_Rinse_Time; // 单次冲洗时间
  uint32_t interval_Time; // 自动反冲洗间隔时间（秒），B/C分支使用
  uint32_t Rinse_Time; // 手动反冲洗运行时间（秒），B/C分支使用
};
// LED2数据
struct LED2_Data {
  uint8_t LED2;                  // LED2总开关
  uint32_t pwm_light_data;       // LED2自定义数据
  uint32_t pwm_light_coordinate; // LED2自定义颜色坐标
  uint8_t days_mask;             // LED日期策略
  uint32_t time_param_1;         // LED时间策略1
  uint32_t time_param_2;         // LED时间策略2
  uint32_t time_param_3;         // LED时间策略3
  uint32_t time_param_4;         // LED时间策略4
  uint32_t time_param_5;         // LED时间策略5
};

// LED2数据
struct LED1_Data {
  uint8_t LED1;          // LED2总开关
  uint8_t days_mask;     // LED日期策略
  uint32_t time_param_1; // LED时间策略1
  uint32_t time_param_2; // LED时间策略2
  uint32_t time_param_3; // LED时间策略3
  uint32_t time_param_4; // LED时间策略4
  uint32_t time_param_5; // LED时间策略5
};

// 循环泵数据
struct CirculationPump_Data {
  uint8_t CirculationPump; // 循环泵总开关
  uint8_t Pump_gear;       // 循环泵挡位
  uint8_t days_mask;       // 循环泵日期策略
  uint32_t time_param_1;   // 循环泵时间策略1
  uint32_t time_param_2;   // 循环泵时间策略2
  uint32_t time_param_3;   // 循环泵时间策略3
  uint32_t time_param_4;   // 循环泵时间策略4
  uint32_t time_param_5;   // 循环泵时间策略5
};

// 造浪泵数据
struct WavePump_Data {
  uint8_t WavePump;      // 造浪泵总开关
  uint8_t wave_gear;     // 造浪泵挡位
  uint8_t days_mask;     // 造浪泵日期策略
  uint32_t time_param_1; // 造浪泵时间策略1
  uint32_t time_param_2; // 造浪泵时间策略2
  uint32_t time_param_3; // 造浪泵时间策略3
  uint32_t time_param_4; // 造浪泵时间策略4
  uint32_t time_param_5; // 造浪泵时间策略5
};

struct Aliot_data {
  long long serverSendTime;                    // 阿里云时间戳
  uint8_t WorkMode;                            // 工作模式
  struct Germicidal_Data Germicidal;           // 杀菌灯
  struct Temp5_Data Temp5;                     // Temp5
  struct Temp6_Data Temp6;                     // Temp6
  struct Temp7_Data Temp7;                     // Temp6
  struct Change_Water_Data Change_Water;       // 换水
  struct Rinse_Data Rinse;                     // 反冲
  struct LED2_Data LED2;                       // LED2
  struct LED1_Data LED1;                       // LED1
  struct CirculationPump_Data CirculationPump; // 循环泵
  struct WavePump_Data WavePump;               // 造浪泵
  uint8_t DrainageCmd; // 排污命令（0=无动作, 1=关循环泵+关回水阀,
                       // 2=开强排阀+5s后开排污泵）
  bool Filter_water; // 是否根据过滤仓来开始造浪泵档位
  bool Lack_water;   // 是否根据清水仓来开启水泵
  uint8_t FishType;
  float TargetPH;
  /* ===== 末尾追加字段（兼容旧Flash：旧数据此处为0xFF，由read_aiot_data做兜底默认值） ===== */
  int TargetDO;         // 目标溶解氧
  int TargetTemperature;// 目标温度
  float Targetnitrite;  // 目标亚硝酸盐
  int Targetsalinity;   // 目标盐度
	uint8_t Once_Rinse;      // 一次性冲洗（只开冲洗泵，不开排污、不关循环泵），App 点击即触发一次
};

/* 喂食是运行态数据: 单独存放, 不进 Aliot_data。
 * 原因1: 喂食开关只做上报, 不落 Flash(重启后不续上喂食);
 * 原因2: 不改 sizeof(struct Aliot_data), Flash 记录步进保持与现场固件一致(272 字节),
 *         否则旧记录错位, 开机读回的是垃圾配置。 */
struct Feed_Runtime {
	struct Feed_Data Feed;      // 喂食开关 + 日程(运行态)
	uint32_t FeedPauseTime;      // 喂食期间停循环泵的时间(秒)，0=用默认值600
};

struct User_data {
  char WIFI_SSID[30];
  char WIFI_PASSWORD[30];
  char EXAMPLE_PRODUCT_KEY[60];
  char EXAMPLE_DEVICE_NAME[60];
  char EXAMPLE_DEVICE_SECRET[60];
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
extern struct Feed_Runtime g_feed;   // 喂食运行态数据(不落Flash)
extern struct User_data user_data;   // 连接数据
extern struct OTA_data ota_data;     // OTA参数

uint8_t parseMqttMessage(char *mqttMessage); // 分析MQTT

void save_connect_data(struct User_data *user_data); // 保存连接数据
void read_connect_data(struct User_data *user_data); // 读取连接数据
void save_aiot_data(struct Aliot_data *aliot_data);  // 保存阿里云数据
void read_aiot_data(struct Aliot_data *aliot_data);  // 读取阿里云数据

void Aliyun_Property_Reported(char *data); // 属性上报
void Aliyun_version_Reported(char *data);  // 固件版本上报
void Aliyun_Progress_Reported(int data);   // OTA升级进度
void Aliyun_GET_OTA_DATA(void);            // 获取OTA信息
void Aliot_MQTT_FlushQueue(void);          // 清空MQTT上报队列(重连时丢弃积压消息)
void Aliyun_OTA_Download_Reported(long streamId, long size,
                                  long offset); // MQTT分片下载
void Aliyun_Subscribe_OTA(void);                // OTA需要订阅的 topic
void Aliyun_GET_NTP(void);                      // 获取系统时间

#ifdef __cplusplus
}
#endif

#endif /* __AIOT_MQTT_DATA_H */