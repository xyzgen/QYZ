#include "aiot_mqtt_data.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "esp32_s3_link.h"
#include "json_analysis.h"
#include "net_work.h"

/* OTA 标志:1=OTA 进行中,业务 publish 暂停
 * OTA 完系统重启,此值自动失效,无需主动清 */
volatile uint8_t g_ota_in_progress = 0;

/* ★ topic 里的产品键/设备名都是运行时值:
   网关(ESP32-S3)用 BLE 下发的三元组连阿里云, 并把**设备标识**同步过来;
   这里只拼 topic, 不再持有 secret. 第一个 %%s = product_key, 第二个 %%s = device_name */
#define MQTT_PROPERTY           		"/sys/%s/%s/thing/event/property/post"		//设备属性上报
#define MQTT_OTA_VERSION_REPORT			"/ota/device/inform/%s/%s"					//设备版本上报
#define MQTT_OTA_PROGRESS					"/ota/device/progress/%s/%s"				//OTA升级进度上报
#define MQTT_OTA_MESSAGE					"/sys/%s/%s/thing/ota/firmware/get"		//设备请求OTA升级包信息
#define MQTT_OTA_DOWNLOAD					"/sys/%s/%s/thing/file/download"			//设备请求下载文件分片
#define MQTT_GET_NTP						"/ext/ntp/%s/%s/request"					//获取系统时间

struct Aliot_mqtt_reception aliot_mqtt_reception;

struct Aliot_data aliot_data;

/* 上次成功落盘的快照.
 * 放在这里(而不是 Local_Save.c)是因为解析线程也要用它:
 * 解析线程同步落盘后必须同步更新快照, 否则 Local_Save 会把同一次变化再写一遍,
 * 白白多消耗一个 Flash 槽位(等于把擦除周期减半). */
static struct Aliot_data aliot_data_saved;

/* 写完读回校验用的缓冲(只在 Flash 互斥量保护下使用) */
static uint8_t s_flash_verify_buf[ALIOT_STORE_MAX_RECORD_SIZE];

/* Flash 写互斥: 解析线程(回执前落盘)与 Local_Save 线程可能同时写 */
static rt_mutex_t s_flash_lock = RT_NULL;



struct User_data user_data;

struct OTA_data ota_data;

rt_mq_t Aliot_DATA_MQ;

void aiot_mqtt_receive(const char *topic, const uint8_t *data, uint16_t data_length)
{
	uint16_t copy_length;

	if (topic == RT_NULL || data == RT_NULL || data_length == 0U) {
		return;
	}
	accepted_flag = 1U;
	strncpy(aliot_mqtt_reception.topic, topic, sizeof(aliot_mqtt_reception.topic) - 1U);
	aliot_mqtt_reception.topic[sizeof(aliot_mqtt_reception.topic) - 1U] = '\0';
	aliot_mqtt_reception.dataLength = data_length;

	if (strstr(topic, "/ota/device/upgrade") || strstr(topic, "/thing/ota/firmware/get_reply")) {
		copy_length = data_length < sizeof(aliot_mqtt_reception.data) - 1U ? data_length : sizeof(aliot_mqtt_reception.data) - 1U;
		memcpy(aliot_mqtt_reception.data, data, copy_length);
		aliot_mqtt_reception.data[copy_length] = '\0';
		rt_event_send(&json_analysis_event, EVENT_JSON_OTA);
		return;
	}
	if (strstr(topic, "/thing/service/property/set") || strstr(topic, "/ext/ntp/")) {
		copy_length = data_length < sizeof(aliot_mqtt_reception.data) - 1U ? data_length : sizeof(aliot_mqtt_reception.data) - 1U;
		memcpy(aliot_mqtt_reception.data, data, copy_length);
		aliot_mqtt_reception.data[copy_length] = '\0';
		rt_event_send(&json_analysis_event, EVENT_JSON_ANNLAYSIS);
		return;
	}
	if (strstr(topic, "/thing/file/download_reply") && data_length >= 2U) {
		uint16_t json_length = ((uint16_t)data[0] << 8) | data[1];
		if ((uint32_t)json_length + 2U > data_length || json_length >= sizeof(ota_data.json)) {
			rt_kprintf("[MQTT] OTA frame rejected\r\n");
			return;
		}
		copy_length = (uint16_t)(data_length - json_length - 2U);
		if (copy_length > sizeof(ota_data.data)) {
			rt_kprintf("[MQTT] OTA payload too large\r\n");
			return;
		}
		memset(ota_data.json, 0, sizeof(ota_data.json));
		memset(ota_data.data, 0, sizeof(ota_data.data));
		memcpy(ota_data.json, &data[2], json_length);
		memcpy(ota_data.data, &data[2U + json_length], copy_length);
		rt_event_send(&json_analysis_event, EVENT_JSON_OTA_DOWNLOAD);
	}
}

// 函数用于解析MQTT消息
uint8_t parseMqttMessage(char* mqttMessage) {

/* 尝试解析 Ai-WB2-07S 格式: +EVENT:MQTT_SUB,<topic>,<len>,<data> */
    char *topic_start = NULL;
    char *len_start = NULL;
    char *data_start = NULL;
    
    if (strstr(mqttMessage, "+EVENT:MQTT_SUB,")) {
/* 格式: +EVENT:MQTT_SUB,<topic>,<len>,<data> */
        topic_start = mqttMessage + strlen("+EVENT:MQTT_SUB,");
/* topic 后面是逗号 */
        char *topic_end = strchr(topic_start, ',');
        if (topic_end) {
            int topic_len = topic_end - topic_start;
            if (topic_len > 0 && topic_len < sizeof(aliot_mqtt_reception.topic)) {
                memcpy(aliot_mqtt_reception.topic, topic_start, topic_len);
                aliot_mqtt_reception.topic[topic_len] = '\0';
                
/* 跳过 topic 后的逗号,找 len */
                len_start = topic_end + 1;
                aliot_mqtt_reception.dataLength = atoi(len_start);
                
/* 找 len 后的逗号,后面是 data */
                char *len_end = strchr(len_start, ',');
                if (len_end) {
                    data_start = len_end + 1;
                }
            }
        }
        
        rt_kprintf("\r\n\r\naliot_mqtt_reception.topic = %s\r\n\r\n", aliot_mqtt_reception.topic);
        
/* 处理 OTA 相关消息 */
        if(strstr(aliot_mqtt_reception.topic,"/ota/device/upgrade") || strstr(aliot_mqtt_reception.topic,"/thing/ota/firmware/get_reply")){
            const char* dataStart = strchr(mqttMessage, '{');
            if (dataStart) {
                strncpy(aliot_mqtt_reception.data, dataStart, aliot_mqtt_reception.dataLength);
                aliot_mqtt_reception.data[aliot_mqtt_reception.dataLength] = '\0';
                rt_kprintf("\r\n\r\n\r\n^^^^^^^^^^^^^^^^^^^^^^^^\r\n\r\n\r\n");
                rt_kprintf("%s\r\n", aliot_mqtt_reception.data);
                rt_kprintf("^^^^^^^^^^^^^^^^^^^^^^^^\r\n\r\n\r\n");
                rt_event_send(&json_analysis_event, EVENT_JSON_OTA);
                return 1;
            }
        }
/* 处理物模型和时间消息 */
        else if(strstr(aliot_mqtt_reception.topic, "/thing/service/property/set") || strstr(aliot_mqtt_reception.topic, "/ext/ntp/")){
            const char* dataStart = strchr(mqttMessage, '{');
            if (dataStart) {
                strncpy(aliot_mqtt_reception.data, dataStart, aliot_mqtt_reception.dataLength);
                aliot_mqtt_reception.data[aliot_mqtt_reception.dataLength] = '\0';
//                rt_kprintf("\r\n\r\n\r\n@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@\r\n\r\n\r\n");
//                rt_kprintf("%s\r\n", aliot_mqtt_reception.data);
//                rt_kprintf("@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@\r\n\r\n\r\n");
                rt_event_send(&json_analysis_event, EVENT_JSON_ANNLAYSIS);
                return 1;
            }
        }
/* 处理 OTA 下载数据 */
        else if(strstr(aliot_mqtt_reception.topic, "/thing/file/download_reply")){
            if (data_start) {
                rt_kprintf("\r\n\r\n\r\n$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$\r\n\r\n\r\n");
                uint16_t json_len = data_start[0] << 8 | data_start[1];
                rt_kprintf("json_len = %d\r\n", json_len);
                rt_kprintf("data = %d\r\n", aliot_mqtt_reception.dataLength - (json_len+2));
                memset(ota_data.json, 0, sizeof(ota_data.json));
                memset(ota_data.data, 0, sizeof(ota_data.data));
                memcpy(ota_data.json, data_start+2, json_len);
                memcpy(ota_data.data, data_start+2+json_len, aliot_mqtt_reception.dataLength - (json_len+2));
                HAL_UART_Transmit(&huart1, (uint8_t *)ota_data.json, json_len, 2000);
                HAL_UART_Transmit(&huart1, "\r\n", 2, 1000);
                rt_kprintf("$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$\r\n\r\n\r\n");
                rt_event_send(&json_analysis_event, EVENT_JSON_OTA_DOWNLOAD);
                return 1;
            }
        }
        return 0;
    }
    
    rt_kprintf("Invalid MQTT message format.\n");
    return 0;
}

void save_connect_data(struct User_data* user_data){
	STMFLASH_Write(FLASH_SEVE_CONNECT_DATA_ADDR,(uint8_t *)user_data,sizeof(*user_data));
//	STMFLASH_Write(FLASH_SEVE_USER_DATA_ADDR,(uint8_t *)&aliot_data,sizeof(aliot_data));
}

void read_connect_data(struct User_data* user_data){		//只有开机的时侯读用
	STMFLASH_Read(FLASH_SEVE_CONNECT_DATA_ADDR,(uint8_t *)user_data,sizeof(*user_data));
}

/* Flash 记录区读取回调: offset 相对记录区起点 */
static uint8_t aliot_flash_record_read(void *ctx, uint32_t offset, uint8_t *buf, uint32_t len)
{
	uint32_t base = (uint32_t)(uintptr_t)ctx;

	if (base + offset + len > FLASH_SEVE_USER_DATA_END_ADDR) {
		return 0U;
	}
	STMFLASH_Read(base + offset, buf, len);
	return 1U;
}

/* 写一个槽位: 先写 4 字节 CRC, 再写记录本体.
 * 中途掉电会留下"CRC 在 / 本体不完整"的半条记录, 读路径靠 CRC 识别并跳过. */
static void aliot_store_write_slot(uint32_t slot_addr, const struct Aliot_store_header *header,
								   const struct Aliot_data *data, uint32_t record_size)
{
	uint8_t crc_bytes[ALIOT_STORE_SLOT_OVERHEAD];
	uint32_t crc;

	crc = aliot_store_slot_crc(header, (const uint8_t *)data, (uint16_t)record_size);
	crc_bytes[0] = (uint8_t)(crc & 0xFFU);
	crc_bytes[1] = (uint8_t)((crc >> 8) & 0xFFU);
	crc_bytes[2] = (uint8_t)((crc >> 16) & 0xFFU);
	crc_bytes[3] = (uint8_t)((crc >> 24) & 0xFFU);
	STMFLASH_Write(slot_addr, crc_bytes, (uint32_t)ALIOT_STORE_SLOT_OVERHEAD);
	STMFLASH_Write(slot_addr + (uint32_t)ALIOT_STORE_SLOT_OVERHEAD, (uint8_t *)data, record_size);
}

/* 写完把这条记录读回来核对 CRC: "已落盘"必须是可验证的事实, 不能只看写函数的返回值.
   擦除失败/编程失败时 Flash 上可能留半条记录, 回读校验能把它挡下来. */
static uint8_t aliot_store_verify_slot(uint32_t slot_addr, const struct Aliot_store_header *header,
									   const struct Aliot_data *data, uint32_t record_size)
{
	uint8_t crc_bytes[ALIOT_STORE_SLOT_OVERHEAD];
	uint32_t stored_crc;
	uint32_t expect_crc;

	STMFLASH_Read(slot_addr, crc_bytes, (uint32_t)ALIOT_STORE_SLOT_OVERHEAD);
	stored_crc = (uint32_t)crc_bytes[0]
			   | ((uint32_t)crc_bytes[1] << 8)
			   | ((uint32_t)crc_bytes[2] << 16)
			   | ((uint32_t)crc_bytes[3] << 24);
	expect_crc = aliot_store_slot_crc(header, (const uint8_t *)data, (uint16_t)record_size);
	if (stored_crc != expect_crc) {
		return 0U;
	}
	STMFLASH_Read(slot_addr + (uint32_t)ALIOT_STORE_SLOT_OVERHEAD, s_flash_verify_buf, record_size);
	if (aliot_store_slot_crc(header, s_flash_verify_buf, (uint16_t)record_size) != stored_crc) {
		return 0U;
	}
	return 1U;
}

/* 写一条记录.
 * 记录区最前面是版本头(magic + version + sizeof(struct Aliot_data)),
 * 头不匹配(首升级 / 版本变更 / 结构体大小变化)说明里面是旧固件按旧步进写的记录,
 * 按新步进扫出来全是错位的垃圾 -> 整区作废重建, 不允许把错位记录当有效策略用. */
rt_err_t save_aiot_data(struct Aliot_data *data)
{
	rt_err_t result = RT_EOK;
	struct Aliot_store_header header;
	uint32_t record_size = (uint32_t)sizeof(struct Aliot_data);
	uint32_t slot_size = aliot_store_slot_size((uint16_t)record_size);
	uint32_t record_addr;
	uint32_t max_count;
	uint32_t i;
	uint8_t probe[ALIOT_STORE_SLOT_OVERHEAD];

	if (data == RT_NULL) {
		return -RT_ERROR;
	}
	if (s_flash_lock != RT_NULL) {
		rt_mutex_take(s_flash_lock, RT_WAITING_FOREVER);
	}
	STMFLASH_Read(FLASH_SEVE_USER_DATA_ADDR, (uint8_t *)&header, sizeof(header));
	if (aliot_store_header_valid(&header, (uint16_t)record_size) == 0U) {
		rt_kprintf("[FLASH] aliot data header mismatch, erasing sector 3 and rebuilding\r\n");
		STMFLASH_EraseSector(FLASH_SEVE_USER_DATA_ADDR);
		aliot_store_make_header(&header, (uint16_t)record_size);
		STMFLASH_Write(FLASH_SEVE_USER_DATA_ADDR, (uint8_t *)&header, sizeof(header));
	} else {
		max_count = aliot_store_max_records(FLASH_SEVE_USER_DATA_RECORD_SIZE, (uint16_t)record_size);
		for (i = 0; i < max_count; i++) {
			record_addr = FLASH_SEVE_USER_DATA_RECORD_ADDR + (slot_size * i);
			if (record_addr + slot_size > FLASH_SEVE_USER_DATA_END_ADDR) {
				break;
			}
			STMFLASH_Read(record_addr, probe, (uint32_t)ALIOT_STORE_SLOT_OVERHEAD);
			if (aliot_store_slot_erased(probe, (uint32_t)ALIOT_STORE_SLOT_OVERHEAD) != 0U) {
				aliot_store_write_slot(record_addr, &header, data, record_size);
				if (aliot_store_verify_slot(record_addr, &header, data, record_size) == 0U) {
					rt_kprintf("[FLASH] aliot data write verify FAILED at 0x%08X\r\n", record_addr);
					result = -RT_ERROR;
				}
				aliot_data_saved = *data;
				if (s_flash_lock != RT_NULL) {
					rt_mutex_release(s_flash_lock);
				}
				return result;
			}
		}
		rt_kprintf("[FLASH] aliot data area full, erasing sector 3 and rebuilding\r\n");
		STMFLASH_EraseSector(FLASH_SEVE_USER_DATA_ADDR);
		aliot_store_make_header(&header, (uint16_t)record_size);
		STMFLASH_Write(FLASH_SEVE_USER_DATA_ADDR, (uint8_t *)&header, sizeof(header));
	}
	aliot_store_write_slot(FLASH_SEVE_USER_DATA_RECORD_ADDR, &header, data, record_size);
	if (aliot_store_verify_slot(FLASH_SEVE_USER_DATA_RECORD_ADDR, &header, data, record_size) == 0U) {
		rt_kprintf("[FLASH] aliot data write verify FAILED (rebuild)\r\n");
		result = -RT_ERROR;
	}
	aliot_data_saved = *data;
	if (s_flash_lock != RT_NULL) {
		rt_mutex_release(s_flash_lock);
	}
	return result;
}

/* 开机读回. 版本头不匹配 => 旧记录步进不同, 整区作废走干净默认值,
 * 绝不把错位垃圾(随机 days_mask / time_param)当成有效策略.
 * 头匹配 => 从最新槽往回找第一条 CRC 通过的记录: 写 Flash 掉电留下的半条记录
 * 会被跳过, 回退到上一条完整记录, 而不是把用户刚设的策略静默吞掉. */
void read_aiot_data(struct Aliot_data *data)
{
	struct Aliot_store_header header;
	uint32_t record_size = (uint32_t)sizeof(struct Aliot_data);
	uint32_t latest;

	if (data == RT_NULL) {
		return;
	}
	STMFLASH_Read(FLASH_SEVE_USER_DATA_ADDR, (uint8_t *)&header, sizeof(header));
	if (aliot_store_header_valid(&header, (uint16_t)record_size) == 0U) {
		rt_kprintf("[FLASH] aliot data version/size mismatch (magic=%08X ver=%d size=%d), defaults applied\r\n",
					header.magic, (int)header.version, (int)header.record_size);
		aliot_data_apply_defaults(data);
		aliot_data_saved = *data;
		return;
	}
	latest = aliot_store_find_latest_valid(aliot_flash_record_read,
									(void *)(uintptr_t)FLASH_SEVE_USER_DATA_RECORD_ADDR,
									FLASH_SEVE_USER_DATA_RECORD_SIZE,
									(uint16_t)record_size, &header,
									(uint8_t *)data);
	if (latest == ALIOT_STORE_NOT_FOUND) {
		rt_kprintf("[FLASH] no valid aliot data record, defaults applied\r\n");
		aliot_data_apply_defaults(data);
		aliot_data_saved = *data;
		return;
	}
	aliot_data_sanitize(data);
	aliot_data_saved = *data;
}

/* 与上次落盘的快照比较(跳过开头的 serverSendTime, 它每次下发都会变) */
uint8_t aliot_data_is_changed(void)
{
	/* 比较区间是 [8, size): 跳过开头的 serverSendTime(每次下发都会变).
	 * 不能写成 [0, size-8) —— 那会漏掉末尾字段(Once_Rinse 永远不持久化),
	 * 同时纯时间戳变化又会误判成"有改动", 白白多写一条 Flash 记录. */
	if (memcmp((const uint8_t *)&aliot_data_saved + sizeof(long long),
			   (const uint8_t *)&aliot_data + sizeof(long long),
			   sizeof(struct Aliot_data) - sizeof(long long)) != 0) {
		return 1U;
	}
	return 0U;
}

/* 立即落盘. 解析线程在回执云端之前调用它:
 * 否则会出现"App 收到已设置 -> 落盘失败 -> 重启后策略丢失"的假成功. */
/* 落盘指定的内容. 调用方先在局部临时变量上改好, 落盘成功后再写回全局. */
rt_err_t aliot_data_save_now(struct Aliot_data *data)
{
	if (data == RT_NULL) {
		return -RT_ERROR;
	}
	return save_aiot_data(data);
}

static rt_err_t mqtt_enqueue_copy(const char *topic, const char *data)
{
	uint32_t send_data[4];
	void *topic_P;
	void *data_P;
	uint16_t topic_size;
	uint16_t data_size;
	rt_err_t result;

	if (Aliot_DATA_MQ == RT_NULL || topic == RT_NULL || data == RT_NULL) {
		return -RT_ERROR;
	}
	topic_size = (uint16_t)(strlen(topic) + 1U);
	data_size = (uint16_t)(strlen(data) + 1U);
	topic_P = rt_malloc(topic_size);
	if (topic_P == RT_NULL) {
		rt_kprintf("[MQTT] topic allocation failed\r\n");
		return -RT_ENOMEM;
	}
	data_P = rt_malloc(data_size);
	if (data_P == RT_NULL) {
		rt_free(topic_P);
		rt_kprintf("[MQTT] data allocation failed\r\n");
		return -RT_ENOMEM;
	}
	memcpy(topic_P, topic, topic_size);
	memcpy(data_P, data, data_size);
	send_data[0] = (uint32_t)topic_P;
	send_data[1] = topic_size;
	send_data[2] = (uint32_t)data_P;
	send_data[3] = data_size;
	result = rt_mq_send(Aliot_DATA_MQ, send_data, sizeof(send_data));
	if (result != RT_EOK) {
		rt_free(topic_P);
		rt_free(data_P);
		rt_kprintf("[MQTT] queue full, report dropped (%d)\r\n", result);
	}
	return result;
}

void Aliyun_Property_Reported(const char *data){
	if(connect_status == 1){
		char Mqtt_topic[80] = {0};
		char Mqtt_data[512] = {0};
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),MQTT_PROPERTY,user_data.EXAMPLE_PRODUCT_KEY,user_data.EXAMPLE_DEVICE_NAME);
		snprintf(Mqtt_data,sizeof(Mqtt_data),"{\"method\":\"thing.event.property.post\",\"params\":%s,\"version\":\"1.0\"}",data);
		rt_kprintf("%s\r\n",Mqtt_data);
		
		mqtt_enqueue_copy(Mqtt_topic, Mqtt_data);
		
//		return esp8266_MQTTPUBRAW(Mqtt_topic,Mqtt_data,0);
	}
}

void Aliyun_version_Reported(char *data){
	if(connect_status == 1){
		char Mqtt_topic[80] = {0};
		char Mqtt_data[512] = {0};
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),MQTT_OTA_VERSION_REPORT,user_data.EXAMPLE_PRODUCT_KEY,user_data.EXAMPLE_DEVICE_NAME);
		snprintf(Mqtt_data,sizeof(Mqtt_data),"{\"id\": \"123\",\"params\":{\"version\":\"%s\"}}",data);
//		HAL_UART_Transmit(&huart1,(uint8_t*)Mqtt_data,strlen(Mqtt_data),1000);
		
		mqtt_enqueue_copy(Mqtt_topic, Mqtt_data);
		
//		return esp8266_MQTTPUBRAW(Mqtt_topic,Mqtt_data,0);
	}
}
/***
	OTA鍗囩骇杩涘害銆?
	鍙栧€艰寖鍥达細
	1~100鐨勬暣鏁帮細鍗囩骇杩涘害鐧惧垎姣斻€?
	-1锛氬崌绾уけ璐ャ€?
	-2锛氫笅杞藉け璐ャ€?
	-3锛氭牎楠屽け璐ャ€?
	-4锛氱儳鍐欏け璐ャ€?
**/
void Aliyun_Progress_Reported(int data){
	if(connect_status == 1){
		char Mqtt_topic[80] = {0};
		char Mqtt_data[512] = {0};
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),MQTT_OTA_PROGRESS,user_data.EXAMPLE_PRODUCT_KEY,user_data.EXAMPLE_DEVICE_NAME);
		snprintf(Mqtt_data,sizeof(Mqtt_data),"{\"params\":{\"step\":\"%d\"}}",data);
//		HAL_UART_Transmit(&huart1,(uint8_t*)Mqtt_data,strlen(Mqtt_data),1000);
		
		mqtt_enqueue_copy(Mqtt_topic, Mqtt_data);
//		esp8266_MQTTPUBRAW(Mqtt_topic,Mqtt_data,0);
	}
}

void Aliyun_GET_OTA_DATA(void){
	if(connect_status == 1){
		char Mqtt_topic[80] = {0};
		char Mqtt_data[512] = {0};
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),MQTT_OTA_MESSAGE,user_data.EXAMPLE_PRODUCT_KEY,user_data.EXAMPLE_DEVICE_NAME);
		snprintf(Mqtt_data,sizeof(Mqtt_data),"{\"version\":\"1.0\",\"params\":{},\"method\":\"thing.ota.firmware.get\"}");
//		HAL_UART_Transmit(&huart1,(uint8_t*)Mqtt_data,strlen(Mqtt_data),1000);

		mqtt_enqueue_copy(Mqtt_topic, Mqtt_data);
//		esp8266_MQTTPUBRAW(Mqtt_topic,Mqtt_data,0);
	}
}

void Aliyun_OTA_Download_Reported(long streamId,long size,long offset){
	if(connect_status == 1){
		char Mqtt_topic[80] = {0};
		char Mqtt_data[512] = {0};
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),MQTT_OTA_DOWNLOAD,user_data.EXAMPLE_PRODUCT_KEY,user_data.EXAMPLE_DEVICE_NAME);
		snprintf(Mqtt_data,sizeof(Mqtt_data),"{\"version\":\"1.0\",\"params\":{\"fileInfo\":{\"streamId\":%ld,\"fileId\":1},\"fileBlock\":{\"size\":%ld,\"offset\":%ld}}}",streamId,size,offset);
//		HAL_UART_Transmit(&huart1,(uint8_t*)Mqtt_data,strlen(Mqtt_data),1000);
		
		
		
		mqtt_enqueue_copy(Mqtt_topic, Mqtt_data);
		
//		esp8266_MQTTPUBRAW(Mqtt_topic,Mqtt_data,0);
	}
}

void Aliyun_Subscribe_OTA(void){
	if(connect_status == 1){
		char Mqtt_topic[80] = {0};
		
/* 先取消息之前的订阅,避免订阅迁移超过长度限制 */
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),"/ota/device/upgrade/%s/%s",user_data.EXAMPLE_PRODUCT_KEY,user_data.EXAMPLE_DEVICE_NAME);
		esp32_s3_link_unsubscribe(Mqtt_topic);
		rt_thread_mdelay(50);
		
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),"/sys/%s/%s/thing/file/download_reply",user_data.EXAMPLE_PRODUCT_KEY,user_data.EXAMPLE_DEVICE_NAME);
		esp32_s3_link_unsubscribe(Mqtt_topic);
		rt_thread_mdelay(50);
		
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),"/sys/%s/%s/thing/ota/firmware/get_reply",user_data.EXAMPLE_PRODUCT_KEY,user_data.EXAMPLE_DEVICE_NAME);
		esp32_s3_link_unsubscribe(Mqtt_topic);
		rt_thread_mdelay(50);
		
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),"/sys/%s/%s/thing/service/property/set",user_data.EXAMPLE_PRODUCT_KEY,user_data.EXAMPLE_DEVICE_NAME);
		esp32_s3_link_unsubscribe(Mqtt_topic);
		rt_thread_mdelay(50);
		
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),"/ext/ntp/%s/%s/response",user_data.EXAMPLE_PRODUCT_KEY,user_data.EXAMPLE_DEVICE_NAME);
		esp32_s3_link_unsubscribe(Mqtt_topic);
		rt_thread_mdelay(50);
		
/* 重新订阅 - 修复OTA接收问题:需要订阅 /ota/device/upgrade topic */
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),"/ota/device/upgrade/%s/%s",user_data.EXAMPLE_PRODUCT_KEY,user_data.EXAMPLE_DEVICE_NAME);
		esp32_s3_link_subscribe(Mqtt_topic,0);
		rt_thread_mdelay(100);
		
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),"/sys/%s/%s/thing/file/download_reply",user_data.EXAMPLE_PRODUCT_KEY,user_data.EXAMPLE_DEVICE_NAME);
		esp32_s3_link_subscribe(Mqtt_topic,0);
		rt_thread_mdelay(100);
		
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),"/sys/%s/%s/thing/ota/firmware/get_reply",user_data.EXAMPLE_PRODUCT_KEY,user_data.EXAMPLE_DEVICE_NAME);
		esp32_s3_link_subscribe(Mqtt_topic,0);
		rt_thread_mdelay(100);
		
/* 订阅物模型属性设置topic - 用于接收阿里云下发的设备控制命令 */
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),"/sys/%s/%s/thing/service/property/set",user_data.EXAMPLE_PRODUCT_KEY,user_data.EXAMPLE_DEVICE_NAME);
		esp32_s3_link_subscribe(Mqtt_topic,0);
		rt_thread_mdelay(100);
		
/* 订阅NTP时间响应topic */
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),"/ext/ntp/%s/%s/response",user_data.EXAMPLE_PRODUCT_KEY,user_data.EXAMPLE_DEVICE_NAME);
		esp32_s3_link_subscribe(Mqtt_topic,0);
	}
}
void Aliyun_GET_NTP(void){
	if(connect_status == 1){
		char Mqtt_topic[80] = {0};
		char Mqtt_data[100] = {0};
		rt_thread_mdelay(50);
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),MQTT_GET_NTP,user_data.EXAMPLE_PRODUCT_KEY,user_data.EXAMPLE_DEVICE_NAME);
		snprintf(Mqtt_data,sizeof(Mqtt_data),"{\"deviceSendTime\":\"1571724098000\"}");
//		HAL_UART_Transmit(&huart1,(uint8_t*)Mqtt_data,strlen(Mqtt_data),1000);
		
		mqtt_enqueue_copy(Mqtt_topic, Mqtt_data);
		
//		esp8266_MQTTPUBRAW(Mqtt_topic,Mqtt_data,0);
	}
}
void Aliot_entry(void *parameter){
	rt_err_t result;
	uint32_t data[4];
	void *topic_P;
	void *data_P;

	while(1){
result = rt_mq_recv(Aliot_DATA_MQ,data,16,RT_WAITING_FOREVER);			//从接收队列中获取数据
		if(result == RT_EOK){
			topic_P = (void *)data[0];
			data_P = (void *)data[2];
			if(esp32_s3_link_publish((const char *)topic_P, (const uint8_t *)data_P, strlen((const char *)data_P), 0) != RT_EOK){
				rt_thread_mdelay(100);
				if(esp32_s3_link_publish((const char *)topic_P, (const uint8_t *)data_P, strlen((const char *)data_P), 0) != RT_EOK ){
					rt_thread_mdelay(100);
					esp32_s3_link_publish((const char *)topic_P, (const uint8_t *)data_P, strlen((const char *)data_P), 0);
				}
			}
			rt_free(topic_P);//閲婃斁鍐呭瓨
			rt_free(data_P);//閲婃斁鍐呭瓨
		}
	}
}
int Aliot_APP_init(void){
	rt_thread_t Aliot_APPID;

	Aliot_DATA_MQ =  rt_mq_create("Aliot_DATA_MQ",16,20, RT_IPC_FLAG_FIFO);

	if (Aliot_DATA_MQ == RT_NULL){
		rt_kprintf("create Aliot_DATA_MQ failed.\n");
		return -1;
	}

	/* Flash 写互斥: 解析线程(回执前落盘)与 Local_Save 线程可能同时写.
	 * INIT_APP_EXPORT 的初始化都在调度器启动前跑完, 所以这里建好锁,
	 * 后面任何线程体开始执行时锁已经存在. */
	if (s_flash_lock == RT_NULL) {
		s_flash_lock = rt_mutex_create("aliot_flash", RT_IPC_FLAG_PRIO);
		if (s_flash_lock == RT_NULL) {
			rt_kprintf("create aliot_flash mutex failed.\n");
		}
	}

	Aliot_APPID = rt_thread_create("Aliot_APP",
                           &Aliot_entry, RT_NULL,
                           ALIOT_APP_STACK_SIZE,
                           ALIOT_APP_PRIORITY,
                           ALIOT_APP_TIMESLICE);
    if (Aliot_APPID != RT_NULL)
        rt_thread_startup(Aliot_APPID);

    return RT_EOK;
}

INIT_APP_EXPORT(Aliot_APP_init);



