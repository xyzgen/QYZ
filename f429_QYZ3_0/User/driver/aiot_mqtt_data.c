#include "aiot_mqtt_data.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "ai-wb2-07s.h"
#include "json_analysis.h"
#include "net_work.h"

/* OTA 标志:1=OTA 进行中,业务 publish 暂停
 * OTA 完系统重启,此值自动失效,无需主动清 */
volatile uint8_t g_ota_in_progress = 0;

#define MQTT_PROPERTY           		"/sys/a1PTNk56P33/%s/thing/event/property/post"		//设备属性上报
#define MQTT_OTA_VERSION_REPORT			"/ota/device/inform/a1PTNk56P33/%s"					//设备版本上报
#define MQTT_OTA_PROGRESS					"/ota/device/progress/a1PTNk56P33/%s"				//OTA升级进度上报
#define MQTT_OTA_MESSAGE					"/sys/a1PTNk56P33/%s/thing/ota/firmware/get"		//设备请求OTA升级包信息
#define MQTT_OTA_DOWNLOAD					"/sys/a1PTNk56P33/%s/thing/file/download"			//设备请求下载文件分片
#define MQTT_GET_NTP						"/ext/ntp/a1PTNk56P33/%s/request"					//获取系统时间

struct Aliot_mqtt_reception aliot_mqtt_reception;

struct Aliot_data aliot_data;

struct User_data user_data;

struct OTA_data ota_data;

rt_mq_t Aliot_DATA_MQ;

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

/* 槽位是否空闲: 整槽都是 0xFF 才算空。
 * 只看首字会误判: 记录内部从未下发的 time_param_2..5 就是 0xFFFFFFFF,
 *  - 读的时候: 会提前停在旧记录中间, 读回错位/垃圾配置;
 *  - 写的时候: 会写进半脏的槽位, STMFLASH_Write 随即擦除整个 Sector3,
 *    擦除期间 CPU 无法从 Flash 取指(整个系统停 1~2 秒), 足够把 MQTT 连接顶掉。 */
static uint8_t aiot_slot_is_empty(uint32_t slot_addr)
{
	uint32_t j;

	for(j = 0; j < sizeof(struct Aliot_data); j++){
		if(*(uint8_t *)(slot_addr + j) != 0xff){	//槽内有非空字节 -> 不是空槽
			return 0;
		}
	}
	return 1;
}

/* 喂食运行态数据: 单独存放, 不进 Aliot_data, 不落 Flash */
struct Feed_Runtime g_feed;

void save_aiot_data(struct Aliot_data* aliot_data){
	uint8_t i;
	uint32_t write_addr;
	uint32_t max_count;
	
// 计算最大存储数量,防止溢出
	max_count = MAX_ALIOT_DATA_COUNT;
	if(max_count > 100) {
max_count = 100;  // 限制最大循环次数
	}
	
	for(i = 0; i < max_count; i++){
		write_addr = FLASH_SEVE_USER_DATA_ADDR + (sizeof(struct Aliot_data) * i);
		
// 关键修复:添加边界检查,防止写入到应用程序区基址
		if(write_addr + sizeof(struct Aliot_data) > FLASH_SEVE_USER_DATA_END_ADDR) {
// 超出Sector 3边界,需要擦除重新开始
			rt_kprintf("\r\nWarning: Flash data area full, need to erase Sector 3\r\n");
			break;
		}
		
if(aiot_slot_is_empty(write_addr)){		//判断该位置是否未写入
			STMFLASH_Write(write_addr, (uint8_t *)aliot_data, sizeof(*aliot_data));
			return;	
		}
	}
	
// 所有位置都满了,擦除Sector 3重新写入第一个位置
	rt_kprintf("\r\nFlash data area full, erasing Sector 3 and writing to first position\r\n");
// 注意:这里需要添加擦除Sector 3的功能,或者只写入第一个位置试一下
	STMFLASH_Write(FLASH_SEVE_USER_DATA_ADDR, (uint8_t *)aliot_data, sizeof(*aliot_data));
}

void read_aiot_data(struct Aliot_data* aliot_data){			//只有开机的时侯读用
	uint8_t i;
	uint32_t slot_addr;
	if(*(uint32_t*)FLASH_SEVE_USER_DATA_ADDR == 0xffffffff){
		return;
	}else{
		for(i = 0;i < 100;i++){
			slot_addr = FLASH_SEVE_USER_DATA_ADDR + (sizeof(struct Aliot_data)*i);
			if(aiot_slot_is_empty(slot_addr)){
				if(i == 0){	/* 一个有效记录都没有, 保持默认值(不能往前读, 会读到扇区之外) */
					return;
				}
				STMFLASH_Read((slot_addr - sizeof(struct Aliot_data)),(uint8_t *)aliot_data,sizeof(*aliot_data));
				return;
			}
		}
	}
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

/* 清空 MQTT 上报队列：断线期间积压的上报全部丢弃并释放其内存。
 * 目的：断线重连后队列不会被陈旧消息占满，后续上报能正常发出去。 */
void Aliot_MQTT_FlushQueue(void){
	uint32_t data[4];

	while (Aliot_DATA_MQ != RT_NULL &&
		   rt_mq_recv(Aliot_DATA_MQ, data, 16, 0) == RT_EOK) {
		rt_free((void *)data[0]);
		rt_free((void *)data[2]);
	}
}

void Aliyun_Property_Reported(char *data){
	if(connect_status == 1){
		char Mqtt_topic[80] = {0};
		char Mqtt_data[512] = {0};
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),MQTT_PROPERTY,user_data.EXAMPLE_DEVICE_NAME);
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
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),MQTT_OTA_VERSION_REPORT,user_data.EXAMPLE_DEVICE_NAME);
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
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),MQTT_OTA_PROGRESS,user_data.EXAMPLE_DEVICE_NAME);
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
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),MQTT_OTA_MESSAGE,user_data.EXAMPLE_DEVICE_NAME);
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
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),MQTT_OTA_DOWNLOAD,user_data.EXAMPLE_DEVICE_NAME);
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
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),"/ota/device/upgrade/a1PTNk56P33/%s",user_data.EXAMPLE_DEVICE_NAME);
		ai_wb2_mqtt_unsub(Mqtt_topic);
		rt_thread_mdelay(50);
		
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),"/sys/a1PTNk56P33/%s/thing/file/download_reply",user_data.EXAMPLE_DEVICE_NAME);
		ai_wb2_mqtt_unsub(Mqtt_topic);
		rt_thread_mdelay(50);
		
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),"/sys/a1PTNk56P33/%s/thing/ota/firmware/get_reply",user_data.EXAMPLE_DEVICE_NAME);
		ai_wb2_mqtt_unsub(Mqtt_topic);
		rt_thread_mdelay(50);
		
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),"/sys/a1PTNk56P33/%s/thing/service/property/set",user_data.EXAMPLE_DEVICE_NAME);
		ai_wb2_mqtt_unsub(Mqtt_topic);
		rt_thread_mdelay(50);
		
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),"/ext/ntp/a1PTNk56P33/%s/response",user_data.EXAMPLE_DEVICE_NAME);
		ai_wb2_mqtt_unsub(Mqtt_topic);
		rt_thread_mdelay(50);
		
/* 重新订阅 - 修复OTA接收问题:需要订阅 /ota/device/upgrade topic */
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),"/ota/device/upgrade/a1PTNk56P33/%s",user_data.EXAMPLE_DEVICE_NAME);
		ai_wb2_mqtt_sub(Mqtt_topic,0);
		rt_thread_mdelay(100);
		
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),"/sys/a1PTNk56P33/%s/thing/file/download_reply",user_data.EXAMPLE_DEVICE_NAME);
		ai_wb2_mqtt_sub(Mqtt_topic,0);
		rt_thread_mdelay(100);
		
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),"/sys/a1PTNk56P33/%s/thing/ota/firmware/get_reply",user_data.EXAMPLE_DEVICE_NAME);
		ai_wb2_mqtt_sub(Mqtt_topic,0);
		rt_thread_mdelay(100);
		
/* 订阅物模型属性设置topic - 用于接收阿里云下发的设备控制命令 */
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),"/sys/a1PTNk56P33/%s/thing/service/property/set",user_data.EXAMPLE_DEVICE_NAME);
		ai_wb2_mqtt_sub(Mqtt_topic,0);
		rt_thread_mdelay(100);
		
/* 订阅NTP时间响应topic */
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),"/ext/ntp/a1PTNk56P33/%s/response",user_data.EXAMPLE_DEVICE_NAME);
		ai_wb2_mqtt_sub(Mqtt_topic,0);
	}
}
void Aliyun_GET_NTP(void){
	if(connect_status == 1){
		char Mqtt_topic[80] = {0};
		char Mqtt_data[100] = {0};
		rt_thread_mdelay(50);
		snprintf(Mqtt_topic,sizeof(Mqtt_topic),MQTT_GET_NTP,user_data.EXAMPLE_DEVICE_NAME);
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
			if(ai_wb2_mqtt_pub_raw(topic_P,data_P,0) != 1){
				rt_thread_mdelay(100);
				if(ai_wb2_mqtt_pub_raw(topic_P,data_P,0) != 1 ){
					rt_thread_mdelay(100);
					ai_wb2_mqtt_pub_raw(topic_P,data_P,0);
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



