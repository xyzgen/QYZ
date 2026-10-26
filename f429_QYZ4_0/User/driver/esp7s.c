/* ==========================================================================
 * [DEPRECATED / 未参与 V4 编译] 本文件不在 f429_flsh4_0.uvprojx 里, 不会编进固件.
 * ESP-07S 模组在 V4 新板上 BOM=no 不贴片.
 * 仅作迁移参考, 不要在这里加功能.
 * ==========================================================================
#include "esp7s.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "aiot_mqtt_sign.h"
#include "aiot_mqtt_data.h"
#include "json_analysis.h"


uint8_t esp07_buff[2048];
uint8_t esp07_analyse[2048];
struct rt_event esp7s_read_event;
rt_mq_t ESP_DATA_MQ;
static uint8_t ESP_ACK = 0;			//回复标志位
static char response_data[50];

//#define WIFI_SSID            				"ChinaNet-Ye2d"
//#define WIFI_PASSWORD            			"rtj3ydfi"
//#define WIFI_SSID            				"uFi_157717"
//#define WIFI_PASSWORD            			"1234567890"
//#define WIFI_SSID            				"landai"
//#define WIFI_PASSWORD            			"landai888"

//#define EXAMPLE_PRODUCT_KEY         		"a1PTNk56P33"
//#define EXAMPLE_DEVICE_NAME         		"EMn7RrbLbYavRDggmdli"
//#define EXAMPLE_DEVICE_SECRET       		"a23658676a1966b71f5beff60774b991"
  /* [V4] EXAMPLE_DEVICE_SECRET 已从 struct User_data 移除: 签名与 MQTT 连接都在网关(ESP32-S3)侧 */

//#define EXAMPLE_PRODUCT_KEY         		"a1Wxvcn8ctX"
//#define EXAMPLE_DEVICE_NAME         		"AiFQ5lI0bKkNnr0DeqTY"
//#define EXAMPLE_DEVICE_SECRET       		"6af037a0bb0dbe6d1207c7a392ca3167"
  /* [V4] EXAMPLE_DEVICE_SECRET 已从 struct User_data 移除: 签名与 MQTT 连接都在网关(ESP32-S3)侧 */

#define MQTT_HOSTURL           				"%s.iot-as-mqtt.cn-shanghai.aliyuncs.com"
#define MQTT_PORT       					"1883"
#define MQTT_RELINK							1 	//MQTT自动重新连接(1:重连,0不重连)


UART_HandleTypeDef *esp_uart = &huart4;

void Esp_entry(void *parameter)
{	
	uint32_t data[2];
	rt_err_t result;
	void *data_P;
	uint32_t Size;
	__HAL_UART_ENABLE_IT(esp_uart,UART_IT_IDLE);								//使能串口空闲中断
	HAL_UARTEx_ReceiveToIdle_IT(esp_uart,esp07_buff,sizeof(esp07_buff)); 		//接受串口数据
	
	HAL_GPIO_WritePin(ESP_EN_GPIO_Port,ESP_EN_Pin,GPIO_PIN_SET); 				//打开使能	高电平使能
	rt_thread_delay(100);
//	HAL_GPIO_WritePin(ESP_RST_GPIO_Port,ESP_RST_Pin,GPIO_PIN_RESET);		 	//关闭重启脚		低电平重启
//	rt_thread_delay(100);
//	HAL_GPIO_WritePin(ESP_RST_GPIO_Port,ESP_RST_Pin,GPIO_PIN_SET);
	while(1){
		rt_thread_delay(10);
		result = rt_mq_recv(ESP_DATA_MQ,data,8,RT_WAITING_FOREVER);			//从接收队列中获取数据
		if(result == RT_EOK){
			data_P = (void *)data[0];
			Size = data[1];
//			rt_kprintf("\r\n\r\n******************esp******************\r\n");
//			rt_kprintf("%s\r\n",data_P);
//			rt_kprintf("\r\n******************esp******************\r\n\r\n");
			if(ESP_ACK == 1){				//判断指令回复是否正常
				if (strstr(data_P,response_data) != NULL) {
					ESP_ACK = 0;
					rt_event_send(&esp7s_read_event,EVENT_ESP7S_READ);
				}
			}else{		//不用esp8266判断指令
				if(strstr(data_P,"+MQTTSUBRECV:")){
					parseMqttMessage(data_P);		//提取topic ， data ,数据长度  根据数据类型处理数据
//					if(parseMqttMessage(data_P)){	
//						rt_event_send(&json_analysis_event,EVENT_JSON_ANNLAYSIS);	//通知JSON解释器解析数据
//					}
				}
			}
			rt_free(data_P);//释放内存
		}
	}
}
/************************初始化******************************/
int esp7s_init(void){
	rt_thread_t tid = RT_NULL;
	rt_err_t result; 
	
	/* 初始化事件对象 */
    result = rt_event_init(&esp7s_read_event, "esp7s_read_event", RT_IPC_FLAG_PRIO);
    if (result != RT_EOK)
    {
        rt_kprintf("init esp7s_read_event failed.\n");
        return -1;
    }
	ESP_DATA_MQ =  rt_mq_create("ESP_DATA_MQ",8,10, RT_IPC_FLAG_FIFO);
	
	if (ESP_DATA_MQ == RT_NULL){
		rt_kprintf("create ESP_DATA_MQ failed.\n");
		return -1;
	}
        
    /* 创建线程1 */
	tid = rt_thread_create("ESP",                          //ADC获取滤波任务
                           &Esp_entry, RT_NULL,
                           Esp_STACK_SIZE,
                           Esp_PRIORITY,
                           Esp_TIMESLICE);
    if (tid != RT_NULL)
        rt_thread_startup(tid);

    return RT_EOK;
}
INIT_APP_EXPORT(esp7s_init);

/*********************函数*********************************/

// 函数用于在输入字符串中添加反斜杠(/)以保护特定字符
// 输入:
//   input - 要处理的输入字符串
void addSlashBeforeChars(char *input) {
    // 计算输入字符串的长度
    uint32_t length = strlen(input);
    char *result = (char *)rt_malloc(2 * length + 1);	// 创建一个新字符串，长度为原字符串长度加上可能添加的反斜杠
    if (result == NULL) {
        // 内存分配失败
        rt_kprintf("内存分配失败\n");
        return;
    }
    uint32_t j = 0; // 新字符串的索引
    for (uint32_t i = 0; i < length; i++) {
        if (input[i] == '"' || input[i] == ',') {
            result[j++] = '\\'; // 在特定字符前添加反斜杠
        }
        result[j++] = input[i]; // 复制原字符串的字符
    }
    result[j] = '\0'; // 在新字符串的末尾添加 null 终止字符
 
    strcpy(input, result);	// 将结果复制回原字符串
    rt_free((void *)result);		// 释放临时分配的内存
}

// 发送AT指令并等待响应
static uint8_t send_at_command(const char *command, const char *response, rt_uint32_t timeout) {
	rt_err_t result;
	rt_thread_mdelay(50);
	rt_event_recv(&esp7s_read_event, (EVENT_ESP7S_READ),						//清除回复事件
						  RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
						  0, NULL);
	ESP_ACK = 1;
	rt_thread_mdelay(100);
	memset(response_data, '\0', sizeof(response_data));
	memcpy(response_data,response,strlen(response));
	HAL_UART_Transmit(esp_uart,(uint8_t*)command,strlen(command),2000);		//向串口发送数据
	rt_thread_mdelay(50);
	result = rt_event_recv(&esp7s_read_event, (EVENT_ESP7S_READ),				//阻塞等等窗口接受数据
						  RT_EVENT_FLAG_OR |RT_EVENT_FLAG_CLEAR,
						  timeout, NULL);
	if(result != RT_EOK){
		ESP_ACK = 0;
		return 0;
	}
	return 1;
}

// 发送AT指令
static void send_at_command_N(const char *command) {
	HAL_UART_Transmit(esp_uart,(uint8_t*)command,strlen(command),2000);		//向串口发送数据
}

//esp8266 wifi 初始化
uint8_t initialize_esp8266_wifi(void) {
	char wifi_command[128];
	uint8_t result = 0;
	rt_event_recv(&esp7s_read_event, (EVENT_ESP7S_READ),						//清除回复事件
						  RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
						  0, NULL);
	rt_thread_delay(100);
	send_at_command_N("AT+RST\r\n");						//重启模块
	HAL_GPIO_WritePin(ESP_RST_GPIO_Port,ESP_RST_Pin,GPIO_PIN_RESET);		 	//关闭重启脚		低电平重启
	rt_thread_delay(100);
	HAL_GPIO_WritePin(ESP_RST_GPIO_Port,ESP_RST_Pin,GPIO_PIN_SET);
	rt_thread_mdelay(500);
	if(send_at_command("ATE1\r\n", "OK", 1000)){
		result++;
		send_at_command_N("AT+CWAUTOCONN=0\r\n");			//上电不自动连接wifi
		rt_thread_mdelay(200);
		send_at_command_N("AT+CWRECONNCFG=3,1000\r\n");		//设置wifi断了以后3秒自动重连,重连次数为1000次
		rt_thread_mdelay(200);
		send_at_command_N("AT+CWMODE=1\r\n");				//设置Station
		rt_thread_mdelay(200);
		snprintf(wifi_command,sizeof(wifi_command),"AT+CWJAP=\"%s\",\"%s\"\r\n",user_data.WIFI_SSID,user_data.WIFI_PASSWORD);
		if(send_at_command(wifi_command,"OK", 10000)){		//连接Wifi
			result++;
		}
	}
	rt_kprintf("\r\ninitialize_esp8266_wifi = %d\r\n",result);
	return result;
}

//esp8266 MQTT 初始化
uint8_t initialize_esp8266_Mqtt() {
	char Mqtt_command[300] = {0};
	char clientId[150] = {0};
	char username[65] = {0};
	char password[65] = {0};
	char HOSTURL[65] = {0};
	aiotMqttSign(user_data.EXAMPLE_PRODUCT_KEY, user_data.EXAMPLE_DEVICE_NAME, user_data.EXAMPLE_DEVICE_SECRET, clientId, username, password);
  /* [V4] EXAMPLE_DEVICE_SECRET 已从 struct User_data 移除: 签名与 MQTT 连接都在网关(ESP32-S3)侧 */
	addSlashBeforeChars(clientId);
	memset(Mqtt_command,0,sizeof(Mqtt_command));
	snprintf(Mqtt_command,sizeof(Mqtt_command),"AT+MQTTUSERCFG=0,1,\"%s\",\"%s\",\"%s\",0,0,\"\"\r\n",clientId,username,password);
	if(send_at_command(Mqtt_command,"OK",5000) != 1)
		return 0;
	memset(Mqtt_command,0,sizeof(Mqtt_command));
	memset(HOSTURL,0,sizeof(HOSTURL));
	snprintf(HOSTURL,sizeof(HOSTURL),MQTT_HOSTURL,user_data.EXAMPLE_PRODUCT_KEY);
	snprintf(Mqtt_command,sizeof(Mqtt_command),"AT+MQTTCONN=0,\"%s\",%s,%d\r\n",HOSTURL,MQTT_PORT,MQTT_RELINK);
	if(send_at_command(Mqtt_command,"OK",5000))
		return 1;
	return 0;
}

//esp8266 MQTT 断开
uint8_t esp8266_MQTTCLEAN(void) {
	if(send_at_command("AT+MQTTCLEAN=0\r\n","OK",1000))
		return 1;
	return 0;
}

//esp8266 MQTT 订阅
void esp8266_MQTTSUB(char *topic,uint8_t qos) {
	char Mqtt_command[256] = {0};
	snprintf(Mqtt_command,sizeof(Mqtt_command),"AT+MQTTSUB=0,\"%s\",%d\r\n",topic,qos);
	send_at_command_N(Mqtt_command);
//	if(send_at_command(Mqtt_command,"SUBSCRIBE",2000) != 1){
//		if(send_at_command(Mqtt_command,"SUBSCRIBE",2000) != 1){
//			send_at_command(Mqtt_command,"SUBSCRIBE",2000);
//		}
//	}
	
}
//esp8266 MQTT 取消订阅
void esp8266_MQTTUNSUB(char *topic) {
	char Mqtt_command[256] = {0};
	snprintf(Mqtt_command,sizeof(Mqtt_command),"AT+MQTTUNSUB=0,\"%s\"\r\n",topic);
	send_at_command_N(Mqtt_command);
}
//esp8266 MQTT 发布 MQTT 消息
void esp8266_MQTTPUB(char *topic,char *data,uint8_t qos) {
	char Mqtt_command[256] = {0};
	char pubdata[256] = {0};
	strcpy(pubdata, data);
	addSlashBeforeChars(pubdata);
	snprintf(Mqtt_command,sizeof(Mqtt_command),"AT+MQTTPUB=0,\"%s\",\"%s\",%d,0\r\n",topic,pubdata,qos);
	send_at_command_N(Mqtt_command);
}
//esp8266 MQTT 发布 MQTT 消息
int esp8266_MQTTPUBRAW(char *topic,char *data,uint8_t qos) {
	char Mqtt_command[256] = {0};
	char pubdata[512] = {0};
	strcpy(pubdata, data);
//	addSlashBeforeChars(pubdata);			//不需要格式化
	snprintf(Mqtt_command,sizeof(Mqtt_command),"AT+MQTTPUBRAW=0,\"%s\",%d,%d,0\r\n",topic,strlen(pubdata),qos);
//	rt_kprintf("\r\n\r\n????????????????????????????????????????????????????\r\n\r\n");
//	rt_kprintf("%s\r\n",Mqtt_command);
//	HAL_UART_Transmit(&huart1,(uint8_t*)pubdata,strlen(pubdata),1000);
//	rt_kprintf("\r\n\r\n????????????????????????????????????????????????????\r\n\r\n");
	if(send_at_command(Mqtt_command,">",1000)){
		send_at_command_N(pubdata);
	}else{
		rt_kprintf("MQTTPUBRAW Faill!!!\r\n");
		return 0;
	}
	return 1;
}

/************************串口测试******************************/

void esp(int argc, char**argv)
{
	char* str = argv[1];			
//    uint16_t action = atoi(argv[2]);
	if(strcmp(str, "res") == 0){
		HAL_GPIO_WritePin(ESP_RST_GPIO_Port,ESP_RST_Pin,GPIO_PIN_RESET); //关闭重启脚		低电平重启
		rt_thread_delay(100);
		HAL_GPIO_WritePin(ESP_RST_GPIO_Port,ESP_RST_Pin,GPIO_PIN_SET);
	}else if(strcmp(str, "wifi") == 0){
		rt_kprintf("initialize_esp8266_wifi() = %d\r\n",initialize_esp8266_wifi());
	}else if(strcmp(str, "mqtt") == 0){
		rt_kprintf("initialize_esp8266_Mqtt() = %d\r\n",initialize_esp8266_Mqtt());
	}else if(strcmp(str, "mqtt1") == 0){
		esp8266_MQTTCLEAN();
	}else if(strcmp(str, "mqtt2") == 0){
		esp8266_MQTTSUB("/ext/ntp/a1PTNk56P33/EMn7RrbLbYavRDggmdli/response",0);
	}else if(strcmp(str, "mqtt3") == 0){
		esp8266_MQTTPUBRAW("/ext/ntp/a1PTNk56P33/EMn7RrbLbYavRDggmdli/request","{\"deviceSendTime\":\"1571724098000\"}",0);
	}else if(strcmp(str, "mqtt4") == 0){
		Aliyun_Progress_Reported(1);
	}else if(strcmp(str, "mqtt5") == 0){
		/* ★ 2026-10-26: 宏 FIRMWARE_VERSIONS 已从 aiot_mqtt_data.h 删除
		 *   (全工程只有本行用它, 而本文件是死文件: 不在 Keil 工程里, 且还 include
		 *    了已删除的 aiot_mqtt_sign.h, 就算加回工程也编不过).
		 *   本模块版本号用字面量就地表达, 语义与原宏完全一致. */
		Aliyun_version_Reported("1.0.0");
	}else if(strcmp(str, "mqtt6") == 0){
		Aliyun_GET_OTA_DATA();
	}else if(strcmp(str, "mqtt7") == 0){
		Aliyun_OTA_Download_Reported(13485,256,0);
	}else if(strcmp(str, "mqtt8") == 0){
		Aliyun_Subscribe_OTA();
	}

}

MSH_CMD_EXPORT(esp , test esp07s);


