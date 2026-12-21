#ifndef __ESP7S_H
#define __ESP7S_H

#ifdef __cplusplus
extern "C" {
#endif
#include "main.h"
#include "rtthread.h"

#define Esp_PRIORITY      12
#define Esp_STACK_SIZE    4096
#define Esp_TIMESLICE     10

extern uint8_t esp07_buff[2048];
extern uint16_t esp07data_cont;
extern UART_HandleTypeDef *esp_uart;
extern struct rt_event esp7s_read_event;
extern rt_mq_t ESP_DATA_MQ;

uint8_t initialize_esp8266_wifi(void);						//连接wifi 请连接wifi前请获取阿里云三元组以及wifi账号密码
uint8_t initialize_esp8266_Mqtt(void);						//连接阿里云物联网平台使用MQTT协议
uint8_t esp8266_MQTTCLEAN(void);							//断开MQTT
void esp8266_MQTTSUB(char *topic,uint8_t qos);				//MQTT订阅
void esp8266_MQTTUNSUB(char *topic);						//MQTT取消订阅
void esp8266_MQTTPUB(char *topic,char *data,uint8_t qos);	//MQTT 发布 MQTT 消息
int esp8266_MQTTPUBRAW(char *topic,char *data,uint8_t qos);//MQTT 发布 MQTT 消息（二进制）
#define EVENT_ESP7S_READ (1 << 0)

#ifdef __cplusplus
}
#endif

#endif /* __ESP7S_H */

