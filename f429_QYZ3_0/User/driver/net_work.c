#include "net_work.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "ai-wb2-07s.h"
#include "aiot_mqtt_data.h"
#include "OTA.h"
#include "input_output.h"

uint8_t connect_status = 0;		//网络连接状态
uint8_t accepted_flag = 0;		//接收标志
static volatile uint8_t reconnect_requested = 0;
static volatile uint8_t wifi_scan_requested = 0;

void net_work_request_reconnect(void)
{
	reconnect_requested = 1;
}

void net_work_request_wifi_scan(void)
{
	wifi_scan_requested = 1;
}

void net_work_entry(void *parameter){
	uint8_t status = 0;
	uint8_t outtime = 0;
	uint8_t connet_cont = 0;
	uint8_t wifi_fail_cont = 0;
	rt_thread_mdelay(3000);
	ai_wb2_ble_setup();	//配置蓝牙名称
	while(1){
		if(wifi_scan_requested){
			uint8_t scan_count;
			wifi_scan_requested = 0;
			rt_kprintf("BLE requested WiFi scan ...\r\n");
			scan_count = ai_wb2_wifi_scan(RT_NULL, 0);
			rt_kprintf("Sending WiFi list to BLE, scanned=%u\r\n", scan_count);
			ai_wb2_ble_send_wifi_list();
		}
		if(reconnect_requested){
			reconnect_requested = 0;
			connect_status = 0;
			accepted_flag = 0;
			outtime = 0;
			connet_cont = 0;
			wifi_fail_cont = 0;
			rt_kprintf("Network config changed, reconnecting ...\r\n");
			if(status != 0){
				ai_wb2_mqtt_clean();
			}
			status = 0;
		}
		switch(status){
		case 0:{			//连接wifi
				static uint8_t ble_status_cnt = 0;
				uint8_t result;
				rt_kprintf("WIFI connect ...\r\n");
				SystemLED_State(1);
				connect_status = 0;
				/* Use fallback connection: if exact SSID fails, scan for similar networks */
				result = ai_wb2_wifi_connect_with_fallback(user_data.WIFI_SSID, user_data.WIFI_PASSWORD);
				if(result == 2){
					status = 1;
					connet_cont = 0;
					wifi_fail_cont = 0;
					ble_status_cnt = 0;
					rt_thread_mdelay(100);
				}else if(result == 0){
					connet_cont++;
					/* Send BLE status every 3 attempts (~15 seconds) to inform user */
					ble_status_cnt++;
					if(ble_status_cnt >= 3){
						ai_wb2_ble_send_wifi_status();
						ble_status_cnt = 0;
					}
					/* 模块无响应:保留原硬重启逻辑 */
					if(connet_cont == 10){
						rt_kprintf("WIFI 模块响应不及时\r\n");
						HAL_NVIC_SystemReset();
					}
				}else{ // result == 1, WiFi连接失败
					wifi_fail_cont++;
					ai_wb2_ble_send_wifi_status();
					rt_thread_mdelay(9000); // 额外延时，加上循环末尾1秒共10秒
					/* 失败不重启、失败多了也不打印,仅每3 次额外等30 秒 */
					if(wifi_fail_cont % 3 == 0){
						rt_thread_mdelay(30000);
					}
				}
			}break;
			case 1:{			//连接MQTT
				SystemLED_State(2);
				rt_kprintf("MQTT connect ...\r\n");
				if(ai_wb2_mqtt_init() == 1){	
					connect_status = 1;
					/* 断线期间积压的上报全部丢弃, 避免队列被陈旧消息占满 */
					Aliot_MQTT_FlushQueue();
					ai_wb2_ble_send_wifi_status();
					SystemLED_State(3);
					rt_thread_mdelay(1000);
Aliyun_version_Reported(CURRENT_VERSIONS);	//上传当前版本
					
					if(1)
					{
						rt_thread_mdelay(1000);
						char send_data[40];
						memset(send_data,0,sizeof(send_data));							
						snprintf(send_data, sizeof(send_data), "{\"BLE_ID\":\"%s\"}", MAC_DATA);
						rt_kprintf("%s\r\n",send_data);
						Aliyun_Property_Reported(send_data);
					}
					rt_thread_mdelay(100);
					/* 上报喂食开关当前状态: 开机恒为 0, 重连后同步真实状态 */
					Aliyun_Property_Reported(g_feed.Feed.Feed ? "{\"Feed\":1}" : "{\"Feed\":0}");
					Aliyun_Subscribe_OTA();		//订阅需要的topic
					rt_thread_mdelay(100);					
					Aliyun_GET_NTP();
					status = 2;
				}else{
					status = 0;
					connect_status = 0;
				}
			}break;
			case 2:{			//判断是否断线
				outtime ++;
				if(accepted_flag){
					accepted_flag = 0;
					outtime = 0;
				}else if(outtime == 10){
					/* OTA 期间跳过 NTP 上报,避免业务消息污染 MQTT 通道 */
					if (!g_ota_in_progress) Aliyun_GET_NTP();
				}else if(outtime == 15){
					if (!g_ota_in_progress) Aliyun_GET_NTP();
				}else if(outtime == 20){
					/* Send WiFi status via BLE every 20 seconds */
					if (!g_ota_in_progress) ai_wb2_ble_send_wifi_status();
				}else if(outtime > 30){
					SystemLED_State(4);
					rt_kprintf("断网了 ...\r\n");
					outtime = 0;
					status = 0;
				}
			}break;
		}
		rt_thread_mdelay(1000);
	}
}

int net_work_init(void){
	rt_thread_t tid = RT_NULL;

	tid = rt_thread_create("NET_WORK",                  
                           &net_work_entry, RT_NULL,
                           NET_WORK_STACK_SIZE,
                           NET_WORK_PRIORITY,
                           NET_WORK_TIMESLICE);
    if (tid != RT_NULL)
        rt_thread_startup(tid);

    return RT_EOK;
}

INIT_APP_EXPORT(net_work_init);